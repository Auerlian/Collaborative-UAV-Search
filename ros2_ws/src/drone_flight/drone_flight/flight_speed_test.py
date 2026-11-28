import math
import os
import signal
import subprocess
import sys
import threading
import time
import torch

from skopt import gp_minimize
from skopt.plots import plot_convergence
from skopt.space import Real

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy

from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener

from custom_action_interfaces.action import TargetSetpointCoordinates
from px4_msgs.msg import (
    OffboardControlMode,
    SensorCombined,
    TrajectorySetpoint,
    VehicleCommand,
    VehicleOdometry,
    VehicleStatus,
)
from visualization_msgs.msg import MarkerArray

DRONE_SCALE = 0.6  


class DroneFlight(Node):

    def __init__(self, drone_id: int = 1, n_drones: int = 1):
        super().__init__(f'drone_flight_{drone_id}')
        self.set_parameters([Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.declare_parameter('n_drones', n_drones)
        self.drone_id = drone_id
        self.n_drones = int(self.get_parameter('n_drones').value)
        if self.n_drones not in (1, 2, 3):
            raise ValueError(f"n_drones must be between 1 and 3, got {self.n_drones}")
        self.active = (self.drone_id <= self.n_drones)
        self.fleet_nodes = [self]
        self.d_closest_drone = float('inf')

        self.octomap_node_points = None
        self.mutex = threading.Lock()
        self.setpoint_lock = threading.Lock()
        self.cmd_v_best = torch.zeros(3, dtype=torch.float32)
        self.cmd_speed = 0.0
        self.cmd_yaw = 0.0
        self.cmd_target_yaw = float('nan')
        self.nav_state = VehicleStatus.NAVIGATION_STATE_MAX

        self.px4_roll = 0.0
        self.px4_pitch = 0.0
        self.px4_alt = 0.0
        self.px4_odom_received = False
        self.px4_imu_received = False
        self.monitoring_collisions = False
        self.px4_impact_detected = False
        self.px4_impact_info = ""

        self.start_time = None
        self.end_time = None
        self.elapsed_time = 0.0
        self.clearance_penalty = 0.0
        self.fail_penalty = 0.0
        self.total_penalty = 0.0
        self.goal_status = "fail"

        self.v_max = 1.0
        self.kr = 0.5
        self.kd = 0.5
        self.kdelta = 1.0
        self.kndrone = 1.0
        self.kddrone = 0.5

        r_floor = 0.55 if DRONE_SCALE <= 0.65 else 0.8
        self.radius = [5.0, 4.0, 3.0, 2.0, 1.5, 1.0, r_floor]

        self.sensor_cb_group = ReentrantCallbackGroup()
        self.action_cb_group = ReentrantCallbackGroup()
        self.heartbeat_cb_group = MutuallyExclusiveCallbackGroup()

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        qos_profile = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1
        )

        self.status_sub = self.create_subscription(
            VehicleStatus,
            f'/drone{self.drone_id}/fmu/out/vehicle_status_v5',
            self.vehicle_status_callback,
            qos_profile,
            callback_group=self.sensor_cb_group
        )

        self.odom_sub = self.create_subscription(
            VehicleOdometry,
            f'/drone{self.drone_id}/fmu/out/vehicle_odometry',
            self.vehicle_odometry_callback,
            qos_profile,
            callback_group=self.sensor_cb_group
        )

        self.imu_sub = self.create_subscription(
            SensorCombined,
            f'/drone{self.drone_id}/fmu/out/sensor_combined',
            self.sensor_combined_callback,
            qos_profile,
            callback_group=self.sensor_cb_group
        )

        self.publisher_offboard_mode = self.create_publisher(
            OffboardControlMode,
            f'/drone{self.drone_id}/fmu/in/offboard_control_mode',
            qos_profile
        )

        self.publisher_trajectory = self.create_publisher(
            TrajectorySetpoint,
            f'/drone{self.drone_id}/fmu/in/trajectory_setpoint',
            qos_profile
        )

        self.publisher_vehicle_command = self.create_publisher(
            VehicleCommand,
            f'/drone{self.drone_id}/fmu/in/vehicle_command_v1',
            qos_profile
        )

        self.subscription = self.create_subscription(
            MarkerArray,
            '/occupied_cells_vis_array',
            self.listener_callback,
            10,
            callback_group=self.sensor_cb_group
        )

        self._action_server = ActionServer(
            self,
            TargetSetpointCoordinates,
            f'drone{self.drone_id}/target_setpoint_coordinates',
            execute_callback=self.execute_callback,
            goal_callback=self.goal_callback,
            cancel_callback=self.cancel_callback,
            callback_group=self.action_cb_group
        )

        self.heartbeat_timer = self.create_timer(
            0.05,
            self.offboard_heartbeat_timer_callback,
            callback_group=self.heartbeat_cb_group
        )

    def get_coords(self, drone_id: int = None):
        target_id = self.drone_id if drone_id is None else drone_id
        try:
            t = self.tf_buffer.lookup_transform(
                'map',
                f'drone{target_id}/base_link',
                rclpy.time.Time()
            )

            w = t.transform.rotation.w
            y = t.transform.rotation.y
            x = t.transform.rotation.x
            z = t.transform.rotation.z

            u = t.transform.translation.x
            v = t.transform.translation.y
            g = t.transform.translation.z

            return w, y, x, z, u, v, g

        except TransformException as ex:
            self.get_logger().warn(f'Could not transform map to drone{target_id}/base_link: {ex}')
            return None

    def get_sister_drone_positions(self):
        positions = []
        for other_id in range(1, self.n_drones + 1):
            if other_id == self.drone_id:
                continue
            coords = self.get_coords(other_id)
            if coords is not None:
                _, _, _, _, su, sv, sg = coords
                positions.append((su, sv, sg))
        return positions

    def get_yaw(self, w, y, x, z):
        return math.atan2((2.0 * ((w * z) + (x * y))), (1.0 - 2.0 * (pow(z, 2) + pow(y, 2))))

    def get_rpy(self, w, y, x, z):
        roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
        pitch = math.asin(max(-1.0, min(1.0, 2.0 * (w * y - z * x))))
        yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
        return roll, pitch, yaw

    def get_target_pos(self, yaw, target_x, target_y, target_z, u, v, g):
        yaw_matrix = torch.tensor([
            [math.cos(yaw),  math.sin(yaw), 0.0],
            [-math.sin(yaw), math.cos(yaw), 0.0],
            [0.0,            0.0,           1.0]
        ], dtype=torch.float32)

        target_matrix = torch.tensor([
            [target_x],
            [target_y],
            [target_z]
        ], dtype=torch.float32)

        drone_coords_matrix = torch.tensor([
            [-u],
            [-v],
            [-g]
        ], dtype=torch.float32)

        return torch.matmul(yaw_matrix, torch.add(target_matrix, drone_coords_matrix))

    def listener_callback(self, msg):
        with self.mutex:
            self.octomap_node_points = msg

    def extract_local_obstacles(self, msg, u, v, g, yaw, max_radius):
        if msg is None:
            return None, float('inf')

        pts_list = [
            (p.x, p.y, p.z, m.scale.x if m.scale.x > 0.0 else 0.25)
            for m in msg.markers
            if m.ns == 'map'
            for p in m.points
        ]
        if not pts_list:
            return None, float('inf')

        pts = torch.tensor(pts_list, dtype=torch.float32)
        dx = pts[:, 0] - u
        dy = pts[:, 1] - v
        dz = pts[:, 2] - g
        half_s = 0.5 * pts[:, 3]

        d_N = torch.sqrt(dx * dx + dy * dy + dz * dz)

        valid = (d_N > 0.30 * DRONE_SCALE) & ((d_N - half_s) <= max_radius)
        if not torch.any(valid):
            return None, float('inf')

        dx, dy, dz, d_N, half_s = dx[valid], dy[valid], dz[valid], d_N[valid], half_s[valid]
        d_min = (d_N - torch.clamp(half_s - 0.125, min=0.0)).min().item()

        cos_y = math.cos(yaw)
        sin_y = math.sin(yaw)
        px = cos_y * dx + sin_y * dy
        py = -sin_y * dx + cos_y * dy
        pz = dz

        a = math.radians(3.0)
        theta_max = math.radians(45.0)
        num_yaw_bins = int(round((2.0 * math.pi) / a))           # 120
        num_pitch_bins = int(round((2.0 * theta_max) / a))       # 30

        theta_y = torch.atan2(py, px)
        theta_p = torch.atan2(pz, torch.sqrt(px * px + py * py))

        drone_radius = ((0.3845 * math.sqrt(3.0)) / 2.0) if DRONE_SCALE <= 0.65 else (0.63 * math.sqrt(3.0)) / 2.0
        rsn = half_s + drone_radius
        phi = torch.asin(torch.clamp(rsn / d_N, max=1.0))

        # Keep overhead/underneath obstacles whose inflated collision cone overlaps [-theta_max, +theta_max]
        in_pitch = ((theta_p - phi) <= theta_max) & ((theta_p + phi) >= -theta_max)
        if not torch.any(in_pitch):
            return None, d_min

        theta_y = theta_y[in_pitch]
        theta_p = theta_p[in_pitch]
        d_N = d_N[in_pitch]
        half_s = half_s[in_pitch]
        rsn = rsn[in_pitch]
        phi = phi[in_pitch]

        theta_y_pos = torch.where(theta_y >= 0.0, theta_y, 2.0 * math.pi + theta_y)
        iN = torch.floor(theta_y_pos / a).to(torch.long) % num_yaw_bins
        jN = torch.floor((theta_max - theta_p) / a).to(torch.long)

        n_rad_p = torch.clamp(torch.ceil(phi / a).to(torch.long), 0, num_pitch_bins)
        pole_overlap = (torch.abs(theta_p) + phi) >= (math.pi / 2.0 - 1e-3)
        cos_p = torch.clamp(torch.cos(theta_p), min=1e-3)
        phi_yaw = torch.where(
            pole_overlap,
            torch.full_like(phi, math.pi),
            torch.clamp(phi / cos_p, max=math.pi),
        )
        n_rad_y = torch.clamp(torch.ceil(phi_yaw / a).to(torch.long), 0, num_yaw_bins // 2)
        l_N = torch.clamp(d_N - rsn, min=0.0)

        return {
            'd_surf': d_N - half_s,
            'iN': iN,
            'jN': jN,
            'n_rad_y': n_rad_y,
            'n_rad_p': n_rad_p,
            'l_N': l_N,
        }, d_min

    def build_histogram_for_radius(self, obs, radius):
        bins = torch.zeros((120, 30), dtype=torch.float32)
        if obs is None:
            return bins

        mask_r = obs['d_surf'] <= radius
        if not torch.any(mask_r):
            return bins

        iN = obs['iN'][mask_r]
        jN = obs['jN'][mask_r]
        n_rad_y = obs['n_rad_y'][mask_r]
        n_rad_p = obs['n_rad_p'][mask_r]
        l_N = obs['l_N'][mask_r]

        b_param = 1.0
        a_param = 1.0 + b_param * (((2.0 * radius - 1.0) / 2.0) ** 2)
        weights = torch.clamp(a_param - b_param * (l_N ** 2), min=1e-3)

        pairs = torch.stack([n_rad_y, n_rad_p], dim=1)
        for ny_val, np_val in torch.unique(pairs, dim=0).tolist():
            m = (n_rad_y == ny_val) & (n_rad_p == np_val)
            i_sub, j_sub, w_sub = iN[m], jN[m], weights[m]

            offsets_y = torch.arange(-ny_val, ny_val + 1, dtype=torch.long)
            offsets_p = torch.arange(-np_val, np_val + 1, dtype=torch.long)
            span_y = offsets_y.numel()
            span_p = offsets_p.numel()

            i_grid = ((i_sub[:, None] + offsets_y[None, :]) % 120).unsqueeze(2).expand(-1, span_y, span_p)
            j_grid = (j_sub[:, None] + offsets_p[None, :]).unsqueeze(1).expand(-1, span_y, span_p)
            w_grid = w_sub[:, None, None].expand(-1, span_y, span_p)

            j_valid = (j_grid >= 0) & (j_grid < 30)
            bins.index_put_((i_grid[j_valid], j_grid[j_valid]), w_grid[j_valid], accumulate=True)

        return bins

    def select_best_direction(self, bins, drone_target_coords, v_pre, radius, drone_pose=None, sister_positions=None):
        a = math.radians(3.0)
        theta_max = math.radians(45.0)
        num_yaw_bins, num_pitch_bins = bins.shape
        window_size = 2

        d_closest_drone = float('inf')
        if drone_pose is not None and sister_positions:
            u, v, g, yaw = drone_pose
            cos_y = math.cos(yaw)
            sin_y = math.sin(yaw)
            drone_radius = ((0.3845 * math.sqrt(3.0)) / 2.0) if DRONE_SCALE <= 0.65 else (0.63 * math.sqrt(3.0)) / 2.0
            rsn_drone = 2.0 * drone_radius
            for su, sv, sg in sister_positions:
                dx, dy, dz = su - u, sv - v, sg - g
                dist = math.sqrt(dx * dx + dy * dy + dz * dz)
                if dist < d_closest_drone:
                    d_closest_drone = dist
                if dist <= max(radius, 1.0):
                    px = cos_y * dx + sin_y * dy
                    py = -sin_y * dx + cos_y * dy
                    pz = dz
                    theta_y_d = math.atan2(py, px)
                    theta_p_d = math.atan2(pz, math.hypot(px, py))
                    if -theta_max <= theta_p_d <= theta_max:
                        theta_y_pos = theta_y_d if theta_y_d >= 0.0 else 2.0 * math.pi + theta_y_d
                        i_d = int(math.floor(theta_y_pos / a)) % num_yaw_bins
                        j_d = max(0, min(num_pitch_bins - 1, int(math.floor((theta_max - theta_p_d) / a))))
                        n_rad = min(num_yaw_bins // 2, int(math.floor(math.atan2(rsn_drone, max(dist, 1e-3)) / a)))
                        for di in range(-n_rad, n_rad + 1):
                            ii = (i_d + di) % num_yaw_bins
                            for dj in range(-n_rad, n_rad + 1):
                                jj = j_d + dj
                                if 0 <= jj < num_pitch_bins:
                                    bins[ii, jj] = 1.0
        self.d_closest_drone = d_closest_drone

        v_goal_raw = drone_target_coords.flatten().to(dtype=torch.float32)
        d_goal = torch.norm(v_goal_raw)
        if d_goal == 0.0:
            return torch.tensor([0.0, 0.0, 0.0], dtype=torch.float32), 0.0, 0.0
        v_goal = v_goal_raw / d_goal

        v_pre = v_pre.flatten().to(dtype=torch.float32)
        v_pre = v_pre / torch.norm(v_pre)

        bins_wrapped = torch.cat([bins, bins[: window_size - 1, :]], dim=0)
        windows = bins_wrapped.unfold(0, window_size, 1).unfold(1, window_size, 1)
        safe_mask = (windows == 0.0).all(dim=(-2, -1))

        safe_indices = torch.nonzero(safe_mask, as_tuple=False)
        if safe_indices.numel() == 0:
            return torch.tensor([0.0, 0.0, 0.0], dtype=torch.float32), 0.0, math.pi

        center_i = (safe_indices[:, 0].to(torch.float32) + window_size / 2.0) % num_yaw_bins
        center_j = safe_indices[:, 1].to(torch.float32) + window_size / 2.0

        theta_y = center_i * a
        theta_y = torch.where(theta_y > math.pi, theta_y - 2.0 * math.pi, theta_y)
        theta_p = theta_max - (center_j * a)

        cos_p = torch.cos(theta_p)
        V_safe = torch.stack([
            cos_p * torch.cos(theta_y),
            cos_p * torch.sin(theta_y),
            torch.sin(theta_p),
        ], dim=1)

        dot_goal = torch.clamp(torch.matmul(V_safe, v_goal), -1.0, 1.0)
        dot_pre  = torch.clamp(torch.matmul(V_safe, v_pre),  -1.0, 1.0)

        delta_goal = torch.acos(dot_goal)
        delta_pre  = torch.acos(dot_pre)

        w1 = 5.0
        w2 = 4.5
        scores = (w1 * delta_goal) + (w2 * delta_pre)

        best_idx = torch.argmin(scores)
        v_best = V_safe[best_idx]
        best_delta_goal = delta_goal[best_idx].item()

        v_min = 0.25
        r_min = self.radius[-1]

        alpha_r = 1.0 - math.exp(-self.kr * max(0.0, radius - r_min))
        alpha_d = 1.0 - math.exp(-self.kd * max(0.0, d_goal.item()))
        alpha_delta = math.cos(min(abs(best_delta_goal), math.pi / 2.0)) ** self.kdelta
        alpha_ndrone = 1.0 - math.exp(-self.kndrone * self.n_drones)
        alpha_ddrone = (
            1.0
            if self.n_drones <= 1 or not math.isfinite(self.d_closest_drone)
            else 1.0 - math.exp(-self.kddrone * max(0.0, self.d_closest_drone))
        )

        adaptive_speed = (
            v_min
            + (self.v_max - v_min) * alpha_r * alpha_d * alpha_delta * alpha_ndrone * alpha_ddrone
        )

        return v_best, adaptive_speed, best_delta_goal

    def publish_trajectory_setpoint(self, v_best: torch.Tensor, speed: float, yaw: float, target_yaw: float = float('nan')):
        v_body = v_best.flatten() * speed
        vx_body = v_body[0].item()
        vy_body = v_body[1].item()
        vz_body = v_body[2].item()

        vx_enu = math.cos(yaw) * vx_body - math.sin(yaw) * vy_body
        vy_enu = math.sin(yaw) * vx_body + math.cos(yaw) * vy_body
        vz_enu = vz_body

        vx_ned = vy_enu
        vy_ned = vx_enu
        vz_ned = -vz_enu

        msg = TrajectorySetpoint()
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        msg.position = [float('nan'), float('nan'), float('nan')]
        msg.acceleration = [float('nan'), float('nan'), float('nan')]
        msg.velocity = [float(vx_ned), float(vy_ned), float(vz_ned)]
        msg.yaw = float(target_yaw)
        msg.yawspeed = float('nan') if math.isfinite(target_yaw) else 0.0

        self.publisher_trajectory.publish(msg)

    def set_command(self, v_best: torch.Tensor, speed: float, yaw: float, target_yaw: float = float('nan')):
        with self.setpoint_lock:
            self.cmd_v_best = v_best.detach().clone()
            self.cmd_speed = float(speed)
            self.cmd_yaw = float(yaw)
            self.cmd_target_yaw = float(target_yaw)

    def offboard_heartbeat_timer_callback(self):
        if not self.active:
            return
        with self.setpoint_lock:
            v_best = self.cmd_v_best
            speed = self.cmd_speed
            yaw = self.cmd_yaw
            target_yaw = self.cmd_target_yaw

        self.publish_offboard_heartbeat()
        self.publish_trajectory_setpoint(v_best, speed, yaw, target_yaw)

    def publish_offboard_heartbeat(self):
        offboard_msg = OffboardControlMode()
        offboard_msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        offboard_msg.position = False
        offboard_msg.velocity = True
        offboard_msg.acceleration = False
        offboard_msg.attitude = False
        offboard_msg.body_rate = False
        self.publisher_offboard_mode.publish(offboard_msg)

    def publish_vehicle_command(self, command: int, param1: float = 0.0, param2: float = 0.0):
        msg = VehicleCommand()
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        msg.param1 = param1
        msg.param2 = param2
        msg.command = command
        msg.target_system = self.drone_id
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = True
        self.publisher_vehicle_command.publish(msg)

    def vehicle_status_callback(self, msg):
        self.nav_state = msg.nav_state

    def vehicle_odometry_callback(self, msg):
        q = msg.q  # Hamilton [w, x, y, z], FRD -> NED
        if all(math.isfinite(float(val)) for val in q):
            w, x, y, z = float(q[0]), float(q[1]), float(q[2]), float(q[3])
            self.px4_roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
            self.px4_pitch = math.asin(max(-1.0, min(1.0, 2.0 * (w * y - z * x))))
        if math.isfinite(float(msg.position[2])):
            self.px4_alt = -float(msg.position[2])  # NED z-down -> altitude up
        self.px4_odom_received = True

    def sensor_combined_callback(self, msg):
        ax, ay, az = (float(v) for v in msg.accelerometer_m_s2)
        if not (math.isfinite(ax) and math.isfinite(ay) and math.isfinite(az)):
            return
        self.px4_imu_received = True
        if not self.monitoring_collisions:
            return
        lat_accel = math.hypot(ax, ay)
        total_accel = math.sqrt(ax * ax + ay * ay + az * az)
        if lat_accel > 12.0 or total_accel > 35.0 or az > 4.0:
            self.px4_impact_detected = True
            self.px4_impact_info = f"lat={lat_accel:.1f}, total={total_accel:.1f}, az={az:.1f} m/s^2"

    def _record_leg_result(self, status: str, fail_cost: float):
        self.end_time = self.get_clock().now()
        self.elapsed_time = (self.end_time - self.start_time).nanoseconds / 1e9
        self.goal_status = status
        self.fail_penalty = fail_cost
        self.total_penalty += self.elapsed_time + (2.0 * self.clearance_penalty) + self.fail_penalty

    def execute_callback(self, goal_handle):
        blocked_handle = 0
        offboard_lost_ticks = 0
        setpoint_counter = 0
        takeoff_climb = 1.5
        initial_z = None
        v_pre = torch.tensor([1.0, 0.0, 0.0], dtype=torch.float32)

        # Reset per-leg accumulators so previous waypoints do not double-count
        self.clearance_penalty = 0.0
        self.fail_penalty = 0.0
        self.elapsed_time = 0.0
        self.goal_status = "fail"
        self.monitoring_collisions = False
        self.px4_impact_detected = False
        self.px4_impact_info = ""

        target_x = goal_handle.request.x
        target_y = goal_handle.request.y
        target_z = goal_handle.request.z
        target_turn_deg = goal_handle.request.yaw

        rate = self.create_rate(30.0)
        result_msg = TargetSetpointCoordinates.Result()

        # --- Phase 1: Arm, Enter Offboard Mode, and Climb to Safe Altitude ---
        while rclpy.ok():
            if goal_handle.is_cancel_requested:
                self.halt()
                goal_handle.canceled()
                result_msg.result = "Goal canceled by operator."
                self.goal_status = "canceled"
                return result_msg

            coords = self.get_coords()
            if coords is None:
                rate.sleep()
                continue

            w, y, x, z, u, v, g = coords
            yaw = self.get_yaw(w, y, x, z)

            if initial_z is None:
                initial_z = g

            if initial_z >= 0.5 and self.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD:
                self.set_command(torch.zeros(3, dtype=torch.float32), 0.0, yaw)
                self.get_logger().info(f"Already airborne at z={g:.2f}m. Starting 3D-VFH navigation...")
                break

            self.set_command(torch.tensor([0.0, 0.0, 1.0], dtype=torch.float32), 1.0, yaw)

            if setpoint_counter == 10:
                self.publish_vehicle_command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0)
                self.publish_vehicle_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0)
            setpoint_counter += 1

            feedback_msg = TargetSetpointCoordinates.Feedback()
            feedback_msg.current_x = float(u)
            feedback_msg.current_y = float(v)
            feedback_msg.current_z = float(g)
            goal_handle.publish_feedback(feedback_msg)

            if g >= initial_z + (takeoff_climb - 0.15) and self.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD:
                self.set_command(torch.zeros(3, dtype=torch.float32), 0.0, yaw)
                self.get_logger().info(f"Takeoff complete at z={g:.2f}m. Starting 3D-VFH navigation...")
                break

            rate.sleep()

        # --- Phase 2: 3D-VFH Obstacle-Avoiding Navigation to Goal ---
        self.start_time = self.get_clock().now()
        d_safe = 0.48 if DRONE_SCALE <= 0.65 else 0.75
        self.px4_impact_detected = False
        self.px4_impact_info = ""
        self.monitoring_collisions = True

        try:
            while rclpy.ok():
                if goal_handle.is_cancel_requested:
                    self.halt()
                    goal_handle.canceled()
                    result_msg.result = "Goal canceled by operator."
                    self.goal_status = "canceled"
                    return result_msg

                coords = self.get_coords()
                if coords is None:
                    rate.sleep()
                    continue

                w, y, x, z, u, v, g = coords
                yaw = self.get_yaw(w, y, x, z)
                sister_positions = self.get_sister_drone_positions()
                drone_target_coords = self.get_target_pos(yaw, target_x, target_y, target_z, u, v, g)

                with self.mutex:
                    points = self.octomap_node_points

                d_goal = torch.norm(drone_target_coords).item()
                valid_radii = [r for r in self.radius if r <= d_goal + 0.3] or [self.radius[-1]]

                obs, d_min = self.extract_local_obstacles(points, u, v, g, yaw, valid_radii[0])

                if d_min < d_safe:
                    self.clearance_penalty += ((d_safe - d_min) ** 2) * (1.0 / 30.0)

                if self.nav_state != VehicleStatus.NAVIGATION_STATE_OFFBOARD:
                    offboard_lost_ticks += 1
                else:
                    offboard_lost_ticks = 0

                flipped = self.px4_odom_received and (
                    abs(self.px4_roll) > math.radians(60.0) or abs(self.px4_pitch) > math.radians(60.0)
                )
                ground_hit = self.px4_odom_received and self.px4_alt < 0.25
                impact_hit = self.px4_impact_detected

                if impact_hit or flipped or ground_hit or offboard_lost_ticks > 25:
                    self.get_logger().error(
                        f"Aborting leg (PX4) -> impact={impact_hit} ({self.px4_impact_info}), "
                        f"px4_roll={math.degrees(self.px4_roll):.1f}°, px4_pitch={math.degrees(self.px4_pitch):.1f}°, "
                        f"px4_alt={self.px4_alt:.2f}m, nav_state={self.nav_state}, offboard_lost_ticks={offboard_lost_ticks}"
                    )
                    self.halt(yaw)
                    goal_handle.abort()
                    result_msg.result = "Goal aborted due to physical crash or loss of OFFBOARD mode."
                    self._record_leg_result("fail", 500.0)
                    return result_msg

                vbest = torch.zeros(3, dtype=torch.float32)
                speed = 0.0
                fallback_vbest = None
                fallback_speed = 0.0

                for radius in valid_radii:
                    histogram_bins = self.build_histogram_for_radius(obs, radius)
                    cand_v, cand_speed, delta = self.select_best_direction(
                        histogram_bins, drone_target_coords, v_pre, radius,
                        drone_pose=(u, v, g, yaw), sister_positions=sister_positions
                    )
                    if cand_speed > 0.0:
                        fallback_vbest, fallback_speed = cand_v, cand_speed
                        if delta < math.radians(85.0):
                            vbest, speed = cand_v, cand_speed
                            break

                if speed == 0.0 and fallback_speed > 0.0:
                    vbest, speed = fallback_vbest, fallback_speed

                if speed == 0.0:
                    blocked_handle += 1
                else:
                    blocked_handle = 0
                    v_pre = vbest

                self.set_command(vbest, speed, yaw)

                feedback_msg = TargetSetpointCoordinates.Feedback()
                feedback_msg.current_x = float(u)
                feedback_msg.current_y = float(v)
                feedback_msg.current_z = float(g)
                goal_handle.publish_feedback(feedback_msg)

                if (abs(drone_target_coords[0].item()) < 0.15 and
                    abs(drone_target_coords[1].item()) < 0.15 and
                    abs(drone_target_coords[2].item()) < 0.15):

                    angle_deg = float(target_turn_deg) % 360.0
                    if angle_deg > 0.0:
                        delta_rad = math.radians(angle_deg) if angle_deg <= 180.0 else math.radians(angle_deg - 360.0)
                        start_yaw_ned = math.atan2(math.sin(math.pi / 2.0 - yaw), math.cos(math.pi / 2.0 - yaw))
                        target_yaw_enu = math.atan2(math.sin(yaw - delta_rad), math.cos(yaw - delta_rad))
                        yaw_tol = min(math.radians(3.0), abs(delta_rad) * 0.5)
                        yaw_rate = math.radians(20.0)  # Slow turn rate (20 deg/s) for reliable SLAM tracking
                        turn_duration = max(abs(delta_rad) / yaw_rate, 1e-3)

                        turn_start = self.get_clock().now()
                        while rclpy.ok():
                            if goal_handle.is_cancel_requested:
                                self.halt(yaw)
                                goal_handle.canceled()
                                result_msg.result = "Goal canceled by operator."
                                self.goal_status = "canceled"
                                return result_msg

                            if self.px4_impact_detected:
                                self.get_logger().error(
                                    f"Aborting turn (PX4 impact) -> {self.px4_impact_info}"
                                )
                                self.halt(yaw)
                                goal_handle.abort()
                                result_msg.result = "Goal aborted due to physical crash during turn."
                                self._record_leg_result("fail", 500.0)
                                return result_msg

                            elapsed = (self.get_clock().now() - turn_start).nanoseconds / 1e9
                            progress = min(1.0, elapsed / turn_duration)
                            step_yaw_ned = math.atan2(
                                math.sin(start_yaw_ned + delta_rad * progress),
                                math.cos(start_yaw_ned + delta_rad * progress),
                            )
                            self.set_command(torch.zeros(3, dtype=torch.float32), 0.0, yaw, step_yaw_ned)

                            turn_coords = self.get_coords()
                            if turn_coords is not None:
                                tw, ty, tx, tz, _, _, _ = turn_coords
                                yaw = self.get_yaw(tw, ty, tx, tz)
                                yaw_err = abs(math.atan2(
                                    math.sin(target_yaw_enu - yaw),
                                    math.cos(target_yaw_enu - yaw),
                                ))
                                if progress >= 1.0 and yaw_err < yaw_tol:
                                    break
                            if elapsed > turn_duration + 5.0:
                                break
                            rate.sleep()

                    self.set_command(torch.zeros(3, dtype=torch.float32), 0.0, yaw)
                    goal_handle.succeed()
                    result_msg.result = "Goal reached successfully."
                    self._record_leg_result("success", 0.0)
                    return result_msg

                elif blocked_handle > 60:
                    self.set_command(torch.zeros(3, dtype=torch.float32), 0.0, yaw)
                    goal_handle.abort()
                    result_msg.result = "Goal aborted due to being blocked."
                    self._record_leg_result("fail", 500.0)
                    return result_msg

                rate.sleep()
        finally:
            self.monitoring_collisions = False

        goal_handle.abort()
        result_msg.result = "Node shutting down."
        return result_msg

    def halt(self, yaw: float = None):
        if yaw is None:
            with self.setpoint_lock:
                yaw = self.cmd_yaw
        self.set_command(torch.zeros(3, dtype=torch.float32), 0.0, yaw)

    def cancel_callback(self, goal_handle):
        self.get_logger().info("Received cancel request. Halting drone...")
        self.halt()
        return CancelResponse.ACCEPT

    def goal_callback(self, goal_request):
        self.get_logger().info(
            f"Received target destination request: x={goal_request.x}, y={goal_request.y}, z={goal_request.z}, yaw={goal_request.yaw}"
        )
        return GoalResponse.ACCEPT

    def _launch_proc(self, command: str, capture_output: bool = False):
        return subprocess.Popen(
            command,
            shell=True,
            executable="/bin/bash",
            stdout=subprocess.PIPE if capture_output else subprocess.DEVNULL,
            stderr=subprocess.STDOUT if capture_output else subprocess.DEVNULL,
            text=capture_output,
            bufsize=1 if capture_output else -1,
            start_new_session=True,
        )

    def _kill_proc(self, proc):
        if proc is not None and proc.poll() is None:
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGINT)
                proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
            except ProcessLookupError:
                pass
        if proc is not None and proc.stdout is not None:
            try:
                proc.stdout.close()
            except OSError:
                pass

    def start_slam(self, n_drones: int = 1):
        drones_arg = ",".join(f"drone{i}" for i in range(1, n_drones + 1))
        return self._launch_proc(
            "cd ~/IntelRobotics_project/Collaborative-UAV-Search/ros2_ws && "
            "source install/setup.bash && ros2 launch slam_backend multi_slam_stack.launch.py "
            "auto_install_deps:=false "
            f"drones:={drones_arg} "
            "drone1_spawn:=0.0,0.0,0.0,0.0 "
            "drone2_spawn:=3.25,0.0,0.0,3.1416 "
            "drone3_spawn:=0.0,-2.0,0.0,3.1416"
        )

    def start_sim(self, n_drones: int = 1):
        proc = self._launch_proc(
            f"cd ~/IntelRobotics_project/Collaborative-UAV-Search && python3 -u start.py --drones {n_drones}",
            capture_output=True,
        )
        state = {
            "started": False,
            "started_at": None,
            "params_applied": set(),
            "last_lines": [],
            "lock": threading.Lock(),
        }

        def _drain_sim_stdout():
            try:
                for line in proc.stdout:
                    with state["lock"]:
                        state["last_lines"].append(line.rstrip())
                        if len(state["last_lines"]) > 15:
                            state["last_lines"].pop(0)
                        if f"Started {n_drones} drone(s) with PX4" in line:
                            state["started"] = True
                            state["started_at"] = time.monotonic()
                        for i in range(1, n_drones + 1):
                            if f"Applied PX4 params (instance {i - 1} / drone{i})" in line:
                                state["params_applied"].add(i)
            except (ValueError, OSError):
                pass

        threading.Thread(target=_drain_sim_stdout, daemon=True).start()
        return proc, state

    def start_UXRCE_DDS_agent(self):
        return self._launch_proc(
            "cd ~/IntelRobotics_project/Collaborative-UAV-Search/ros2_ws && "
            "source install/setup.bash && MicroXRCEAgent udp4 -p 8888"
        )

    def wait_for_slam_ready(self, slam_proc, n_drones: int = 1, timeout=120.0) -> bool:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if slam_proc.poll() is not None:
                self.get_logger().error(
                    f"SLAM process exited prematurely with code {slam_proc.returncode}."
                )
                return False

            active_pairs = {(name, ns.strip('/')) for name, ns in self.get_node_names_and_namespaces()}
            active_names = {name for name, _ in active_pairs}
            has_core = {'slam_backend', 'octomap_server'}.issubset(active_names)
            has_frontends = all(
                f'drone{i}_keyframe_processor' in active_names
                and ('fastlio_mapping', f'drone{i}') in active_pairs
                for i in range(1, n_drones + 1)
            )
            has_points_sub = all(
                self.count_subscribers(f'/drone{i}/points') >= 2
                and self.count_subscribers(f'/drone{i}/imu') >= 1
                for i in range(1, n_drones + 1)
            )
            has_octomap_pub = self.count_publishers('/occupied_cells_vis_array') > 0

            if has_core and has_frontends and has_points_sub and has_octomap_pub:
                self.get_logger().info(
                    f"SLAM stack fully ready for {n_drones} drone(s). Launching simulation..."
                )
                return True

            time.sleep(0.25)

        self.get_logger().error(
            f"SLAM readiness timed out ({n_drones} drones). "
            f"octomap_pub={self.count_publishers('/occupied_cells_vis_array')}"
        )
        return False

    def wait_for_sim_process_ready(self, sim_proc, sim_state, n_drones: int, timeout=120.0) -> bool:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if sim_proc.poll() is not None:
                with sim_state["lock"]:
                    tail = "\n".join(sim_state["last_lines"])
                self.get_logger().error(
                    f"Simulation process exited prematurely with code {sim_proc.returncode}.\n{tail}"
                )
                return False

            with sim_state["lock"]:
                started = sim_state["started"]
                started_at = sim_state["started_at"]
                params_ready = len(sim_state["params_applied"]) >= n_drones

            has_clock = self.count_publishers('/clock') > 0
            fallback_ready = (
                started and started_at is not None
                and (time.monotonic() - started_at) >= 15.0
                and has_clock
            )
            if (started and params_ready and has_clock) or fallback_ready:
                self.get_logger().info(
                    f"Simulation & PX4 SITL ready for {n_drones} drone(s). Launching MicroXRCEAgent..."
                )
                return True

            time.sleep(0.25)

        self.get_logger().error(f"Simulation readiness timed out ({n_drones} drones).")
        return False

    def wait_for_sim_ready(self, active_nodes, slam_proc, sim_proc, agent_proc, timeout=90.0) -> bool:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if slam_proc.poll() is not None or sim_proc.poll() is not None or agent_proc.poll() is not None:
                self.get_logger().error("A background stack process exited while waiting for readiness.")
                return False
            ready = True
            for node in active_nodes:
                coords = node.get_coords()
                with node.mutex:
                    has_map = node.octomap_node_points is not None
                px4_ready = (
                    node.nav_state != VehicleStatus.NAVIGATION_STATE_MAX
                    and node.px4_odom_received
                    and node.px4_imu_received
                )
                if coords is None or not has_map or not px4_ready:
                    ready = False
                    break
            if ready:
                self.get_logger().info(
                    f"MicroXRCEAgent, PX4 telemetry, TF & OctoMap ready for {len(active_nodes)} drone(s)."
                )
                return True
            time.sleep(0.2)
        self.get_logger().error(f"wait_for_sim_ready timed out for {len(active_nodes)} drone(s).")
        return False

    def _get_mission_routes(self, n_drones: int):
        # Origin (0, 0, 0) corresponds to drone_spawn_0 in world.sdf: (5.85, -3.90, 0.06, yaw=0.0)
        # All drones spawn in room_10; multi-drone routes split the goal rooms across drones.
        if n_drones == 1:
            return {
                1: [
                    (2.65, -2.30, 1.65, 90.0),    # Goal 1:  room_10
                    (1.59, 0.10, 1.30, 0.0),      # Align:   wall_10 door
                    (2.35, 1.90, 1.15, 270.0),    # Goal 11: room_11
                    (0.94, 3.70, 1.30, 0.0),      # Align:   wall_11 door
                    (0.15, 5.70, 1.70, 45.0),     # Goal 7:  room_12
                    (2.15, 10.10, 1.35, 315.0),   # Goal 2:  room_12
                    (-1.05, 8.26, 1.20, 0.0),     # Align:   wall_6 door
                    (-2.85, 8.26, 1.20, 0.0),     # Corridor room_9 (wall_6)
                    (-2.85, 6.61, 1.20, 0.0),     # Corridor room_9 (wall_5)
                    (-6.15, 6.65, 1.00, 135.0),   # Goal 5:  room_7
                    (-6.86, 7.10, 1.20, 0.0),     # Align:   wall_9 door
                    (-5.65, 9.70, 1.30, 225.0),   # Goal 8:  room_8
                    (-6.86, 7.10, 1.20, 0.0),     # Align:   exit room_8
                    (-9.85, 5.59, 1.20, 0.0),     # Corridor room_4 (wall_1)
                    (-9.85, 1.84, 1.20, 0.0),     # Corridor room_4 (wall_0)
                    (-12.35, 2.90, 0.90, 180.0),  # Goal 9:  room_1
                    (-9.85, 1.84, 1.20, 0.0),     # Corridor room_4 (exit room_1)
                    (-9.85, -1.04, 1.30, 0.0),    # Corridor room_4 (wall_1)
                    (-7.50, -1.70, 1.20, 60.0),   # Goal 6:  room_5
                    (-9.85, -1.04, 1.30, 0.0),    # Corridor room_4 (exit room_5)
                    (-9.85, -2.13, 1.40, 0.0),    # Corridor room_4 (wall_0)
                    (-14.05, -2.40, 1.60, 300.0), # Goal 3:  room_0
                    (-9.85, -2.13, 1.30, 0.0),    # Corridor room_4 (exit room_0)
                    (-9.85, 3.90, 1.20, 0.0),     # Corridor room_4 midpoint
                ],
            }
        if n_drones == 2:
            return {
                # Drone 1: room_10, room_11, room_12
                1: [
                    (2.65, -2.30, 1.65, 90.0),    # Goal 1:  room_10 (parallel in room)
                    ("wall_10", [
                        (1.59, 0.10, 1.30, 0.0),  # Align:   wall_10 door
                        (2.35, 1.90, 1.15, 270.0),# Goal 11: room_11 (clear of wall_10)
                    ]),
                    ("wall_11", [
                        (0.94, 3.70, 1.30, 0.0),  # Align:   wall_11 door
                        (0.15, 5.70, 1.70, 45.0), # Goal 7:  room_12 (clear of wall_11)
                    ]),
                    (2.15, 10.10, 1.35, 315.0),   # Goal 2:  room_12 (parallel in room)
                ],
                # Drone 2: room_7, room_8, room_1, room_5, room_0
                2: [
                    ("wall_10", [
                        (1.59, 0.10, 1.30, 0.0),  # Transit: wall_10 door
                        (1.59, 1.90, 1.30, 0.0),  # Clear wall_10 inside room_11
                    ]),
                    ("wall_11", [
                        (0.94, 3.70, 1.30, 0.0),  # Transit: wall_11 door
                        (0.50, 5.20, 1.30, 0.0),  # Clear wall_11 inside room_12
                    ]),
                    ("wall_6", [
                        (-1.05, 8.26, 1.20, 0.0), # Transit: wall_6 door
                        (-2.85, 8.26, 1.20, 0.0), # Corridor room_9 (wall_6)
                    ]),
                    ("wall_5", [
                        (-2.85, 6.61, 1.20, 0.0), # Corridor room_9 (wall_5)
                        (-6.15, 6.65, 1.00, 135.0),# Goal 5: room_7
                    ]),
                    (-6.86, 7.10, 1.20, 0.0),     # Align:   wall_9 door
                    (-5.65, 9.70, 1.30, 225.0),   # Goal 8:  room_8
                    (-6.86, 7.10, 1.20, 0.0),     # Align:   exit room_8
                    (-9.85, 5.59, 1.20, 0.0),     # Corridor room_4 (wall_1)
                    (-9.85, 1.84, 1.20, 0.0),     # Corridor room_4 (wall_0)
                    (-12.35, 2.90, 0.90, 180.0),  # Goal 9:  room_1
                    (-9.85, 1.84, 1.20, 0.0),     # Corridor room_4 (exit room_1)
                    (-9.85, -1.04, 1.30, 0.0),    # Corridor room_4 (wall_1)
                    (-7.50, -1.70, 1.20, 60.0),   # Goal 6:  room_5
                    (-9.85, -1.04, 1.30, 0.0),    # Corridor room_4 (exit room_5)
                    (-9.85, -2.13, 1.40, 0.0),    # Corridor room_4 (wall_0)
                    (-14.05, -2.40, 1.60, 300.0), # Goal 3:  room_0
                ],
            }
        # n_drones == 3
        return {
            # Drone 1: room_10, room_11, room_12
            1: [
                (2.65, -2.30, 1.65, 90.0),        # Goal 1:  room_10 (parallel in room)
                ("wall_10", [
                    (1.59, 0.10, 1.30, 0.0),      # Align:   wall_10 door
                    (2.35, 1.90, 1.15, 270.0),    # Goal 11: room_11 (clear of wall_10)
                ]),
                ("wall_11", [
                    (0.94, 3.70, 1.30, 0.0),      # Align:   wall_11 door
                    (0.15, 5.70, 1.70, 45.0),     # Goal 7:  room_12 (clear of wall_11)
                ]),
                (2.15, 10.10, 1.35, 315.0),       # Goal 2:  room_12 (parallel in room)
            ],
            # Drone 2: room_7, room_8
            2: [
                ("wall_10", [
                    (1.59, 0.10, 1.30, 0.0),      # Transit: wall_10 door
                    (1.59, 1.90, 1.30, 0.0),      # Clear wall_10 inside room_11
                ]),
                ("wall_11", [
                    (0.94, 3.70, 1.30, 0.0),      # Transit: wall_11 door
                    (0.50, 5.20, 1.30, 0.0),      # Clear wall_11 inside room_12
                ]),
                ("wall_6", [
                    (-1.05, 8.26, 1.20, 0.0),     # Transit: wall_6 door
                    (-2.85, 8.26, 1.20, 0.0),     # Corridor room_9 (wall_6)
                ]),
                ("wall_5", [
                    (-2.85, 6.61, 1.20, 0.0),     # Corridor room_9 (wall_5)
                    (-6.15, 6.65, 1.00, 135.0),   # Goal 5:  room_7
                ]),
                (-6.86, 7.10, 1.20, 0.0),         # Align:   wall_9 door
                (-5.65, 9.70, 1.30, 225.0),       # Goal 8:  room_8
            ],
            # Drone 3: room_1, room_5, room_0
            3: [
                ("wall_10", [
                    (1.59, 0.10, 1.30, 0.0),      # Transit: wall_10 door
                    (1.59, 1.90, 1.30, 0.0),      # Clear wall_10 inside room_11
                ]),
                ("wall_11", [
                    (0.94, 3.70, 1.30, 0.0),      # Transit: wall_11 door
                    (0.50, 5.20, 1.30, 0.0),      # Clear wall_11 inside room_12
                ]),
                ("wall_6", [
                    (-1.05, 8.26, 1.20, 0.0),     # Transit: wall_6 door
                    (-2.85, 8.26, 1.20, 0.0),     # Corridor room_9 (wall_6)
                ]),
                ("wall_5", [
                    (-2.85, 6.61, 1.20, 0.0),     # Corridor room_9 (wall_5)
                    (-6.86, 6.65, 1.20, 0.0),     # Clear wall_5 inside room_7
                ]),
                (-9.85, 5.59, 1.20, 0.0),         # Corridor room_4 (wall_1)
                (-9.85, 1.84, 1.20, 0.0),         # Corridor room_4 (wall_0)
                (-12.35, 2.90, 0.90, 180.0),      # Goal 9:  room_1
                (-9.85, 1.84, 1.20, 0.0),         # Corridor room_4 (exit room_1)
                (-9.85, -1.04, 1.30, 0.0),        # Corridor room_4 (wall_1)
                (-7.50, -1.70, 1.20, 60.0),       # Goal 6:  room_5
                (-9.85, -1.04, 1.30, 0.0),        # Corridor room_4 (exit room_5)
                (-9.85, -2.13, 1.40, 0.0),        # Corridor room_4 (wall_0)
                (-14.05, -2.40, 1.60, 300.0),     # Goal 3:  room_0
            ],
        }

    def _run_drone_route(self, node, steps, door_locks):
        total_wps = sum(len(item[1]) if isinstance(item[0], str) else 1 for item in steps)
        completed_wps = 0
        for item in steps:
            if isinstance(item[0], str):
                door_name, wps = item
                lock = door_locks[door_name]
            else:
                door_name, wps, lock = None, [item], None

            if lock is not None:
                node.get_logger().info(f"Drone {node.drone_id} waiting for door '{door_name}'...")
                lock.acquire()
                node.get_logger().info(f"Drone {node.drone_id} crossing door '{door_name}'.")
            try:
                for wx, wy, wz, wyaw in wps:
                    cmd = (
                        "cd ~/IntelRobotics_project/Collaborative-UAV-Search/ros2_ws && "
                        "source install/setup.bash && "
                        f"ros2 action send_goal /drone{node.drone_id}/target_setpoint_coordinates "
                        "custom_action_interfaces/action/TargetSetpointCoordinates "
                        f"\"{{x: {wx}, y: {wy}, z: {wz}, yaw: {wyaw}}}\""
                    )
                    try:
                        subprocess.run(cmd, shell=True, executable="/bin/bash", timeout=150)
                    except subprocess.TimeoutExpired:
                        node.get_logger().error(f"Drone {node.drone_id} mission leg timed out.")
                        node.goal_status = "fail"
                        node.total_penalty += 500.0
                    completed_wps += 1
                    if node.goal_status == "fail":
                        remaining = total_wps - completed_wps
                        node.total_penalty += 500.0 * remaining
                        return
            finally:
                if lock is not None:
                    lock.release()

    def run_mission(self, active_nodes):
        routes = self._get_mission_routes(len(active_nodes))
        door_locks = {d: threading.Lock() for d in ('wall_10', 'wall_11', 'wall_6', 'wall_5')}
        threads = [
            threading.Thread(target=self._run_drone_route, args=(node, routes[node.drone_id], door_locks))
            for node in active_nodes
        ]
        for t in threads:
            t.start()
        for t in threads:
            t.join()

    def objective_function(self, x):
        v_max, kr, kd, kdelta, kndrone, kddrone = [float(val) for val in x]
        self.get_logger().info(
            f"=== BO Trial (1->2->3 drones): v_max={v_max:.3f}, kr={kr:.3f}, "
            f"kd={kd:.3f}, kdelta={kdelta:.3f}, kndrone={kndrone:.3f}, kddrone={kddrone:.3f} ==="
        )

        trial_total_penalty = 0.0
        max_boot_retries = 3
        for n_drones in (1, 2, 3):
            active_nodes = [n for n in self.fleet_nodes if n.drone_id <= n_drones]
            stage_completed = False

            for attempt in range(1, max_boot_retries + 1):
                for node in self.fleet_nodes:
                    node.v_max, node.kr, node.kd, node.kdelta = v_max, kr, kd, kdelta
                    node.kndrone, node.kddrone = kndrone, kddrone
                    node.n_drones = n_drones
                    node.active = (node.drone_id <= n_drones)
                    node.total_penalty = 0.0
                    node.clearance_penalty = 0.0
                    node.fail_penalty = 0.0
                    node.elapsed_time = 0.0
                    node.goal_status = "fail"
                    node.d_closest_drone = float('inf')
                    node.px4_roll = 0.0
                    node.px4_pitch = 0.0
                    node.px4_alt = 0.0
                    node.px4_odom_received = False
                    node.px4_imu_received = False
                    node.monitoring_collisions = False
                    node.px4_impact_detected = False
                    node.px4_impact_info = ""
                    node.set_command(torch.zeros(3, dtype=torch.float32), 0.0, 0.0)
                    node.tf_buffer.clear()
                    with node.mutex:
                        node.octomap_node_points = None
                    node.nav_state = VehicleStatus.NAVIGATION_STATE_MAX

                self.get_logger().info(
                    f"--- Starting {n_drones}-drone stage (attempt {attempt}/{max_boot_retries}) ---"
                )
                slam = sim = uxrce_agent = None
                try:
                    slam = self.start_slam(n_drones)
                    if not self.wait_for_slam_ready(slam, n_drones, timeout=120.0):
                        self.get_logger().warn(f"SLAM boot failed ({n_drones} drones); retrying without penalizing...")
                        continue

                    sim, sim_state = self.start_sim(n_drones)
                    if not self.wait_for_sim_process_ready(sim, sim_state, n_drones, timeout=120.0):
                        self.get_logger().warn(f"Sim boot failed ({n_drones} drones); retrying without penalizing...")
                        continue

                    uxrce_agent = self.start_UXRCE_DDS_agent()
                    if not self.wait_for_sim_ready(active_nodes, slam, sim, uxrce_agent, timeout=90.0):
                        self.get_logger().warn(
                            f"Agent/PX4/SLAM telemetry timed out ({n_drones} drones); retrying without penalizing..."
                        )
                        continue

                    time.sleep(3.0)  # Let PX4-ROS2 bridge & initial OctoMap cells settle
                    self.run_mission(active_nodes)
                    stage_penalty = sum(node.total_penalty for node in active_nodes)
                    trial_total_penalty += stage_penalty
                    stage_completed = True
                    self.get_logger().info(f"--- {n_drones}-drone stage penalty: {stage_penalty:.3f} ---")
                    break
                finally:
                    for node in self.fleet_nodes:
                        node.active = False
                        node.monitoring_collisions = False
                    self._kill_proc(slam)
                    self._kill_proc(uxrce_agent)
                    self._kill_proc(sim)
                    time.sleep(3.0)

            if not stage_completed:
                self.get_logger().error(
                    f"Stage ({n_drones} drones) failed to boot after {max_boot_retries} attempts."
                )
                trial_total_penalty += 15000.0

        self.total_penalty = trial_total_penalty
        self.get_logger().info(f"=== Trial Total Penalty (1+2+3 drones): {trial_total_penalty:.3f} ===")
        return float(trial_total_penalty)

    def bayesian_optimization(self):
        space = [
            Real(1.0, 4.0, name='v_max'),
            Real(0.2, 8.0, name='kr'),
            Real(0.2, 8.0, name='kd'),
            Real(0.2, 8.0, name='kdelta'),
            Real(0.2, 8.0, name='kndrone'),
            Real(0.2, 8.0, name='kddrone'),
        ]

        initial_params = [[2.835, 0.255, 0.380, 4.293, 1.0, 0.5]]

        result = gp_minimize(
            self.objective_function,
            space,
            x0=initial_params,
            n_calls=20,
            n_initial_points=5,
            random_state=42
        )

        print(
            f"Best parameters: v_max={result.x[0]:.4f}, kr={result.x[1]:.4f}, "
            f"kd={result.x[2]:.4f}, kdelta={result.x[3]:.4f}, "
            f"kndrone={result.x[4]:.4f}, kddrone={result.x[5]:.4f}"
        )
        print(f"Minimum penalty: {result.fun:.4f}")
        plot_convergence(result)


def main(args=None):
    rclpy.init(args=args)
    cli_args = rclpy.utilities.remove_ros_args(sys.argv)[1:]
    n_drones = int(cli_args[0]) if cli_args else 1
    nodes = [DroneFlight(drone_id=i, n_drones=n_drones) for i in (1, 2, 3)]
    nodes[0].fleet_nodes = nodes

    executor = MultiThreadedExecutor()
    for node in nodes:
        executor.add_node(node)

    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    try:
        nodes[0].bayesian_optimization()
    finally:
        for node in nodes:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()