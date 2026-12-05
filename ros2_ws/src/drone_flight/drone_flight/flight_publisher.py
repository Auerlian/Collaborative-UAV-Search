import argparse
import math
import sys
import threading
import time
import torch

# Prevent 3 separate drone_flight processes from spawning 3x8 OpenMP threads on small [1800, 3] tensors
torch.set_num_threads(1)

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
from drone_flight.heading import enu_to_ned_yaw, TravelHeading
from px4_msgs.msg import (
    OffboardControlMode,
    SensorCombined,
    TrajectorySetpoint,
    VehicleCommand,
    VehicleOdometry,
    VehicleStatus,
)
from visualization_msgs.msg import MarkerArray

DRONE_SCALE = 0.6  # Revertable: set to 1.0 when using full-size x500

# Best zero-crash 1d/2d/3d parameters from Speed Test 2 (seed=602, Trial #23, penalty=824.62)
BEST_V_MAX = 1.8082
BEST_KR = 1.4270
BEST_KD = 1.1784
BEST_KDELTA = 4.4456
BEST_KNDRONE = 0.1140
BEST_KDDRONE = 1.5262


class DroneFlight(Node):

    def __init__(self, drone_id: int = 1, n_drones: int | None = None):
        if drone_id not in range(1, 6):
            raise ValueError(f"drone_id must be between 1 and 5, got {drone_id}")
        super().__init__(f'drone_flight_{drone_id}')
        self.set_parameters([Parameter('use_sim_time', Parameter.Type.BOOL, True)])

        default_n = drone_id if n_drones is None else int(n_drones)
        self.declare_parameter('n_drones', default_n)
        # Face the way it travels while moving (heading.py). Off: the heading is held in transit, as before.
        self.declare_parameter('face_travel', False)
        declared_n = int(self.get_parameter('n_drones').value)
        if declared_n not in range(1, 6):
            raise ValueError(f"n_drones must be between 1 and 5, got {declared_n}")
        if declared_n < drone_id:
            self.get_logger().warn(
                f"n_drones={declared_n} is less than drone_id={drone_id}; clamping n_drones to {drone_id}."
            )
            declared_n = drone_id

        self.drone_id = drone_id
        self.n_drones = declared_n
        self.d_closest_drone = float('inf')

        self.v_max = BEST_V_MAX
        self.kr = BEST_KR
        self.kd = BEST_KD
        self.kdelta = BEST_KDELTA
        self.kndrone = BEST_KNDRONE
        self.kddrone = BEST_KDDRONE

        self.octomap_node_points = None
        self._cached_octomap_msg = None
        self._cached_octomap_pts = None
        self._cached_octomap_hs = None
        self.mutex = threading.Lock()
        self.setpoint_lock = threading.Lock()
        self.cmd_v_best = torch.zeros(3, dtype=torch.float32)
        self.cmd_speed = 0.0
        self.cmd_yaw = 0.0
        self.cmd_target_yaw = float('nan')
        self.cmd_hold_xyz = None
        self.nav_state = VehicleStatus.NAVIGATION_STATE_MAX
        self.arming_state = VehicleStatus.ARMING_STATE_DISARMED
        self.pre_flight_checks_pass = False

        self.px4_roll = 0.0
        self.px4_pitch = 0.0
        self.px4_alt = 0.0
        self.px4_odom_received = False
        self.px4_imu_received = False
        self.monitoring_collisions = False
        self.px4_impact_detected = False
        self.px4_impact_info = ""
        self.px4_flip_detected = False

        r_floor = 0.55 if DRONE_SCALE <= 0.65 else 0.8
        self.radius = [5.0, 4.0, 3.0, 2.0, 1.5, 1.0, r_floor]

        # Separate callback groups so execute_callback does not block subscribers/TF/heartbeat/cancel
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

        status_ver = int(getattr(VehicleStatus, 'MESSAGE_VERSION', 0) or 0)
        status_suffix = f'_v{status_ver}' if status_ver > 0 else ''
        cmd_ver = int(getattr(VehicleCommand, 'MESSAGE_VERSION', 0) or 0)
        cmd_suffix = f'_v{cmd_ver}' if cmd_ver > 0 else ''

        self.status_sub = self.create_subscription(
            VehicleStatus,
            f'/drone{self.drone_id}/fmu/out/vehicle_status{status_suffix}',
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
            f'/drone{self.drone_id}/fmu/in/vehicle_command{cmd_suffix}',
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

        # Dedicated 20 Hz timer to keep PX4 offboard heartbeat & setpoint alive
        self.heartbeat_timer = self.create_timer(
            0.05,
            self.offboard_heartbeat_timer_callback,
            callback_group=self.heartbeat_cb_group
        )

        self.get_logger().info(
            f"Initialized drone_flight_{self.drone_id} (n_drones={self.n_drones}) | "
            f"v_max={self.v_max}, kr={self.kr}, kd={self.kd}, kdelta={self.kdelta}, "
            f"kndrone={self.kndrone}, kddrone={self.kddrone}"
        )

    def get_coords(self, drone_id: int | None = None):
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
        if self.n_drones <= 1:
            return []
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

        if msg is not self._cached_octomap_msg:
            pts_list = [
                (p.x, p.y, p.z, 0.5 * (m.scale.x if m.scale.x > 0.0 else 0.2))
                for m in msg.markers
                if m.ns == 'map'
                for p in m.points
            ]
            self._cached_octomap_msg = msg
            if pts_list:
                raw = torch.tensor(pts_list, dtype=torch.float32)
                self._cached_octomap_pts = raw[:, :3]
                self._cached_octomap_hs = raw[:, 3]
            else:
                self._cached_octomap_pts = None
                self._cached_octomap_hs = None

        if self._cached_octomap_pts is None:
            return None, float('inf')

        pts = self._cached_octomap_pts
        half_s_all = self._cached_octomap_hs
        dx = pts[:, 0] - u
        dy = pts[:, 1] - v
        dz = pts[:, 2] - g

        d_N = torch.sqrt(dx * dx + dy * dy + dz * dz)
        extra_s = torch.clamp(half_s_all - 0.1, min=0.0)
        d_eff = d_N - extra_s

        # Ignore self-hits on the drone's own frame/mast (scaled with DRONE_SCALE)
        valid = (d_N > 0.30 * DRONE_SCALE) & (d_eff <= max_radius)
        if not torch.any(valid):
            return None, float('inf')

        dx, dy, dz, d_N, d_eff, half_s = (
            dx[valid], dy[valid], dz[valid], d_N[valid], d_eff[valid], half_s_all[valid]
        )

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

        octomap_node_radius = (0.2 * math.sqrt(3.0)) / 2.0
        drone_radius = ((0.3845 * math.sqrt(3.0)) / 2.0) if DRONE_SCALE <= 0.65 else (0.63 * math.sqrt(3.0)) / 2.0
        rsn = torch.clamp(half_s, min=octomap_node_radius) + drone_radius
        phi = torch.atan2(rsn, d_N)

        # Keep floor cutoff at -theta_max, but include overhead obstacles (e.g. hanging lamps) whose cone overlaps +theta_max
        in_pitch = (theta_p >= -theta_max) & ((theta_p - phi) <= theta_max)
        if not torch.any(in_pitch):
            return None, float('inf')

        theta_y = theta_y[in_pitch]
        theta_p = theta_p[in_pitch]
        d_N = d_N[in_pitch]
        d_eff = d_eff[in_pitch]
        rsn = rsn[in_pitch]
        phi = phi[in_pitch]
        d_min = d_eff.min().item()

        theta_y_pos = torch.where(theta_y >= 0.0, theta_y, 2.0 * math.pi + theta_y)
        iN = torch.floor(theta_y_pos / a).to(torch.long) % num_yaw_bins
        jN = torch.floor((theta_max - theta_p) / a).to(torch.long)

        n_rad = torch.clamp(torch.floor(phi / a).to(torch.long), 0, num_yaw_bins // 2)
        l_N = torch.clamp(d_N - rsn, min=0.0)

        return {
            'd_N': d_eff,
            'iN': iN,
            'jN': jN,
            'n_rad': n_rad,
            'l_N': l_N,
        }, d_min

    def build_histogram_for_radius(self, obs, radius):
        bins = torch.zeros((120, 30), dtype=torch.float32)
        if obs is None:
            return bins

        mask_r = obs['d_N'] <= radius
        if not torch.any(mask_r):
            return bins

        iN = obs['iN'][mask_r]
        jN = obs['jN'][mask_r]
        n_rad = obs['n_rad'][mask_r]
        l_N = obs['l_N'][mask_r]

        b_param = 1.0
        a_param = 1.0 + b_param * (((2.0 * radius - 1.0) / 2.0) ** 2)
        weights = torch.clamp(a_param - b_param * (l_N ** 2), min=1e-3)

        for n_val in torch.unique(n_rad).tolist():
            m = n_rad == n_val
            i_sub, j_sub, w_sub = iN[m], jN[m], weights[m]

            offsets = torch.arange(-n_val, n_val + 1, dtype=torch.long)
            span = offsets.numel()

            i_grid = ((i_sub[:, None] + offsets[None, :]) % 120).unsqueeze(2).expand(-1, span, span)
            j_grid = (j_sub[:, None] + offsets[None, :]).unsqueeze(1).expand(-1, span, span)
            w_grid = w_sub[:, None, None].expand(-1, span, span)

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
        alpha_ndrone = math.exp(-self.kndrone * max(0, self.n_drones - 1))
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

    def set_command(
        self,
        v_best: torch.Tensor,
        speed: float,
        yaw: float,
        target_yaw: float = float('nan'),
        hold_xyz: tuple[float, float, float] | None = None,
    ):
        with self.setpoint_lock:
            self.cmd_v_best = v_best.detach().clone()
            self.cmd_speed = float(speed)
            self.cmd_yaw = float(yaw)
            self.cmd_target_yaw = float(target_yaw)
            self.cmd_hold_xyz = hold_xyz

    def offboard_heartbeat_timer_callback(self):
        if self.nav_state == getattr(VehicleStatus, 'NAVIGATION_STATE_AUTO_LAND', 18):
            return
        with self.setpoint_lock:
            v_best = self.cmd_v_best
            speed = self.cmd_speed
            yaw = self.cmd_yaw
            target_yaw = self.cmd_target_yaw
            hold_xyz = self.cmd_hold_xyz

        self.publish_offboard_heartbeat()
        if speed == 0.0 and hold_xyz is not None and self.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD:
            coords = self.get_coords()
            if coords is not None:
                _, _, _, _, cu, cv, cg = coords
                hx, hy, hz = hold_xyz
                vx_enu = max(-0.20, min(0.20, 0.6 * (hx - cu)))
                vy_enu = max(-0.20, min(0.20, 0.6 * (hy - cv)))
                vz_enu = max(-0.25, min(0.25, 0.8 * (hz - cg)))
                msg = TrajectorySetpoint()
                msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
                msg.position = [float('nan'), float('nan'), float('nan')]
                msg.acceleration = [float('nan'), float('nan'), float('nan')]
                msg.velocity = [float(vy_enu), float(vx_enu), float(-vz_enu)]
                msg.yaw = float(target_yaw)
                msg.yawspeed = float('nan') if math.isfinite(target_yaw) else 0.0
                self.publisher_trajectory.publish(msg)
                return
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
        self.arming_state = msg.arming_state
        self.pre_flight_checks_pass = bool(msg.pre_flight_checks_pass)

    def vehicle_odometry_callback(self, msg):
        q = msg.q  # Hamilton [w, x, y, z], FRD -> NED
        if all(math.isfinite(float(val)) for val in q):
            w, x, y, z = float(q[0]), float(q[1]), float(q[2]), float(q[3])
            self.px4_roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
            self.px4_pitch = math.asin(max(-1.0, min(1.0, 2.0 * (w * y - z * x))))
            if self.monitoring_collisions and (
                abs(self.px4_roll) > math.radians(55.0) or abs(self.px4_pitch) > math.radians(55.0)
            ):
                self.px4_flip_detected = True
        if math.isfinite(float(msg.position[2])):
            self.px4_alt = -float(msg.position[2])  # NED z-down -> altitude up
        self.px4_odom_received = True

    def sensor_combined_callback(self, msg):
        ax, ay, az = (float(v) for v in msg.accelerometer_m_s2)
        gx, gy, gz = (float(v) for v in msg.gyro_rad)
        if not (math.isfinite(ax) and math.isfinite(ay) and math.isfinite(az)):
            return
        self.px4_imu_received = True
        if not self.monitoring_collisions:
            return
        lat_accel = math.hypot(ax, ay)
        total_accel = math.sqrt(ax * ax + ay * ay + az * az)
        gyro_rate = math.sqrt(gx * gx + gy * gy + gz * gz) if (
            math.isfinite(gx) and math.isfinite(gy) and math.isfinite(gz)
        ) else 0.0
        if lat_accel > 10.0 or total_accel > 30.0 or az > 3.0 or gyro_rate > 10.0:
            self.px4_impact_detected = True
            self.px4_impact_info = (
                f"lat={lat_accel:.1f}, total={total_accel:.1f}, az={az:.1f} m/s^2, gyro={gyro_rate:.1f} rad/s"
            )

    def halt(self, yaw: float | None = None):
        coords = self.get_coords()
        hold_xyz = None
        if coords is not None:
            cw, cy, cx, cz, cu, cv, cg = coords
            if yaw is None:
                yaw = self.get_yaw(cw, cy, cx, cz)
            if cg > 0.55:
                hold_xyz = (float(cu), float(cv), float(max(0.85, cg)))
        if yaw is None:
            with self.setpoint_lock:
                yaw = self.cmd_yaw
        self.set_command(torch.zeros(3, dtype=torch.float32), 0.0, yaw, hold_xyz=hold_xyz)

    def cancel_callback(self, goal_handle):
        self.get_logger().info("Received cancel request. Halting drone...")
        self.halt()
        return CancelResponse.ACCEPT

    def goal_callback(self, goal_request):
        self.get_logger().info(
            f"Received target destination request: x={goal_request.x}, y={goal_request.y}, "
            f"z={goal_request.z}, yaw={goal_request.yaw}"
        )
        return GoalResponse.ACCEPT

    def execute_callback(self, goal_handle):
        rate = self.create_rate(30.0)
        try:
            return self._execute_leg(goal_handle, rate)
        finally:
            self.monitoring_collisions = False
            self.destroy_rate(rate)

    def _execute_leg(self, goal_handle, rate):
        blocked_handle = 0
        offboard_lost_ticks = 0
        setpoint_counter = 0
        takeoff_climb = 1.5
        initial_z = None
        v_pre = torch.tensor([1.0, 0.0, 0.0], dtype=torch.float32)

        self.monitoring_collisions = False
        self.px4_impact_detected = False
        self.px4_impact_info = ""
        self.px4_flip_detected = False

        target_x = goal_handle.request.x
        target_y = goal_handle.request.y
        target_z = goal_handle.request.z
        target_turn_deg = goal_handle.request.yaw

        result_msg = TargetSetpointCoordinates.Result()
        takeoff_deadline = time.monotonic() + 120.0

        # --- Phase 1: Arm, Enter Offboard Mode, and Climb to Safe Altitude ---
        while rclpy.ok():
            if goal_handle.is_cancel_requested:
                self.halt()
                goal_handle.canceled()
                result_msg.result = "Goal canceled by operator."
                return result_msg

            if time.monotonic() > takeoff_deadline:
                reason = (
                    f"takeoff_timeout(120s, nav={self.nav_state}, arm={self.arming_state}, "
                    f"preflight={self.pre_flight_checks_pass}, alt={self.px4_alt:.2f}m)"
                )
                self.get_logger().error(f"Aborting takeoff -> {reason}")
                self.halt()
                goal_handle.abort()
                result_msg.result = "Goal aborted due to takeoff timeout."
                return result_msg

            if self.px4_odom_received and (
                abs(self.px4_roll) > math.radians(55.0) or abs(self.px4_pitch) > math.radians(55.0)
            ):
                self.get_logger().error(
                    f"Aborting takeoff (PX4 flipped) -> px4_roll={math.degrees(self.px4_roll):.1f}deg, "
                    f"px4_pitch={math.degrees(self.px4_pitch):.1f}deg, px4_alt={self.px4_alt:.2f}m"
                )
                self.halt()
                goal_handle.abort()
                result_msg.result = "Goal aborted due to physical crash during takeoff."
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

            if setpoint_counter >= 10 and (setpoint_counter - 10) % 15 == 0:
                if self.nav_state != VehicleStatus.NAVIGATION_STATE_OFFBOARD:
                    self.publish_vehicle_command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0)
                if self.arming_state != VehicleStatus.ARMING_STATE_ARMED:
                    self.publish_vehicle_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0)
            setpoint_counter += 1

            feedback_msg = TargetSetpointCoordinates.Feedback()
            feedback_msg.current_x = float(u)
            feedback_msg.current_y = float(v)
            feedback_msg.current_z = float(g)
            goal_handle.publish_feedback(feedback_msg)

            climb_target_z = min(initial_z + (takeoff_climb - 0.15), max(0.85, float(target_z) - 0.05))
            if g >= climb_target_z and self.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD:
                self.set_command(torch.zeros(3, dtype=torch.float32), 0.0, yaw)
                self.get_logger().info(f"Takeoff complete at z={g:.2f}m. Starting 3D-VFH navigation...")
                break

            rate.sleep()

        # --- Phase 2: 3D-VFH Obstacle-Avoiding Navigation to Goal ---
        nav_deadline = time.monotonic() + 140.0
        self.px4_impact_detected = False
        self.px4_impact_info = ""
        self.px4_flip_detected = False
        self.monitoring_collisions = True
        face_travel = bool(self.get_parameter('face_travel').value)
        travel_heading, heading_t = None, time.monotonic()

        try:
            while rclpy.ok():
                if goal_handle.is_cancel_requested:
                    self.halt()
                    goal_handle.canceled()
                    result_msg.result = "Goal canceled by operator."
                    return result_msg

                if time.monotonic() > nav_deadline:
                    reason = f"nav_timeout(140s) toward ({target_x:.2f},{target_y:.2f},{target_z:.2f})"
                    self.get_logger().error(f"Aborting leg -> {reason}")
                    self.halt()
                    goal_handle.abort()
                    result_msg.result = "Goal aborted due to navigation timeout."
                    return result_msg

                if self.nav_state != VehicleStatus.NAVIGATION_STATE_OFFBOARD:
                    offboard_lost_ticks += 1
                else:
                    offboard_lost_ticks = 0

                flipped = self.px4_flip_detected or (self.px4_odom_received and (
                    abs(self.px4_roll) > math.radians(55.0) or abs(self.px4_pitch) > math.radians(55.0)
                ))
                ground_hit = self.px4_odom_received and self.px4_alt < 0.25
                impact_hit = self.px4_impact_detected

                if impact_hit or flipped or ground_hit or offboard_lost_ticks > 25:
                    reason = (
                        f"impact={impact_hit}({self.px4_impact_info}), flipped={flipped}, "
                        f"roll={math.degrees(self.px4_roll):.1f}deg, pitch={math.degrees(self.px4_pitch):.1f}deg, "
                        f"alt={self.px4_alt:.2f}m, nav={self.nav_state}, offboard_lost={offboard_lost_ticks}"
                    )
                    self.get_logger().error(f"Aborting leg (PX4) -> {reason}")
                    self.halt()
                    goal_handle.abort()
                    result_msg.result = "Goal aborted due to physical crash or loss of OFFBOARD mode."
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

                obs, _ = self.extract_local_obstacles(points, u, v, g, yaw, valid_radii[0])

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
                    vbest, speed = fallback_vbest, min(fallback_speed, 0.25)

                if speed == 0.0:
                    blocked_handle += 1
                else:
                    blocked_handle = 0
                    v_pre = vbest

                target_yaw = float('nan')
                if face_travel:
                    if travel_heading is None:
                        travel_heading = TravelHeading(yaw)
                    now_t = time.monotonic()
                    dt, heading_t = min(0.2, now_t - heading_t), now_t
                    target_yaw = enu_to_ned_yaw(travel_heading.update(yaw, (vbest[0].item(), vbest[1].item()),
                                                                      speed, dt))
                self.set_command(vbest, speed, yaw, target_yaw)

                feedback_msg = TargetSetpointCoordinates.Feedback()
                feedback_msg.current_x = float(u)
                feedback_msg.current_y = float(v)
                feedback_msg.current_z = float(g)
                goal_handle.publish_feedback(feedback_msg)

                if (abs(drone_target_coords[0].item()) < 0.15 and
                    abs(drone_target_coords[1].item()) < 0.15 and
                    abs(drone_target_coords[2].item()) < 0.15):

                    use_abs_yaw = bool(getattr(goal_handle.request, 'use_yaw', False))
                    if use_abs_yaw:
                        target_yaw_enu = math.atan2(
                            math.sin(float(target_turn_deg)),
                            math.cos(float(target_turn_deg)),
                        )
                        err_enu = math.atan2(
                            math.sin(target_yaw_enu - yaw),
                            math.cos(target_yaw_enu - yaw),
                        )
                        delta_rad = -err_enu
                        should_turn = abs(delta_rad) > math.radians(3.0)
                    else:
                        angle_deg = float(target_turn_deg) % 360.0
                        should_turn = angle_deg > 0.0
                        delta_rad = (
                            math.radians(angle_deg)
                            if angle_deg <= 180.0
                            else math.radians(angle_deg - 360.0)
                        )
                        target_yaw_enu = math.atan2(
                            math.sin(yaw - delta_rad),
                            math.cos(yaw - delta_rad),
                        )
                    if should_turn:
                        start_yaw_ned = math.atan2(math.sin(math.pi / 2.0 - yaw), math.cos(math.pi / 2.0 - yaw))
                        yaw_tol = min(math.radians(3.0), max(math.radians(1.5), abs(delta_rad) * 0.5))
                        yaw_rate = math.radians(20.0)  # Slow turn rate (20 deg/s) for reliable SLAM tracking
                        turn_duration = max(abs(delta_rad) / yaw_rate, 1e-3)

                        turn_start = self.get_clock().now()
                        while rclpy.ok():
                            if goal_handle.is_cancel_requested:
                                self.halt(yaw)
                                goal_handle.canceled()
                                result_msg.result = "Goal canceled by operator."
                                return result_msg

                            if self.nav_state != VehicleStatus.NAVIGATION_STATE_OFFBOARD:
                                offboard_lost_ticks += 1
                            else:
                                offboard_lost_ticks = 0

                            turn_flipped = self.px4_flip_detected or (self.px4_odom_received and (
                                abs(self.px4_roll) > math.radians(55.0) or abs(self.px4_pitch) > math.radians(55.0)
                            ))
                            turn_ground_hit = self.px4_odom_received and self.px4_alt < 0.25

                            if self.px4_impact_detected or turn_flipped or turn_ground_hit or offboard_lost_ticks > 25:
                                reason = (
                                    f"turn_crash: impact={self.px4_impact_detected}({self.px4_impact_info}), "
                                    f"flipped={turn_flipped}, roll={math.degrees(self.px4_roll):.1f}deg, "
                                    f"pitch={math.degrees(self.px4_pitch):.1f}deg, alt={self.px4_alt:.2f}m, "
                                    f"nav={self.nav_state}, offboard_lost={offboard_lost_ticks}"
                                )
                                self.get_logger().error(f"Aborting turn (PX4) -> {reason}")
                                self.halt(yaw)
                                goal_handle.abort()
                                result_msg.result = "Goal aborted due to physical crash during turn."
                                return result_msg

                            elapsed = (self.get_clock().now() - turn_start).nanoseconds / 1e9
                            progress = min(1.0, elapsed / turn_duration)
                            step_yaw_ned = math.atan2(
                                math.sin(start_yaw_ned + delta_rad * progress),
                                math.cos(start_yaw_ned + delta_rad * progress),
                            )
                            self.set_command(
                                torch.zeros(3, dtype=torch.float32),
                                0.0,
                                yaw,
                                step_yaw_ned,
                                hold_xyz=(float(target_x), float(target_y), float(target_z)),
                            )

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

                    self.set_command(
                        torch.zeros(3, dtype=torch.float32),
                        0.0,
                        yaw,
                        hold_xyz=(float(target_x), float(target_y), float(target_z)),
                    )
                    goal_handle.succeed()
                    result_msg.result = "Goal reached successfully."
                    return result_msg

                elif blocked_handle > 60:
                    self.set_command(
                        torch.zeros(3, dtype=torch.float32),
                        0.0,
                        yaw,
                        hold_xyz=(float(u), float(v), float(max(0.85, g))),
                    )
                    goal_handle.abort()
                    result_msg.result = "Goal aborted due to being blocked."
                    return result_msg

                rate.sleep()
        finally:
            self.monitoring_collisions = False

        goal_handle.abort()
        result_msg.result = "Node shutting down."
        return result_msg


def run_drone_flight(drone_id: int, args=None):
    rclpy.init(args=args)
    cli_args = rclpy.utilities.remove_ros_args(sys.argv)[1:]
    parser = argparse.ArgumentParser(
        description=f"3D-VFH PX4 Offboard Flight Controller for drone{drone_id}."
    )
    parser.add_argument(
        'n_drones_pos',
        nargs='?',
        type=int,
        choices=range(1, 6),
        default=None,
        help='Total active drones in the fleet (1-5). Can also be set via --n-drones or -p n_drones:=N.',
    )
    parser.add_argument(
        '--n-drones',
        dest='n_drones_flag',
        type=int,
        choices=range(1, 6),
        default=None,
        help='Total active drones in the fleet (1-5).',
    )
    parsed = parser.parse_args(cli_args)
    n_drones = parsed.n_drones_flag if parsed.n_drones_flag is not None else parsed.n_drones_pos

    node = DroneFlight(drone_id=drone_id, n_drones=n_drones)
    executor = MultiThreadedExecutor()
    executor.add_node(node)

    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def main(args=None):
    run_drone_flight(drone_id=1, args=args)


if __name__ == '__main__':
    main()
