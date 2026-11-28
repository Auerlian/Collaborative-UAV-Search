import math
import sys
import threading
import torch

import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer, GoalResponse
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy, QoSDurabilityPolicy

from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener

from px4_msgs.msg import TrajectorySetpoint, VehicleStatus, OffboardControlMode, VehicleCommand
from visualization_msgs.msg import MarkerArray
from custom_action_interfaces.action import TargetSetpointCoordinates

DRONE_SCALE = 0.6  # Revertable: set to 1.0 when using full-size x500


class DroneFlight(Node):

    def __init__(self):
        super().__init__('drone_flight_1')
        self.set_parameters([Parameter('use_sim_time', Parameter.Type.BOOL, True)])

        self.octomap_node_points = None
        self._cached_octomap_msg = None
        self._cached_octomap_pts = None
        self._cached_octomap_hs = None
        self.mutex = threading.Lock()
        self.setpoint_lock = threading.Lock()
        self.cmd_v_best = torch.zeros(3, dtype=torch.float32)
        self.cmd_speed = 0.0
        self.cmd_yaw = 0.0
        self.nav_state = VehicleStatus.NAVIGATION_STATE_MAX
        self.arming_state = VehicleStatus.ARMING_STATE_DISARMED

        # Candidate radii (floored above rsn: ~0.43m at 0.6x scale, ~0.72m at 1.0x scale)
        r_floor = 0.55 if DRONE_SCALE <= 0.65 else 0.8
        self.radius = [5.0, 4.0, 3.0, 2.0, 1.5, 1.0, r_floor]

        # Separate callback groups so execute_callback does not block subscribers/TF/heartbeat
        self.sensor_cb_group = ReentrantCallbackGroup()
        self.action_cb_group = MutuallyExclusiveCallbackGroup()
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
            '/drone1/fmu/out/vehicle_status_v5',
            self.vehicle_status_callback,
            qos_profile,
            callback_group=self.sensor_cb_group
        )

        self.publisher_offboard_mode = self.create_publisher(
            OffboardControlMode,
            '/drone1/fmu/in/offboard_control_mode',
            qos_profile
        )

        self.publisher_trajectory = self.create_publisher(
            TrajectorySetpoint,
            '/drone1/fmu/in/trajectory_setpoint',
            qos_profile
        )

        self.publisher_vehicle_command = self.create_publisher(
            VehicleCommand,
            '/drone1/fmu/in/vehicle_command_v1',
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
            'drone1/target_setpoint_coordinates',
            execute_callback=self.execute_callback,
            goal_callback=self.goal_callback,
            callback_group=self.action_cb_group
        )

        # Dedicated 20 Hz timer to keep PX4 offboard heartbeat & setpoint alive
        self.heartbeat_timer = self.create_timer(
            0.05,
            self.offboard_heartbeat_timer_callback,
            callback_group=self.heartbeat_cb_group
        )

    def get_coords(self):
        try:
            t = self.tf_buffer.lookup_transform(
                'map',
                'drone1/base_link',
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
            self.get_logger().warn(f'Could not transform map to drone1/base_link: {ex}')
            return None

    def get_yaw(self, w, y, x, z):
        yaw = math.atan2((2.0 * ((w * z) + (x * y))), (1.0 - 2.0 * (pow(z, 2) + pow(y, 2))))
        return yaw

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

        drone_target_coords = torch.matmul(
            yaw_matrix,
            torch.add(target_matrix, drone_coords_matrix)
        )

        return drone_target_coords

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

        a = math.radians(4.0)
        theta_max = math.radians(45.0)
        num_yaw_bins = int(round((2.0 * math.pi) / a))           # 90
        num_pitch_bins = int(math.floor((2.0 * theta_max) / a))  # 22

        theta_y = torch.atan2(py, px)
        theta_p = torch.atan2(pz, torch.sqrt(px * px + py * py))

        octomap_node_radius = (0.2 * math.sqrt(3.0)) / 2.0
        # Actual x500_06 tip-to-tip radius is 0.231m; 0.26m keeps rsn (0.433m) below 1.0m doorway half-width (0.50m)
        drone_radius = 0.26 if DRONE_SCALE <= 0.65 else (0.63 * math.sqrt(3.0)) / 2.0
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
        bins = torch.zeros((90, 22), dtype=torch.float32)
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

            i_grid = ((i_sub[:, None] + offsets[None, :]) % 90).unsqueeze(2).expand(-1, span, span)
            j_grid = (j_sub[:, None] + offsets[None, :]).unsqueeze(1).expand(-1, span, span)
            w_grid = w_sub[:, None, None].expand(-1, span, span)

            j_valid = (j_grid >= 0) & (j_grid < 22)
            bins.index_put_((i_grid[j_valid], j_grid[j_valid]), w_grid[j_valid], accumulate=True)

        return bins

    # def create_histogram(self, msg, u, v, g, yaw, radius):
    #     a = math.radians(4.0)
    #     theta_max = math.radians(45.0)
    #     r_max = radius

    #     num_yaw_bins = int(round((2.0 * math.pi) / a))           # 90
    #     num_pitch_bins = int(math.floor((2.0 * theta_max) / a))  # 22
    #     bins = torch.zeros((num_yaw_bins, num_pitch_bins), dtype=torch.float32)

    #     if msg is None:
    #         return bins

    #     pts_list = [
    #         (p.x, p.y, p.z)
    #         for m in msg.markers
    #         if m.ns == 'map'
    #         for p in m.points
    #     ]
    #     if not pts_list:
    #         return bins

    #     pts = torch.tensor(pts_list, dtype=torch.float32)
    #     dx = pts[:, 0] - u
    #     dy = pts[:, 1] - v
    #     dz = pts[:, 2] - g

    #     d_N = torch.sqrt(dx * dx + dy * dy + dz * dz)
    #     valid = (d_N > 0.0) & (d_N <= r_max)
    #     if not torch.any(valid):
    #         return bins

    #     dx = dx[valid]
    #     dy = dy[valid]
    #     dz = dz[valid]
    #     d_N = d_N[valid]

    #     cos_y = math.cos(yaw)
    #     sin_y = math.sin(yaw)

    #     px = cos_y * dx + sin_y * dy
    #     py = -sin_y * dx + cos_y * dy
    #     pz = dz

    #     theta_y = torch.atan2(py, px)
    #     theta_p = torch.atan2(pz, torch.sqrt(px * px + py * py))

    #     in_pitch = (theta_p >= -theta_max) & (theta_p <= theta_max)
    #     if not torch.any(in_pitch):
    #         return bins

    #     theta_y = theta_y[in_pitch]
    #     theta_p = theta_p[in_pitch]
    #     d_N = d_N[in_pitch]

    #     octomap_node_size = 0.2
    #     octomap_node_radius = (octomap_node_size * math.sqrt(3.0)) / 2.0
    #     drone_size = 0.63
    #     drone_radius = (drone_size * math.sqrt(3.0)) / 2.0
    #     rsn = octomap_node_radius + drone_radius

    #     b_param = 1.0
    #     a_param = 1.0 + b_param * (((2.0 * r_max - 1.0) / 2.0) ** 2)
    #     o_N = 1.0

    #     theta_y_pos = torch.where(theta_y >= 0.0, theta_y, 2.0 * math.pi + theta_y)
    #     iN = torch.floor(theta_y_pos / a).to(torch.long) % num_yaw_bins
    #     jN = torch.clamp(torch.floor((theta_max - theta_p) / a).to(torch.long), 0, num_pitch_bins - 1)

    #     phi = torch.atan2(torch.tensor(rsn, dtype=torch.float32), d_N)
    #     n_rad = torch.clamp(torch.floor(phi / a).to(torch.long), 0, num_yaw_bins // 2)

    #     l_N = torch.clamp(d_N - rsn, min=0.0)
    #     weights = (o_N ** 2) * (a_param - b_param * (l_N ** 2))

    #     for n_val in torch.unique(n_rad).tolist():
    #         mask = n_rad == n_val
    #         i_sub = iN[mask]
    #         j_sub = jN[mask]
    #         w_sub = weights[mask]

    #         offsets = torch.arange(-n_val, n_val + 1, dtype=torch.long)
    #         span = offsets.numel()

    #         i_grid = ((i_sub[:, None] + offsets[None, :]) % num_yaw_bins).unsqueeze(2).expand(-1, span, span)
    #         j_grid = (j_sub[:, None] + offsets[None, :]).unsqueeze(1).expand(-1, span, span)
    #         w_grid = w_sub[:, None, None].expand(-1, span, span)

    #         j_valid = (j_grid >= 0) & (j_grid < num_pitch_bins)
    #         bins.index_put_((i_grid[j_valid], j_grid[j_valid]), w_grid[j_valid], accumulate=True)

    #     return bins

    def select_best_direction(self, bins, drone_target_coords, v_pre, radius):
        a = math.radians(4.0)
        theta_max = math.radians(45.0)
        num_yaw_bins, _ = bins.shape
        window_size = 2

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
        v_max = 2.1419
        r_min = self.radius[-1]
        kr = 0.5207
        kd = 0.8647
        kdelta = 1.6591

        alpha_r = 1.0 - math.exp(-kr * max(0.0, radius - r_min))
        alpha_d = 1.0 - math.exp(-kd * max(0.0, d_goal.item()))
        alpha_delta = math.cos(min(abs(best_delta_goal), math.pi / 2.0)) ** kdelta

        adaptive_speed = v_min + (v_max - v_min) * alpha_r * alpha_d * alpha_delta

        return v_best, adaptive_speed, best_delta_goal

    def publish_trajectory_setpoint(self, v_best: torch.Tensor, speed: float, yaw: float):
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

        msg.yaw = float('nan')
        msg.yawspeed = 0.0

        self.publisher_trajectory.publish(msg)

    def set_command(self, v_best: torch.Tensor, speed: float, yaw: float):
        with self.setpoint_lock:
            self.cmd_v_best = v_best.detach().clone()
            self.cmd_speed = float(speed)
            self.cmd_yaw = float(yaw)

    def offboard_heartbeat_timer_callback(self):
        with self.setpoint_lock:
            v_best = self.cmd_v_best
            speed = self.cmd_speed
            yaw = self.cmd_yaw

        self.publish_offboard_heartbeat()
        self.publish_trajectory_setpoint(v_best, speed, yaw)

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
        msg.target_system = 1
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = True
        self.publisher_vehicle_command.publish(msg)

    def vehicle_status_callback(self, msg):
        self.nav_state = msg.nav_state
        self.arming_state = msg.arming_state

    def execute_callback(self, goal_handle):
        blocked_handle = 0
        offboard_lost_ticks = 0
        setpoint_counter = 0
        takeoff_climb = 1.5
        initial_z = None
        v_pre = torch.tensor([1.0, 0.0, 0.0], dtype=torch.float32)

        target_x = goal_handle.request.x
        target_y = goal_handle.request.y
        target_z = goal_handle.request.z

        rate = self.create_rate(30.0)
        result_msg = TargetSetpointCoordinates.Result()

        # --- Phase 1: Arm, Enter Offboard Mode, and Climb to Safe Altitude ---
        while rclpy.ok():
            coords = self.get_coords()
            if coords is None:
                rate.sleep()
                continue

            w, y, x, z, u, v, g = coords
            yaw = self.get_yaw(w, y, x, z)

            if initial_z is None:
                initial_z = g

            # Skip climb on subsequent waypoints if already airborne and in OFFBOARD mode
            if g >= takeoff_climb - 0.15 and self.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD:
                self.set_command(torch.zeros(3, dtype=torch.float32), 0.0, yaw)
                self.get_logger().info(f"Already airborne at z={g:.2f}m. Starting 3D-VFH navigation...")
                break

            # Climb straight up at 1.0 m/s in body/ENU Z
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

            if g >= initial_z + (takeoff_climb - 0.15) and self.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD:
                self.set_command(torch.zeros(3, dtype=torch.float32), 0.0, yaw)
                self.get_logger().info(f"Takeoff complete at z={g:.2f}m. Starting 3D-VFH navigation...")
                break

            rate.sleep()

        # --- Phase 2: 3D-VFH Obstacle-Avoiding Navigation to Goal ---
        while rclpy.ok():
            coords = self.get_coords()
            if coords is None:
                rate.sleep()
                continue

            w, y, x, z, u, v, g = coords
            roll, pitch, yaw = self.get_rpy(w, y, x, z)
            drone_target_coords = self.get_target_pos(yaw, target_x, target_y, target_z, u, v, g)
            with self.mutex:
                points = self.octomap_node_points

            d_goal = torch.norm(drone_target_coords).item()
            valid_radii = [r for r in self.radius if r <= d_goal + 0.3] or [self.radius[-1]]

            obs, d_min = self.extract_local_obstacles(points, u, v, g, yaw, valid_radii[0])

            if self.nav_state != VehicleStatus.NAVIGATION_STATE_OFFBOARD:
                offboard_lost_ticks += 1
            else:
                offboard_lost_ticks = 0

            flipped = abs(roll) > math.radians(60.0) or abs(pitch) > math.radians(60.0)
            ground_hit = g < 0.35

            if flipped or ground_hit or offboard_lost_ticks > 10:
                self.get_logger().error(
                    f"Aborting leg -> roll={math.degrees(roll):.1f}°, pitch={math.degrees(pitch):.1f}°, "
                    f"z={g:.2f}m, nav_state={self.nav_state}, offboard_lost_ticks={offboard_lost_ticks}"
                )
                self.set_command(torch.zeros(3, dtype=torch.float32), 0.0, yaw)
                goal_handle.abort()
                result_msg.result = "Goal aborted due to physical crash or loss of OFFBOARD mode."
                return result_msg

            vbest = torch.zeros(3, dtype=torch.float32)
            speed = 0.0
            fallback_vbest = None
            fallback_speed = 0.0

            for radius in valid_radii:
                histogram_bins = self.build_histogram_for_radius(obs, radius)
                cand_v, cand_speed, delta = self.select_best_direction(
                    histogram_bins, drone_target_coords, v_pre, radius
                )
                if cand_speed > 0.0:
                    fallback_vbest, fallback_speed = cand_v, cand_speed
                    if delta < math.radians(85.0):
                        vbest, speed = cand_v, cand_speed
                        break

            # If all forward paths are blocked, use smallest-radius escape direction to turn around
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

                # Command zero velocity hover upon arrival
                self.set_command(torch.zeros(3, dtype=torch.float32), 0.0, yaw)

                goal_handle.succeed()
                result_msg.result = "Goal reached successfully."
                return result_msg

            elif blocked_handle > 60:
                self.set_command(torch.zeros(3, dtype=torch.float32), 0.0, yaw)

                goal_handle.abort()
                result_msg.result = "Goal aborted due to being blocked."
                blocked_handle = 0
                return result_msg

            rate.sleep()

        goal_handle.abort()
        result_msg.result = "Node shutting down."
        return result_msg

    def goal_callback(self, goal_request):
        self.get_logger().info(
            f"Received target destination request: x={goal_request.x}, y={goal_request.y}, z={goal_request.z}"
        )
        # self.r_max = 2.0  
        return GoalResponse.ACCEPT


def main(args=None):
    rclpy.init(args=args)
    node = DroneFlight()

    executor = MultiThreadedExecutor()
    executor.add_node(node)

    try:
        executor.spin()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()