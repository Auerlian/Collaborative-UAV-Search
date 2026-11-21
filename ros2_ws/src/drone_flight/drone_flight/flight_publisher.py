import math
import threading
import time
import numpy as np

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


class DroneFlight(Node):

    def __init__(self):
        super().__init__('drone_flight')
        self.set_parameters([Parameter('use_sim_time', Parameter.Type.BOOL, True)])

        self.octomap_node_points = None
        self.mutex = threading.Lock()
        self.setpoint_lock = threading.Lock()
        self.cmd_v_best = np.zeros(3, dtype=np.float32)
        self.cmd_speed = 0.0
        self.cmd_yaw = 0.0
        self.nav_state = VehicleStatus.NAVIGATION_STATE_MAX

        self.r_max = 2.0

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
            '/fmu/out/vehicle_status_v5',
            self.vehicle_status_callback,
            qos_profile,
            callback_group=self.sensor_cb_group
        )

        self.publisher_offboard_mode = self.create_publisher(
            OffboardControlMode,
            '/fmu/in/offboard_control_mode',
            qos_profile
        )

        self.publisher_trajectory = self.create_publisher(
            TrajectorySetpoint,
            '/fmu/in/trajectory_setpoint',
            qos_profile
        )

        self.publisher_vehicle_command = self.create_publisher(
            VehicleCommand,
            '/fmu/in/vehicle_command_v1',
            qos_profile
        )

        self.subscription = self.create_subscription(
            MarkerArray,
            'occupied_cells_vis_array',
            self.listener_callback,
            10,
            callback_group=self.sensor_cb_group
        )

        self._action_server = ActionServer(
            self,
            TargetSetpointCoordinates,
            'target_setpoint_coordinates',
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

    def get_target_pos(self, yaw, target_x, target_y, target_z, u, v, g):
        yaw_matrix = np.array([
            [math.cos(yaw),  math.sin(yaw), 0.0],
            [-math.sin(yaw), math.cos(yaw), 0.0],
            [0.0,            0.0,           1.0]
        ], dtype=np.float32)
        target_delta = np.array([target_x - u, target_y - v, target_z - g], dtype=np.float32)
        return yaw_matrix @ target_delta

    def listener_callback(self, msg):
        with self.mutex:
            self.octomap_node_points = msg

    def create_histogram(self, msg, u, v, g, yaw):
        a = math.radians(4.0)
        theta_max = math.radians(45.0)
        r_max = self.r_max

        num_yaw_bins = int(round((2.0 * math.pi) / a))           # 90
        num_pitch_bins = int(math.floor((2.0 * theta_max) / a))  # 22
        bins = np.zeros((num_yaw_bins, num_pitch_bins), dtype=np.float32)

        if msg is None:
            return bins

        pts_list = [
            (p.x, p.y, p.z)
            for m in msg.markers
            if m.ns == 'map'
            for p in m.points
        ]
        if not pts_list:
            return bins

        pts = np.asarray(pts_list, dtype=np.float32)
        dx = pts[:, 0] - u
        dy = pts[:, 1] - v
        dz = pts[:, 2] - g

        d_N = np.sqrt(dx * dx + dy * dy + dz * dz)
        valid = (d_N > 0.0) & (d_N <= r_max)
        if not np.any(valid):
            return bins

        dx = dx[valid]
        dy = dy[valid]
        dz = dz[valid]
        d_N = d_N[valid]

        cos_y = math.cos(yaw)
        sin_y = math.sin(yaw)

        px = cos_y * dx + sin_y * dy
        py = -sin_y * dx + cos_y * dy
        pz = dz

        theta_y = np.arctan2(py, px)
        theta_p = np.arctan2(pz, np.sqrt(px * px + py * py))

        in_pitch = (theta_p >= -theta_max) & (theta_p <= theta_max)
        if not np.any(in_pitch):
            return bins

        theta_y = theta_y[in_pitch]
        theta_p = theta_p[in_pitch]
        d_N = d_N[in_pitch]

        octomap_node_size = 0.2
        octomap_node_radius = (octomap_node_size * math.sqrt(3.0)) / 2.0
        drone_size = 0.63
        drone_radius = (drone_size * math.sqrt(3.0)) / 2.0
        rsn = octomap_node_radius + drone_radius

        b_param = 1.0
        a_param = 1.0 + b_param * (((2.0 * r_max - 1.0) / 2.0) ** 2)
        o_N = 1.0

        theta_y_pos = np.where(theta_y >= 0.0, theta_y, 2.0 * math.pi + theta_y)
        iN = np.floor(theta_y_pos / a).astype(np.int64) % num_yaw_bins
        jN = np.clip(np.floor((theta_max - theta_p) / a).astype(np.int64), 0, num_pitch_bins - 1)

        phi = np.arctan2(rsn, d_N)
        n_rad = np.clip(np.floor(phi / a).astype(np.int64), 0, num_yaw_bins // 2)

        l_N = np.maximum(d_N - rsn, 0.0)
        weights = (o_N ** 2) * (a_param - b_param * (l_N ** 2))

        for n_val in np.unique(n_rad).tolist():
            mask = n_rad == n_val
            i_sub = iN[mask]
            j_sub = jN[mask]
            w_sub = weights[mask]

            offsets = np.arange(-n_val, n_val + 1, dtype=np.int64)
            span = offsets.size
            i_grid = np.broadcast_to(
                ((i_sub[:, None] + offsets[None, :]) % num_yaw_bins)[:, :, None],
                (len(i_sub), span, span),
            )
            j_grid = np.broadcast_to(
                (j_sub[:, None] + offsets[None, :])[:, None, :],
                (len(j_sub), span, span),
            )
            w_grid = np.broadcast_to(w_sub[:, None, None], (len(w_sub), span, span))

            valid_pitch = (j_grid >= 0) & (j_grid < num_pitch_bins)
            np.add.at(bins, (i_grid[valid_pitch], j_grid[valid_pitch]), w_grid[valid_pitch])

        return bins

    def select_best_direction(self, bins, drone_target_coords, v_pre):
        a = math.radians(4.0)
        theta_max = math.radians(45.0)
        num_yaw_bins, num_pitch_bins = bins.shape
        window_size = 4

        v_goal_raw = np.asarray(drone_target_coords, dtype=np.float32).reshape(-1)
        d_goal = float(np.linalg.norm(v_goal_raw))
        if d_goal == 0.0:
            return np.zeros(3, dtype=np.float32), 0.0
        v_goal = v_goal_raw / d_goal

        v_pre = np.asarray(v_pre, dtype=np.float32).reshape(-1)
        pre_norm = float(np.linalg.norm(v_pre))
        if pre_norm <= 1e-12:
            v_pre = v_goal
        else:
            v_pre = v_pre / pre_norm

        bins_wrapped = np.concatenate([bins, bins[: window_size - 1, :]], axis=0)
        windows = np.lib.stride_tricks.sliding_window_view(bins_wrapped, (window_size, window_size))
        safe_mask = np.all(windows == 0.0, axis=(-2, -1))

        safe_indices = np.argwhere(safe_mask)
        if safe_indices.size == 0:
            return np.zeros(3, dtype=np.float32), 0.0

        center_i = (safe_indices[:, 0].astype(np.float32) + window_size / 2.0) % num_yaw_bins
        center_j = safe_indices[:, 1].astype(np.float32) + window_size / 2.0

        theta_y = center_i * a
        theta_y = np.where(theta_y > math.pi, theta_y - 2.0 * math.pi, theta_y)
        theta_p = theta_max - (center_j * a)

        cos_p = np.cos(theta_p)
        V_safe = np.stack([
            cos_p * np.cos(theta_y),
            cos_p * np.sin(theta_y),
            np.sin(theta_p),
        ], axis=1)

        dot_goal = np.clip(V_safe @ v_goal, -1.0, 1.0)
        dot_pre = np.clip(V_safe @ v_pre, -1.0, 1.0)

        delta_goal = np.arccos(dot_goal)
        delta_pre = np.arccos(dot_pre)

        w1 = 5.0
        w2 = 3.0
        scores = (w1 * delta_goal) + (w2 * delta_pre)

        best_idx = int(np.argmin(scores))
        v_best = V_safe[best_idx]
        best_delta_goal = float(delta_goal[best_idx])

        if d_goal < 0.5:
            self.r_max = 0.5
            print(f"Distance to goal: {d_goal:.2f}m, setting r_max to 0.5m")
        elif d_goal < 1.0:
            self.r_max = 1.0
            print(f"Distance to goal: {d_goal:.2f}m, setting r_max to 1.0m")
        elif d_goal < 2.5:
            self.r_max = 1.5
            print(f"Distance to goal: {d_goal:.2f}m, setting r_max to 1.5m")
        else:
            self.r_max = 2.0


        if best_delta_goal > a:
            speed = 0.5
        else:
            speed = min(1.0, max(0.3, 0.5 * d_goal))

        return v_best, speed

    def publish_trajectory_setpoint(self, v_best: np.ndarray, speed: float, yaw: float):
        v_body = np.asarray(v_best, dtype=np.float32).reshape(-1) * speed
        vx_body, vy_body, vz_body = map(float, v_body)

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

    def set_command(self, v_best: np.ndarray, speed: float, yaw: float):
        with self.setpoint_lock:
            self.cmd_v_best = np.asarray(v_best, dtype=np.float32).copy()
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

    def execute_callback(self, goal_handle):
        blocked_handle = 0
        setpoint_counter = 0
        takeoff_altitude = 1.5
        v_pre = np.array([1.0, 0.0, 0.0], dtype=np.float32)

        target_x = goal_handle.request.x
        target_y = goal_handle.request.y
        target_z = goal_handle.request.z

        rate = self.create_rate(10.0)  # 10 Hz synchronized with simulation clock
        result_msg = TargetSetpointCoordinates.Result()

        # --- Phase 1: Arm, Enter Offboard Mode, and Climb to Safe Altitude ---
        while rclpy.ok():
            coords = self.get_coords()
            if coords is None:
                rate.sleep()
                continue

            w, y, x, z, u, v, g = coords
            yaw = self.get_yaw(w, y, x, z)

            # Climb straight up at 1.0 m/s in body/ENU Z
            self.set_command(np.array([0.0, 0.0, 1.0], dtype=np.float32), 1.0, yaw)

            if setpoint_counter == 10:
                self.publish_vehicle_command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0)
                self.publish_vehicle_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0)
            setpoint_counter += 1

            feedback_msg = TargetSetpointCoordinates.Feedback()
            feedback_msg.current_x = float(u)
            feedback_msg.current_y = float(v)
            feedback_msg.current_z = float(g)
            goal_handle.publish_feedback(feedback_msg)

            if g >= takeoff_altitude - 0.15:
                self.set_command(np.zeros(3, dtype=np.float32), 0.0, yaw)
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
            yaw = self.get_yaw(w, y, x, z)
            drone_target_coords = self.get_target_pos(yaw, target_x, target_y, target_z, u, v, g)

            with self.mutex:
                points = self.octomap_node_points
            histogram_bins = self.create_histogram(points, u, v, g, yaw)

            vbest, speed = self.select_best_direction(histogram_bins, drone_target_coords, v_pre)

            if speed == 0.0:
                blocked_handle += 1
            elif speed > 0.0:
                blocked_handle = 0

            self.set_command(vbest, speed, yaw)

            if speed > 0.0:
                v_pre = vbest

            feedback_msg = TargetSetpointCoordinates.Feedback()
            feedback_msg.current_x = float(u)
            feedback_msg.current_y = float(v)
            feedback_msg.current_z = float(g)
            goal_handle.publish_feedback(feedback_msg)

            if (abs(float(drone_target_coords[0])) < 0.1 and
                abs(float(drone_target_coords[1])) < 0.1 and
                abs(float(drone_target_coords[2])) < 0.1):

                # Command zero velocity hover upon arrival
                self.set_command(np.zeros(3, dtype=np.float32), 0.0, yaw)

                goal_handle.succeed()
                result_msg.result = "Goal reached successfully."
                return result_msg

            elif blocked_handle > 30:
                self.set_command(np.zeros(3, dtype=np.float32), 0.0, yaw)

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
        self.r_max = 2.0  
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
