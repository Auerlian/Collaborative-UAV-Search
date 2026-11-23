import rclpy
from rclpy.node import Node
from dataclasses import dataclass
import time
from collections import deque
import numpy as np
import gtsam
from drone_measurements.msg import Keyframe as KeyframeMsg
from sensor_msgs_py import point_cloud2
from sensor_msgs.msg import PointCloud2
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import Path
from std_msgs.msg import Header
from scipy.spatial.transform import Rotation as R
from tf2_ros import TransformBroadcaster
import open3d as o3d
from scipy.spatial import KDTree
from std_srvs.srv import Empty

@dataclass(slots=True)
class Keyframe:
    kf_id: int
    gtsam_key: int                     # gtsam.symbol('a', kf_id) produces an int key
    T_odom: np.ndarray                 # 4x4 float64 transformation matrix
    points: np.ndarray                 # (N, 3) downsampled point cloud
    ring_key: np.ndarray               # 1D Ring Key vector for fast KD-Tree lookup
    scan_context: np.ndarray           # 2D Scan Context matrix for yaw alignment/verification
    stamp: float
    last_T_map: np.ndarray | None = None
    cached_points_map: np.ndarray | None = None

def ros_pose_to_matrix(pose_msg) -> np.ndarray:
    T = np.eye(4, dtype=np.float64)
    q = pose_msg.orientation
    T[:3, :3] = R.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
    T[:3, 3] = [pose_msg.position.x, pose_msg.position.y, pose_msg.position.z]
    return T

def matrix_to_gtsam(T: np.ndarray) -> gtsam.Pose3:
    return gtsam.Pose3(T)


def odometry_parent(keyframe_ids, keyframe_id, in_graph):
    """
    Return the newest earlier keyframe id already in the graph, or None for a robot's first.

    The odometry factor normally links keyframe N to N - 1. After a tumble the processors flood
    keyframes and one can be lost (2026-11-23 tb_mission_5: keyframe 65 arrived without 64 and
    the backend died with KeyError: 64, taking every drone's map correction with it). T_odom is
    the robot's odometry pose, so the factor to any earlier keyframe is still a valid constraint.
    """
    earlier = [k for k in keyframe_ids if k < keyframe_id and in_graph(k)]
    return max(earlier) if earlier else None


def map_scan_pose(map_to_odom, odom_pose):
    """
    Return the map pose of a scan taken between keyframes, or None before the robot's first keyframe.

    Keyframes alone gave OctoMap one scan per metre flown, so a short PX4 flight left a map of
    fragments (tb_px4_1: 3 scans). Scans in between are placed with the robot's latest
    map -> odom correction; they are not re-placed after a loop closure (keyframes are).
    """
    if map_to_odom is None:
        return None
    return map_to_odom @ odom_pose


def np_unflatten_array(array, shape):
    """Reshape a 1D numpy array into the specified shape."""
    return array.reshape(shape)

class SlamBackendNode(Node):
    """Example node that publishes messages and listens for incoming messages."""

    def __init__(self):
        super().__init__('slam_backend')
        
        self.keyframes: dict[str, dict[int, Keyframe]] = {
            'drone1':{},
            'drone2':{},
            'drone3':{}}
        self.robot_ids = {'drone1': 'a', 'drone2': 'b', 'drone3': 'c'}  # Add more robot IDs as needed
        self.count_since_last_loop_closure = 0
        self.octomap_cloud_pub = self.create_publisher(PointCloud2, '/octomap_cloud_in', 50)
        self.octomap_reset_client = self.create_client(Empty, '/octomap_server/reset')
        self._octomap_replay_keyframes = []
        self._octomap_replay_index = 0
        self._octomap_replay_timer = None
        self._last_octomap_stamp_ns = 0
        self._last_octomap_reset_time = float('-inf')
        self._octomap_reset_pending = False
        # Keyframes produced before octomap_server subscribes (see send_or_hold_keyframe).
        self._octomap_waiting = []
        self.create_timer(1.0, self._flush_waiting_octomap)
        default_spawns = {
            'drone1': [0.0, 0.0, 0.0, 0.0],
            'drone2': [20.0, 0.0, 0.0, 0.0],
            'drone3': [10.0, float(10.0 * np.sqrt(3.0)), 0.0, 0.0],
        }
        self.spawn_transforms: dict[str, np.ndarray] = {}
        for robot_id, default_xyzyaw in default_spawns.items():
            xyzyaw = np.asarray(
                self.declare_parameter(f'{robot_id}_spawn', default_xyzyaw).value,
                dtype=np.float64,
            )
            if xyzyaw.shape != (4,) or not np.all(np.isfinite(xyzyaw)):
                raise ValueError(
                    f'{robot_id}_spawn must contain four finite values: [x, y, z, yaw]'
                )
            transform = np.eye(4, dtype=np.float64)
            transform[:3, :3] = R.from_euler('z', xyzyaw[3]).as_matrix()
            transform[:3, 3] = xyzyaw[:3]
            self.spawn_transforms[robot_id] = transform

        prior_sigmas = np.array([1e-4, 1e-4, 1e-4, 1e-4, 1e-4, 1e-4], dtype=float)
        self.prior_noise = gtsam.noiseModel.Diagonal.Sigmas(prior_sigmas)

        odom_sigmas = np.array([0.02, 0.02, 0.05, 0.05, 0.05, 0.05], dtype=float)
        self.odom_noise = gtsam.noiseModel.Diagonal.Sigmas(odom_sigmas)

        loop_sigmas = np.array([0.05, 0.05, 0.1, 0.1, 0.1, 0.1], dtype=float)
        base_loop_noise = gtsam.noiseModel.Diagonal.Sigmas(loop_sigmas)
        self.loop_noise = gtsam.noiseModel.Robust.Create(
            gtsam.noiseModel.mEstimator.Huber.Create(1.345),
            base_loop_noise,
        )

        # self.graph = gtsam.NonlinearFactorGraph()

        self.isam = gtsam.ISAM2()
        self.current_estimate = gtsam.Values()
        self.tf_broadcast = TransformBroadcaster(self)
        self.latest_map_to_odom: dict[str, np.ndarray] = {}
        self.tf_broadcast_timer = self.create_timer(0.1, self.broadcast_latest_corrections)

        # self.path_publisher = self.create_publisher(Path, '/map/drone1/path', 10)
        self.cloud_publisher = self.create_publisher(PointCloud2, '/map/cloud', 10)
        self.global_map_points = np.empty((0, 3), dtype=np.float64)
        self.map_dirty = False
        self.map_publish_timer = self.create_timer(2.0, self.publish_global_map)
        self.subscription = self.create_subscription(
            KeyframeMsg,
            "keyframe_result",
            self.keyframe_callback,
            KEYFRAME_QUEUE_DEPTH,
        )
        self.map_scan_subscription = self.create_subscription(
            KeyframeMsg, '/map_scan', self.map_scan_callback, 10)
        self.path_publishers = {
            'drone1': self.create_publisher(Path, '/map/drone1/path', 10),
            'drone2': self.create_publisher(Path, '/map/drone2/path', 10),
            'drone3': self.create_publisher(Path, '/map/drone3/path', 10),
        }
        self.paths: dict[str, Path] = {robot_id: Path() for robot_id in self.keyframes}
      
    def keyframe_callback(self, message):
        """Add one keyframe; a bad or out-of-order keyframe is dropped instead of killing SLAM."""
        robot_id, keyframe_id = message.robot_id, message.keyframe_id
        self.get_logger().debug(f'Received keyframe {keyframe_id} from {robot_id}')
        if robot_id not in self.keyframes:
            self.get_logger().warn(f'Ignoring keyframe from unknown robot {robot_id!r}.')
            return
        if keyframe_id in self.keyframes[robot_id]:
            self.get_logger().warn(f'Ignoring duplicate keyframe {keyframe_id} from {robot_id}.')
            return
        stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
        if self.diverged(robot_id, ros_pose_to_matrix(message.pose), stamp):
            return
        try:
            self._add_keyframe(message)
        except Exception as exc:  # noqa: BLE001 - one keyframe must never stop the backend
            key = gtsam.symbol(self.robot_ids[robot_id], keyframe_id)
            if not self.current_estimate.exists(key):
                self.keyframes[robot_id].pop(keyframe_id, None)
            self.get_logger().error(
                f'Dropped keyframe {keyframe_id} from {robot_id}: {type(exc).__name__}: {exc}')

    def map_scan_callback(self, message):
        """Send a scan taken between keyframes to OctoMap, placed with the latest correction."""
        stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
        robot = message.robot_id
        self._publish_floor_height(message)
        if robot in self.keyframes and self.diverged(robot, ros_pose_to_matrix(message.pose), stamp):
            # Its SLAM has diverged, but the drone flies on PX4 (Gazebo deploys 2026-11-24: within 0.05 m of
            # the truth). Without its scans the map froze once all three had diverged, and 3D-VFH flew the
            # drones into a kitchen it had never mapped. Place them with PX4's pose instead.
            self._map_scan_from_px4(message, stamp)
            return
        pose = map_scan_pose(self.latest_map_to_odom.get(message.robot_id), ros_pose_to_matrix(message.pose))
        if (pose is None or self._octomap_replay_timer is not None or self._octomap_reset_pending
                or self.octomap_cloud_pub.get_subscription_count() == 0):
            return
        points = point_cloud2.read_points_numpy(
            message.downsampled_cloud, field_names=('x', 'y', 'z'), skip_nans=True)
        pose = level_pose(pose, self.roll_pitch(message.robot_id))
        # PX4's pose nearest the scan (position and heading), else its latest position.
        px4 = nearest_pose(getattr(self, 'px4_poses', {}).get(message.robot_id), stamp)
        pose = self.place_scan(message.robot_id, pose, points,
                               px4 if px4 is not None else self.px4_xyz(message.robot_id), stamp)
        if pose is None:
            return
        self.gate.hold(message.robot_id, stamp, ('scan', pose, points))

    def _add_keyframe(self, message):
        kf_message = Keyframe(
            kf_id=message.keyframe_id,
            gtsam_key= gtsam.symbol(self.robot_ids[message.robot_id], message.keyframe_id),
            T_odom=ros_pose_to_matrix(message.pose),
            points=point_cloud2.read_points_numpy(message.downsampled_cloud, field_names=("x", "y", "z"), skip_nans=True),
            ring_key=np.asarray(message.scan_key, dtype=np.float32),
            scan_context=np.asarray(message.scan_context, dtype=np.float32).reshape(
                (message.scan_context_rows, message.scan_context_cols)),
            stamp=message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
        )
        self.keyframes[message.robot_id][message.keyframe_id] = kf_message
        self.graph_update(message.robot_id, message.keyframe_id)
        
    def graph_update(self, robot_id: str, keyframe_id: int):
        """Process a specific keyframe for a given robot."""
        new_factor = gtsam.NonlinearFactorGraph()
        new_values = gtsam.Values()
        parent_id = odometry_parent(
            self.keyframes[robot_id], keyframe_id,
            lambda k: self.current_estimate.exists(self.keyframes[robot_id][k].gtsam_key))
        if parent_id is not None and parent_id != keyframe_id - 1:
            self.get_logger().warn(
                f'{robot_id}: keyframe {keyframe_id} linked to {parent_id} '
                f'({keyframe_id - parent_id - 1} missing)')
        if parent_id is None:
            # Add prior factor for the robot's first keyframe (normally 0)
            kf = self.keyframes[robot_id][keyframe_id]
            T_map_0 = self.spawn_transforms[robot_id] @ kf.T_odom
            pose_map_0 = matrix_to_gtsam(T_map_0)
            new_factor.add(gtsam.PriorFactorPose3(kf.gtsam_key, pose_map_0, self.prior_noise))
            new_values.insert(kf.gtsam_key, pose_map_0)
        else:
            # Add odometry factor from the newest earlier keyframe in the graph
            kf_prev = self.keyframes[robot_id][parent_id]
            kf_curr = self.keyframes[robot_id][keyframe_id]
            T_prev = matrix_to_gtsam(kf_prev.T_odom)
            T_curr = matrix_to_gtsam(kf_curr.T_odom)
            T_relative = T_prev.between(T_curr)
            new_factor.add(gtsam.BetweenFactorPose3(kf_prev.gtsam_key, kf_curr.gtsam_key, T_relative, self.odom_noise))
            # new_values.insert(kf_curr.gtsam_key, T_curr)
            T_map_prev = self.current_estimate.atPose3(kf_prev.gtsam_key)
            T_map_curr_guess = T_map_prev.compose(T_relative)
            new_values.insert(kf_curr.gtsam_key, T_map_curr_guess)
        kf = self.keyframes[robot_id][keyframe_id]
        position_before_update = np.asarray(
            new_values.atPose3(kf.gtsam_key).translation()
        )
        loop_detected = self.loop_closure(robot_id, keyframe_id, new_factor, new_values)
        self.isam.update(new_factor, new_values)
        self.current_estimate = self.isam.calculateEstimate()
        position_after_update = np.asarray(
            self.current_estimate.atPose3(kf.gtsam_key).translation()
        )
        loop_jump = np.linalg.norm(position_after_update - position_before_update)
        reset_octomap = (
            loop_detected
            and loop_jump >= 0.25
            and not self._octomap_reset_pending
            and time.monotonic() - self._last_octomap_reset_time >= 30.0
        )
        for active_robot, keyframes in self.keyframes.items():
            if keyframes:
                self.publish_correction(active_robot, max(keyframes))
        self.update_global_map(robot_id, keyframe_id, loop_detected)
        self.map_dirty = True
        if parent_id is None or loop_detected:
            self.publish_global_map()
        self.publish_optimized_map(robot_id, keyframe_id, loop_detected)
        if reset_octomap:
            self.reset_octomap_and_replay()
        else:
            self.send_keyframe_to_octomap(
                kf,
                self.next_octomap_stamp(),
            )

    @staticmethod
    def scan_context_distance(
        scan_context_a: np.ndarray,
        scan_context_b: np.ndarray,
    ) -> tuple[float, int]:
        """Return the minimum cosine distance and its circular column shift."""
        best_distance = float('inf')
        best_shift = 0
        for shift in range(scan_context_a.shape[1]):
            shifted = np.roll(scan_context_a, shift, axis=1)
            norm_a = np.linalg.norm(shifted, axis=0)
            norm_b = np.linalg.norm(scan_context_b, axis=0)
            valid = (norm_a > 0) & (norm_b > 0)
            if not np.any(valid):
                distance = 1.0
            else:
                dot = np.sum(shifted[:, valid] * scan_context_b[:, valid], axis=0)
                similarities = dot / (norm_a[valid] * norm_b[valid])
                distance = 1.0 - np.mean(np.clip(similarities, 0.0, 1.0))
            if distance < best_distance:
                best_distance = float(distance)
                best_shift = shift
        return best_distance, best_shift

    def loop_closure(self, robot_id: str, keyframe_id: int, new_factor: gtsam.NonlinearFactorGraph, new_values: gtsam.Values) -> bool:
        if self.count_since_last_loop_closure < 4:
            self.count_since_last_loop_closure += 1
            return False  # Skip loop closure for the first 4 keyframes
        candidates = [
            kf
            for other_robot, robot_keyframes in self.keyframes.items()
            for kf in robot_keyframes.values()
            if (other_robot != robot_id or kf.kf_id < (keyframe_id - 19))
            and not self.gate.tainted(other_robot, kf.stamp)   # never close a loop on a diverged robot's scans
        ]
        if not candidates:
            return False

        kd_tree = KDTree([kf.ring_key for kf in candidates])
        k = min(5, len(candidates))
        top_5_indices = np.atleast_1d(
            kd_tree.query(self.keyframes[robot_id][keyframe_id].ring_key, k=k)[1]
        )
        matches = []
        for idx in top_5_indices:
            candidate_kf = candidates[int(idx)]
            candidate_sc = candidate_kf.scan_context
            current_sc = self.keyframes[robot_id][keyframe_id].scan_context
            distance, shift = self.scan_context_distance(current_sc, candidate_sc)
            matches.append((distance, shift))
        index = int(np.argmin([distance for distance, _ in matches]))
        distance, best_shift = matches[index]
        if distance < 0.2:
            candidate_kf = candidates[int(top_5_indices[index])]
            candidate_points = candidate_kf.points
            current_points = self.keyframes[robot_id][keyframe_id].points
            if candidate_points.size == 0 or current_points.size == 0:
                self.get_logger().warn(f"Empty point cloud for loop closure between keyframe {keyframe_id} and candidate {candidate_kf.kf_id}.")
                return False
            source_pcd = o3d.geometry.PointCloud()
            source_pcd.points = o3d.utility.Vector3dVector(current_points)
            target_pcd = o3d.geometry.PointCloud()
            target_pcd.points = o3d.utility.Vector3dVector(candidate_points)
            yaw = best_shift * (2.0 * np.pi / current_sc.shape[1])
            trans_init = np.eye(4)
            trans_init[:3, :3] = R.from_euler('z', yaw).as_matrix()
            current_key = self.keyframes[robot_id][keyframe_id].gtsam_key
            current_pose = new_values.atPose3(current_key)
            candidate_pose = self.current_estimate.atPose3(candidate_kf.gtsam_key)
            trans_init[2, 3] = float(
                current_pose.translation()[2] - candidate_pose.translation()[2]
            )
            reg_coarse = o3d.pipelines.registration.registration_icp(
                source_pcd, target_pcd, 1.5, trans_init,
                o3d.pipelines.registration.TransformationEstimationPointToPoint()
            )
            reg_p2p = o3d.pipelines.registration.registration_icp(
                source_pcd, target_pcd, 0.4, reg_coarse.transformation,
                o3d.pipelines.registration.TransformationEstimationPointToPoint()
            )

            est_dist = np.linalg.norm(
                current_pose.translation() - candidate_pose.translation()
            )
            if reg_p2p.fitness > 0.75 and reg_p2p.inlier_rmse < 0.10 and est_dist < 5.0:
                T_relative = reg_p2p.transformation
                new_factor.add(gtsam.BetweenFactorPose3(
                    candidate_kf.gtsam_key,
                    self.keyframes[robot_id][keyframe_id].gtsam_key,
                    matrix_to_gtsam(T_relative),
                    self.loop_noise
                ))
                self.count_since_last_loop_closure = 0  # Reset the counter after a successful loop closure
                self.get_logger().info(f"Loop closure added between keyframe {keyframe_id} and candidate {candidate_kf.kf_id}.")
                return True  # Loop closure added successfully
                
        return False  # No valid loop closure found


    
    def next_octomap_stamp(self):
        """Return a timestamp strictly newer than the previous OctoMap update."""
        stamp = self.get_clock().now().to_msg()
        stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        stamp_ns = max(stamp_ns, self._last_octomap_stamp_ns + 1_000_000)
        stamp.sec = stamp_ns // 1_000_000_000
        stamp.nanosec = stamp_ns % 1_000_000_000
        self._last_octomap_stamp_ns = stamp_ns
        return stamp

    def reset_octomap_and_replay(self):
        """Reset OctoMap, then replay all optimized keyframes in timestamp order."""
        if self._octomap_replay_timer is not None:
            self._octomap_replay_timer.cancel()
            self._octomap_replay_timer = None

        self._octomap_reset_pending = True
        future = self.octomap_reset_client.call_async(Empty.Request())
        future.add_done_callback(self._on_octomap_reset)

    def _on_octomap_reset(self, future):
        exception = future.exception()
        if exception is not None:
            self._octomap_reset_pending = False
            self.get_logger().error(f"Failed to reset OctoMap: {exception}")
            return

        self._octomap_reset_pending = False
        self._last_octomap_reset_time = time.monotonic()
        self._octomap_replay_keyframes = sorted(
            (kf for robot, robot_keyframes in self.keyframes.items() for kf in robot_keyframes.values()
             if not self.gate.tainted(robot, kf.stamp)),
            key=lambda kf: kf.stamp,
        )
        self._octomap_replay_index = 0
        if not self._octomap_replay_keyframes:
            return
        self._octomap_replay_timer = self.create_timer(
            0.02,
            self._replay_next_octomap_keyframe,
        )

    def _replay_next_octomap_keyframe(self):
        replay_batch_size = 5
        replay_end = min(
            self._octomap_replay_index + replay_batch_size,
            len(self._octomap_replay_keyframes),
        )
        while self._octomap_replay_index < replay_end:
            kf = self._octomap_replay_keyframes[self._octomap_replay_index]
            self.send_keyframe_to_octomap(kf, self.next_octomap_stamp())
            self._octomap_replay_index += 1

        if self._octomap_replay_index >= len(self._octomap_replay_keyframes):
            self._octomap_replay_timer.cancel()
            self._octomap_replay_timer = None


    def publish_optimized_map(self, robot_id: str, keyframe_id: int, loop_detected: bool):
        """Publish the updated optimized drone paths."""
        stamp = self.get_clock().now().to_msg()
        if loop_detected:
            for path_robot_id, drone_keyframes in self.keyframes.items():
                pose_matrices = [
                    self.current_estimate.atPose3(kf.gtsam_key).matrix()
                    for _, kf in sorted(drone_keyframes.items())
                    if self.current_estimate.exists(kf.gtsam_key)
                ]
                path = Path()
                path.header.stamp = stamp
                path.header.frame_id = 'map'

                if pose_matrices:
                    pose_matrices = np.stack(pose_matrices)
                    rot_stack = pose_matrices[:, :3, :3]
                    quaternions = R.from_matrix(rot_stack).as_quat()
                    for pose_matrix, quaternion in zip(pose_matrices, quaternions):
                        pose = PoseStamped()
                        pose.header.stamp = stamp
                        pose.header.frame_id = 'map'
                        pose.pose.position.x = float(pose_matrix[0, 3])
                        pose.pose.position.y = float(pose_matrix[1, 3])
                        pose.pose.position.z = float(pose_matrix[2, 3])
                        pose.pose.orientation.x = float(quaternion[0])
                        pose.pose.orientation.y = float(quaternion[1])
                        pose.pose.orientation.z = float(quaternion[2])
                        pose.pose.orientation.w = float(quaternion[3])
                        path.poses.append(pose)

                self.paths[path_robot_id] = path
                self.path_publishers[path_robot_id].publish(path)
        else:
            kf = self.keyframes[robot_id][keyframe_id]
            pose_matrix = self.current_estimate.atPose3(kf.gtsam_key).matrix()
            quaternion = R.from_matrix(pose_matrix[:3, :3]).as_quat()
            pose = PoseStamped()
            pose.header.stamp = stamp
            pose.header.frame_id = 'map'
            pose.pose.position.x = float(pose_matrix[0, 3])
            pose.pose.position.y = float(pose_matrix[1, 3])
            pose.pose.position.z = float(pose_matrix[2, 3])
            pose.pose.orientation.x = float(quaternion[0])
            pose.pose.orientation.y = float(quaternion[1])
            pose.pose.orientation.z = float(quaternion[2])
            pose.pose.orientation.w = float(quaternion[3])

            path = self.paths[robot_id]
            path.header.stamp = stamp
            path.header.frame_id = 'map'
            path.poses.append(pose)
            self.path_publishers[robot_id].publish(path)

    def update_global_map(self, robot_id: str, keyframe_id: int, loop_detected: bool):
        """Incrementally update the map, rebuilding cached poses after loop closure."""
        if loop_detected:
            transformed_clouds = []
            translation_threshold = 0.01
            rotation_threshold = np.deg2rad(0.5)

            for robot_keyframes in self.keyframes.values():
                for kf in robot_keyframes.values():
                    if not self.current_estimate.exists(kf.gtsam_key):
                        continue

                    pose_matrix = self.current_estimate.atPose3(kf.gtsam_key).matrix()
                    pose_moved = kf.last_T_map is None
                    if kf.last_T_map is not None:
                        translation_delta = np.linalg.norm(
                            pose_matrix[:3, 3] - kf.last_T_map[:3, 3]
                        )
                        rotation_delta = R.from_matrix(
                            kf.last_T_map[:3, :3].T @ pose_matrix[:3, :3]
                        ).magnitude()
                        pose_moved = (
                            translation_delta > translation_threshold
                            or rotation_delta > rotation_threshold
                        )

                    if pose_moved:
                        points = np.asarray(kf.points).reshape((-1, 3))
                        kf.cached_points_map = (
                            points @ pose_matrix[:3, :3].T + pose_matrix[:3, 3]
                        )
                        kf.last_T_map = pose_matrix.copy()
                    if kf.cached_points_map is not None and kf.cached_points_map.size:
                        transformed_clouds.append(kf.cached_points_map)

            points_map = (
                np.vstack(transformed_clouds)
                if transformed_clouds else np.empty((0, 3), dtype=np.float64)
            )
        else:
            kf = self.keyframes[robot_id][keyframe_id]
            pose_matrix = self.current_estimate.atPose3(kf.gtsam_key).matrix()
            points = np.asarray(kf.points).reshape((-1, 3))
            kf.cached_points_map = points @ pose_matrix[:3, :3].T + pose_matrix[:3, 3]
            kf.last_T_map = pose_matrix.copy()
            if kf.cached_points_map.size:
                points_map = np.vstack((self.global_map_points, kf.cached_points_map))
            else:
                points_map = self.global_map_points

        self.global_map_points = self.voxel_downsample(points_map)

    @staticmethod
    def voxel_downsample(points: np.ndarray) -> np.ndarray:
        if not points.size:
            return np.empty((0, 3), dtype=np.float64)
        cloud = o3d.geometry.PointCloud()
        cloud.points = o3d.utility.Vector3dVector(points)
        return np.asarray(cloud.voxel_down_sample(voxel_size=0.2).points)

    def publish_global_map(self):
        """Publish the cached global cloud when it has changed."""
        if not self.map_dirty:
            return

        cloud_header = Header()
        cloud_header.stamp = self.get_clock().now().to_msg()
        cloud_header.frame_id = 'map'
        self.cloud_publisher.publish(
            point_cloud2.create_cloud_xyz32(cloud_header, self.global_map_points)
        )
        self.map_dirty = False

    def send_or_hold_keyframe(self, kf: Keyframe):
        """
        Send a keyframe to OctoMap, or hold it until octomap_server subscribes.

        /octomap_cloud_in is volatile: a keyframe published before octomap_server (started by the
        same launch) has subscribed is lost. A hovering drone makes no further keyframes, so the
        occupancy map stayed empty and drone_flight rejected every goal ("no occupied-cell map
        snapshot"), seen on the lab VM 2026-11-22.
        """
        if self.octomap_cloud_pub.get_subscription_count() == 0:
            self._octomap_waiting.append(kf)
            return
        self.send_keyframe_to_octomap(kf, self.next_octomap_stamp())

    def _flush_waiting_octomap(self):
        """Send held keyframes, oldest first, once octomap_server is subscribed."""
        if not self._octomap_waiting or self.octomap_cloud_pub.get_subscription_count() == 0:
            return
        waiting, self._octomap_waiting = self._octomap_waiting, []
        for kf in waiting:
            self.send_keyframe_to_octomap(kf, self.next_octomap_stamp())

    def send_keyframe_to_octomap(self, kf: Keyframe, stamp_msg):
        """Publish a keyframe cloud with its optimized pose for octomap."""
        pose_matrix = self.current_estimate.atPose3(kf.gtsam_key).matrix()

    def send_points_to_octomap(self, pose_matrix, points, stamp_msg):
        """Publish a base_link cloud for octomap, with map -> octomap_sensor set to its pose."""
        transform_message = TransformStamped()
        transform_message.header.stamp = stamp_msg
        transform_message.header.frame_id = 'map'
        transform_message.child_frame_id = 'octomap_sensor'
        transform_message.transform.translation.x = float(pose_matrix[0, 3])
        transform_message.transform.translation.y = float(pose_matrix[1, 3])
        transform_message.transform.translation.z = float(pose_matrix[2, 3])
        quaternion = R.from_matrix(pose_matrix[:3, :3]).as_quat()
        transform_message.transform.rotation.x = float(quaternion[0])
        transform_message.transform.rotation.y = float(quaternion[1])
        transform_message.transform.rotation.z = float(quaternion[2])
        transform_message.transform.rotation.w = float(quaternion[3])
        self.tf_broadcast.sendTransform(transform_message)

        cloud_header = Header()
        cloud_header.stamp = stamp_msg
        cloud_header.frame_id = 'octomap_sensor'
        cloud = point_cloud2.create_cloud_xyz32(
            cloud_header,
            np.asarray(points).reshape((-1, 3)),
        )
        self.octomap_cloud_pub.publish(cloud)

    def publish_correction(self, robot_id, keyframe_id):
        """Cache the corrected map-to-odom transform for a specific robot."""
        if robot_id not in self.keyframes or keyframe_id not in self.keyframes[robot_id]:
            self.get_logger().warn(f"Keyframe {keyframe_id} for robot {robot_id} not found.")
            return
        kf = self.keyframes[robot_id][keyframe_id]
        optimized_pose = self.current_estimate.atPose3(kf.gtsam_key).matrix()
        raw_odom = self.keyframes[robot_id][keyframe_id].T_odom 
        updated_odom = optimized_pose @ np.linalg.inv(raw_odom)
        self.latest_map_to_odom[robot_id] = updated_odom
        self.get_logger().info(
            f"Corrected pose for robot {robot_id}, keyframe {keyframe_id}: {optimized_pose}"
        )

    def broadcast_latest_corrections(self):
        """Periodically broadcast the latest map-to-odom transform for each robot."""
        stamp = self.get_clock().now().to_msg()
        for robot_id, updated_odom in self.latest_map_to_odom.items():
            transform_message = TransformStamped()
            transform_message.header.stamp = stamp
            transform_message.header.frame_id = "map"
            transform_message.child_frame_id = f"{robot_id}/odom"
            transform_message.transform.translation.x = float(updated_odom[0, 3])
            transform_message.transform.translation.y = float(updated_odom[1, 3])
            transform_message.transform.translation.z = float(updated_odom[2, 3])
            rotation_quat = R.from_matrix(updated_odom[:3, :3]).as_quat()
            transform_message.transform.rotation.x = float(rotation_quat[0])
            transform_message.transform.rotation.y = float(rotation_quat[1])
            transform_message.transform.rotation.z = float(rotation_quat[2])
            transform_message.transform.rotation.w = float(rotation_quat[3])
            self.tf_broadcast.sendTransform(transform_message)



def main(args=None):
    rclpy.init(args=args)
    node = SlamBackendNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()