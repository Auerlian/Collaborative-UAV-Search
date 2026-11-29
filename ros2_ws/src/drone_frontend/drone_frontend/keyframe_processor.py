from collections import deque
from math import sqrt

import numpy as np
import open3d as o3d
import rclpy
from drone_measurements.msg import Keyframe
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSPresetProfiles
from scipy.spatial.transform import Rotation as R
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from tf2_ros import Buffer, TransformException, TransformListener


def _stamp_to_ns(stamp) -> int:
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


class KeyframeProcessor(Node):
    """Extracts 0.20 m downsampled, timestamp-synchronized keyframes + Scan Context descriptors."""

    def __init__(self):
        super().__init__('keyframe_processor')
        self.drone_name = self.declare_parameter('drone_name', 'drone1').value
        self.keyframe_distance = float(self.declare_parameter('keyframe_distance', 0.35).value)
        self.voxel_size = float(self.declare_parameter('voxel_size', 0.20).value)
        self.min_range = float(self.declare_parameter('min_range', 0.30).value)
        self.max_sync_slop_sec = float(self.declare_parameter('max_sync_slop_sec', 0.035).value)

        self.previous_position = None
        self.previous_orientation = None
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.cloud_buffer: deque[tuple[int, PointCloud2]] = deque(maxlen=30)
        self.previous_pose = None
        self.keyframe_id_counter = 0
        self._diverged = False

        self.result_publisher = self.create_publisher(
            Keyframe,
            '/keyframe_result',
            20,
        )

        self.input_subscription_1 = self.create_subscription(
            Odometry,
            f'/{self.drone_name}/kiss/odometry',
            self.ProcessOdometry,
            20,
        )
        self.input_subscription_2 = self.create_subscription(
            PointCloud2,
            f'/{self.drone_name}/points',
            self.input_2_callback,
            QoSPresetProfiles.SENSOR_DATA.value,
        )

        self.get_logger().info(
            f'Keyframe processor started for {self.drone_name} '
            f'(kf_dist={self.keyframe_distance:.2f} m, voxel_size={self.voxel_size:.2f} m, '
            f'max_sync_slop={self.max_sync_slop_sec*1e3:.0f} ms)'
        )

    def _find_synced_cloud(self, odom_stamp) -> PointCloud2 | None:
        """Return the buffered PointCloud2 closest in timestamp to odom_stamp within slop."""
        if not self.cloud_buffer:
            return None
        target_ns = _stamp_to_ns(odom_stamp)
        best_dt_ns, best_cloud = min(
            ((abs(c_ns - target_ns), c_msg) for c_ns, c_msg in self.cloud_buffer),
            key=lambda pair: pair[0],
        )
        if best_dt_ns > int(self.max_sync_slop_sec * 1e9):
            return None
        return best_cloud

    def ProcessOdometry(self, message: Odometry):
        if self._diverged or not self.cloud_buffer:
            return
        keyframe = False
        current_quat = [
            message.pose.pose.orientation.x,
            message.pose.pose.orientation.y,
            message.pose.pose.orientation.z,
            message.pose.pose.orientation.w,
        ]
        cos_tilt = 1.0 - 2.0 * (current_quat[0] ** 2 + current_quat[1] ** 2)
        if self.keyframe_id_counter > 0 and cos_tilt < 0.5:
            self._diverged = True
            self.get_logger().warn(f'{self.drone_name} tilted >60 deg (crashed); quarantining frontend from shared map.')
            return
        current_rot = R.from_quat(current_quat)
        if self.previous_position is not None:
            displacement = sqrt(
                (message.pose.pose.position.x - self.previous_position.x) ** 2
                + (message.pose.pose.position.y - self.previous_position.y) ** 2
                + (message.pose.pose.position.z - self.previous_position.z) ** 2
            )
            if displacement > 6.0:
                self._diverged = True
                self.get_logger().warn(f'{self.drone_name} odom jumped {displacement:.1f} m; quarantining frontend from shared map.')
                return
            accumulated_distance = displacement
            delta_rotation = self.previous_orientation.inv() * current_rot
            accumulated_rotation = float(np.linalg.norm(delta_rotation.as_rotvec(degrees=True)))
        else:
            keyframe = True
            accumulated_distance = 0.0
            accumulated_rotation = 0.0

        if (
            accumulated_distance >= self.keyframe_distance
            or (accumulated_rotation >= 60.0 and accumulated_distance >= 0.20)
            or keyframe
        ):
            synced_cloud = self._find_synced_cloud(message.header.stamp)
            if synced_cloud is None:
                return
            self.get_logger().info(
                f'Keyframe detected. Accumulated distance: {accumulated_distance:.2f} m, '
                f'Accumulated rotation: {accumulated_rotation:.2f}°'
            )
            self.previous_pose = message.pose.pose
            successful = self.publish_keyframe(message, synced_cloud)
            if successful:
                self.previous_position = message.pose.pose.position
                self.previous_orientation = current_rot

    def input_2_callback(self, message: PointCloud2):
        self.cloud_buffer.append((_stamp_to_ns(message.header.stamp), message))

    def publish_keyframe(self, odom_msg: Odometry, cloud_msg: PointCloud2) -> bool:
        if self.keyframe_id_counter == 0 and self.result_publisher.get_subscription_count() == 0:
            return False
        point = point_cloud2.read_points_numpy(
            cloud_msg, field_names=('x', 'y', 'z'), skip_nans=True
        )
        points = point[np.isfinite(point).all(axis=1)]
        if self.min_range > 0.0 and points.size > 0:
            points = points[np.linalg.norm(points, axis=1) >= self.min_range]
        if points.size == 0:
            return False

        header = odom_msg.header
        pcd = o3d.geometry.PointCloud()
        pcd.points = o3d.utility.Vector3dVector(points.astype(np.float64))
        downsampled_pcd = pcd.voxel_down_sample(voxel_size=self.voxel_size)
        downsampled_points = np.asarray(downsampled_pcd.points, dtype=np.float32)
        try:
            tf_msg = self.tf_buffer.lookup_transform(
                f'{self.drone_name}/base_link',
                cloud_msg.header.frame_id,
                rclpy.time.Time(),
            )
        except TransformException as ex:
            self.get_logger().warn(f'Could not transform cloud: {ex}')
            return False

        q = tf_msg.transform.rotation
        t = tf_msg.transform.translation
        rot_matrix = R.from_quat([q.x, q.y, q.z, q.w]).as_matrix().astype(np.float32)
        trans_vec = np.array([t.x, t.y, t.z], dtype=np.float32)

        downsampled_points = (downsampled_points @ rot_matrix.T) + trans_vec
        if downsampled_points.shape[0] < 30:
            self.get_logger().warn('Too few points available after downsampling; skipping keyframe.')
            return False

        header.frame_id = f'{self.drone_name}/base_link'
        scan_context, ring_key = self.gen_scan_context(downsampled_points)
        if scan_context is None or ring_key is None:
            self.get_logger().warn('Failed to generate scan context for keyframe.')
            return False

        point_cloud_msg = point_cloud2.create_cloud_xyz32(header, downsampled_points)
        keyframe = Keyframe()
        keyframe.robot_id = self.drone_name
        keyframe.keyframe_id = self.keyframe_id_counter
        self.keyframe_id_counter += 1
        keyframe.header = header
        keyframe.pose = self.previous_pose
        keyframe.downsampled_cloud = point_cloud_msg
        keyframe.scan_key = ring_key.tolist()
        keyframe.scan_context = scan_context.flatten().tolist()
        keyframe.scan_context_rows = scan_context.shape[0]
        keyframe.scan_context_cols = scan_context.shape[1]
        self.result_publisher.publish(keyframe)
        return True

    def gen_scan_context(self, points):
        if points.size == 0:
            self.get_logger().warn('Empty point cloud received for scan context generation.')
            return None, None

        contextMatrix = np.full((20, 60), -np.inf, dtype=np.float32)

        r_dist = np.hypot(points[:, 0], points[:, 1])
        valid = (r_dist > 0.0) & (r_dist < 20.0)
        if not np.any(valid):
            return np.zeros((20, 60), dtype=np.float32), np.zeros(20, dtype=np.float32)

        pts = points[valid]
        r_dist = r_dist[valid]
        rings = np.floor(r_dist).astype(int)

        theta = np.mod(np.arctan2(pts[:, 1], pts[:, 0]), 2 * np.pi)
        pin = np.floor((theta / (2 * np.pi)) * 60).astype(int)
        pin = np.clip(pin, 0, 59)
        floor_z = np.percentile(pts[:, 2], 2)
        z_heights = pts[:, 2] - floor_z
        np.maximum.at(contextMatrix, (rings, pin), z_heights)
        contextMatrix[contextMatrix == -np.inf] = 0.0

        ring_key = np.mean(contextMatrix, axis=1)
        return contextMatrix, ring_key


def main(args=None):
    rclpy.init(args=args)
    node = KeyframeProcessor()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
