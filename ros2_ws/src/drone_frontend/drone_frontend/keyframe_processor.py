
from tf2_ros import Buffer, TransformListener, TransformException
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs_py import point_cloud2
from sensor_msgs.msg import PointCloud2
import numpy as np
from scipy.spatial.transform import Rotation as R
from math import sqrt
import open3d as o3d
from collections import deque
from drone_measurements.msg import Keyframe


def first_keyframe_can_go(keyframe_id: int, subscribers: int) -> bool:
    """Later keyframes always go; the first one only once someone (the backend) is subscribed."""
    return keyframe_id > 0 or subscribers > 0


def stamp_ns(stamp) -> int:
    """Return a builtin_interfaces Time as integer nanoseconds."""
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def cloud_for_stamp(clouds, stamp, tolerance_ns: int = 5_000_000):
    """
    Return the scan whose stamp matches an odometry stamp, or None if it is not held.

    KISS-ICP stamps each odometry message with the scan it registered. A keyframe used to pair
    that pose with whatever scan arrived last, which is the next scan when KISS-ICP is slower than
    the lidar: while the drone turns at 0.5 rad/s that puts walls 10 m away 0.5 m out of place.
    """
    target = stamp_ns(stamp)
    best = min(clouds, key=lambda c: abs(stamp_ns(c.header.stamp) - target), default=None)
    if best is None or abs(stamp_ns(best.header.stamp) - target) > tolerance_ns:
        return None
    return best


def in_range(points, min_range: float, max_range: float):
    """
    Keep finite lidar-frame points between min_range and max_range of the sensor.

    The PX4 x500's 64-beam lidar sees its own arms and legs: about 2% of every scan lies 0.25-0.5 m
    from the sensor (tb_px4_map_1). KISS-ICP drops them (its min_range is 0.5 m) but keyframes
    used to keep them, and OctoMap marked occupied cells along the drone's own path, which
    drone_flight then treats as obstacles.
    """
    points = points[np.isfinite(points).all(axis=1)]
    distance = np.linalg.norm(points, axis=1)
    return points[(distance >= min_range) & (distance <= max_range)]


def map_scan_due(stamp_s: float, last_s, period_s: float) -> bool:
    """Return True when a scan between keyframes should go to the map (period_s <= 0: never)."""
    return period_s > 0 and (last_s is None or stamp_s - last_s >= period_s or stamp_s < last_s)


class KeyframeProcessor(Node):
    """Template node with multiple input subscriptions and one result publisher."""

    def __init__(self):
        super().__init__('keyframe_processor')
        self.drone_name = self.declare_parameter('drone_name', 'drone1').value
        # Same limits as KISS-ICP (slam_stack.launch.py min_range/max_range).
        self.min_range = float(self.declare_parameter('min_range', 0.5).value)
        self.max_range = float(self.declare_parameter('max_range', 40.0).value)
        # Keyframes come once per metre, so the OctoMap used to get one scan per metre flown
        # (3 scans for a 3 m PX4 goal) and showed fragments. Scans in between go to /map_scan,
        # for the map only.
        self.map_scan_period = float(self.declare_parameter('map_scan_period', 0.5).value)
        self.last_map_scan_s = None
        self.previous_position = None
        self.previous_orientation = None
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.latest_point_cloud = None
        self.recent_clouds = deque(maxlen=20)  # 2 s of 10 Hz scans, matched to odometry by stamp
        self.previous_pose = None
        self.keyframe_id_counter = 0  # Counter for keyframe IDs

        self.result_publisher = self.create_publisher(
            Keyframe,
            '/keyframe_result',
            100,  # was 10: a tumbling drone sends keyframe bursts and the backend needs every id
        )
        self.map_scan_publisher = self.create_publisher(Keyframe, '/map_scan', 10)

        # Replace String and the example topic names with the message types and
        # topics used by your application. Add one subscription per input topic.
        self.input_subscription_1 = self.create_subscription(
            Odometry,
            f'/{self.drone_name}/kiss/odometry',
            self.ProcessOdometry,
            10,
        )
        self.input_subscription_2 = self.create_subscription(
            PointCloud2,
            f'/{self.drone_name}/points',
            self.input_2_callback,
            10,
        )

        self.get_logger().info('Keyframe processor node started')

    def ProcessOdometry(self, message):
        if self.latest_point_cloud is None: return
        keyframe = False
        current_quat = [message.pose.pose.orientation.x, message.pose.pose.orientation.y, message.pose.pose.orientation.z, message.pose.pose.orientation.w]
        current_rot = R.from_quat(current_quat)
        if self.previous_position is not None:
            displacement = sqrt((message.pose.pose.position.x - self.previous_position.x) ** 2 +
                              (message.pose.pose.position.y - self.previous_position.y) ** 2 +
                              (message.pose.pose.position.z - self.previous_position.z) ** 2)
            accumulated_distance = displacement
            delta_rotation = self.previous_orientation.inv() * current_rot
            delta_degrees = np.linalg.norm(delta_rotation.as_rotvec(degrees=True))
            accumulated_rotation = delta_degrees
            # self.previous_position = message.pose.pose.position
            # self.previous_orientation = current_rot
        else:
            keyframe = True 
            accumulated_distance = 0.0
            accumulated_rotation = 0.0
        
        
        if accumulated_distance >= 1 or (accumulated_rotation >= 60.0 and accumulated_distance >=0.2) or keyframe:
            self.get_logger().info(f"Keyframe detected. Accumulated distance: {accumulated_distance:.2f} m, Accumulated rotation: {accumulated_rotation:.2f}°")
            
            self.previous_pose = message.pose.pose
            successful = self.publish_keyframe(message)
            if successful:
                self.previous_position = message.pose.pose.position
                self.previous_orientation = current_rot
            accumulated_distance = 0.0
            accumulated_rotation = 0.0
            if successful:
                return

        stamp_s = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
        if map_scan_due(stamp_s, self.last_map_scan_s, self.map_scan_period):
            if self.publish_map_scan(message):
                self.last_map_scan_s = stamp_s


    def input_2_callback(self, message):
        
        self.latest_point_cloud = message
        self.recent_clouds.append(message)
    
    def publish_keyframe(self,odom_msg):
        # Implementation for publishing keyframe
        if self.latest_point_cloud is None:
            self.get_logger().warn("No point cloud available to save for keyframe.")
            return False
        # The first keyframe anchors map -> droneN/odom in the backend, and the next one only comes after
        # 1 m of motion. Published before DDS has matched the backend, it is lost and a grounded drone never
        # gets a SLAM pose, so hold it (retried on the next odometry message) until the backend subscribes.
        if not first_keyframe_can_go(self.keyframe_id_counter, self.result_publisher.get_subscription_count()):
            self.get_logger().warn("Holding the first keyframe until the SLAM backend subscribes.",
                                   throttle_duration_sec=2.0)
            return False

            
        cloud = cloud_for_stamp(self.recent_clouds, odom_msg.header.stamp)
        if cloud is None:
            self.get_logger().warn("No scan matches the odometry stamp; waiting for the next one.",
                                   throttle_duration_sec=2.0)
            return False
        downsampled_points = self.scan_in_base(cloud)
        if downsampled_points is not None:
            header = odom_msg.header
            header.frame_id = f'{self.drone_name}/base_link'
            scan_context, ring_key = self.gen_scan_context(downsampled_points)
            if scan_context is None or ring_key is None:
                self.get_logger().warn("Failed to generate scan context for keyframe.")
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
            flattened_scan_context = scan_context.flatten().tolist()
            keyframe.scan_context = flattened_scan_context
            keyframe.scan_context_rows = scan_context.shape[0]
            keyframe.scan_context_cols = scan_context.shape[1]
            self.result_publisher.publish(keyframe)
            return True
        return False


    def scan_in_base(self, cloud):
        """Return a scan's in-range points, 0.2 m voxel downsampled, in base_link (or None)."""
        point = point_cloud2.read_points_numpy(cloud, field_names=("x", "y", "z"), skip_nans=True)
        points = in_range(np.asarray(point, dtype=np.float64), self.min_range, self.max_range)
        pcd = o3d.geometry.PointCloud()
        pcd.points = o3d.utility.Vector3dVector(points)
        downsampled_points = np.asarray(
            pcd.voxel_down_sample(voxel_size=0.2).points, dtype=np.float32)
        try:
            tf_msg = self.tf_buffer.lookup_transform(
                f'{self.drone_name}/base_link', cloud.header.frame_id, rclpy.time.Time())
        except TransformException as ex:
            self.get_logger().warn(f"Could not transform cloud: {ex}")
            return None
        q = tf_msg.transform.rotation
        t = tf_msg.transform.translation
        rot_matrix = R.from_quat([q.x, q.y, q.z, q.w]).as_matrix().astype(np.float32)
        trans_vec = np.array([t.x, t.y, t.z], dtype=np.float32)
        downsampled_points = (downsampled_points @ rot_matrix.T) + trans_vec  # R P_lidar + t
        if downsampled_points.size == 0:
            self.get_logger().warn("No points available after downsampling.")
            return None
        return downsampled_points

    def publish_map_scan(self, odom_msg):
        """Publish a scan between keyframes, with its odometry pose, for OctoMap only."""
        if self.map_scan_publisher.get_subscription_count() == 0:
            return False
        cloud = cloud_for_stamp(self.recent_clouds, odom_msg.header.stamp)
        points = None if cloud is None else self.scan_in_base(cloud)
        if points is None:
            return False
        header = odom_msg.header
        header.frame_id = f'{self.drone_name}/base_link'
        scan = Keyframe()
        scan.robot_id = self.drone_name
        scan.header = header
        scan.pose = odom_msg.pose.pose
        scan.downsampled_cloud = point_cloud2.create_cloud_xyz32(header, points)
        self.map_scan_publisher.publish(scan)
        return True

    def gen_scan_context(self, points):
        
        if points.size == 0:
            self.get_logger().warn("Empty point cloud received for scan context generation.")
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
        floor_z = np.percentile(pts[:, 2], 2)   # Z of the floor in base_link frame
        z_heights = pts[:, 2] - floor_z 
        np.maximum.at(contextMatrix, (rings,pin), z_heights)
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