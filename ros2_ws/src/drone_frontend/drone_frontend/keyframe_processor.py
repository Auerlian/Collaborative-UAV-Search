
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


class KeyframeProcessor(Node):
    """Template node with multiple input subscriptions and one result publisher."""

    def __init__(self):
        super().__init__('keyframe_processor')
        self.drone_name = self.declare_parameter('drone_name', 'drone1').value
        self.previous_position = None
        self.previous_orientation = None
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.latest_point_cloud = None
        self.previous_pose = None
        self.keyframe_id_counter = 0  # Counter for keyframe IDs

        self.result_publisher = self.create_publisher(
            Keyframe,
            '/keyframe_result',
            10,
        )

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

        

    def input_2_callback(self, message):
        
        self.latest_point_cloud = message
    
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

            
            
        if self.latest_point_cloud is not None:
            # Save the latest point cloud to a file
            point = point_cloud2.read_points_numpy(self.latest_point_cloud, field_names=("x", "y", "z"), skip_nans=True)
            points = point[np.isfinite(point).all(axis=1)]
            header = odom_msg.header
            pcd = o3d.geometry.PointCloud()
            pcd.points = o3d.utility.Vector3dVector(points.astype(np.float64))
            downsampled_pcd = pcd.voxel_down_sample(voxel_size=0.2)
            downsampled_points = np.asarray(downsampled_pcd.points, dtype=np.float32)
            try:
                tf_msg = self.tf_buffer.lookup_transform(
                    f'{self.drone_name}/base_link',       # target frame
                    self.latest_point_cloud.header.frame_id,  # source frame
                    rclpy.time.Time()
                )
            except TransformException as ex:
                self.get_logger().warn(f"Could not transform cloud: {ex}")
                return False
            
            # Extract rotation (as 3x3 matrix) and translation (as 3-vector)
            q = tf_msg.transform.rotation
            t = tf_msg.transform.translation
            rot_matrix = R.from_quat([q.x, q.y, q.z, q.w]).as_matrix().astype(np.float32)
            trans_vec = np.array([t.x, t.y, t.z], dtype=np.float32)
            
            # Transform all N points: P_base = P_lidar @ R^T + t
            downsampled_points = (downsampled_points @ rot_matrix.T) + trans_vec
            if downsampled_points.size == 0:
                self.get_logger().warn("No points available after downsampling.")
                return False
            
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