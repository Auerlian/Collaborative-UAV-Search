"""Ground-truth helper for one drone (evaluation and visualisation only).

* Publishes ``/<drone>/ground_truth/path`` (nav_msgs/Path in the world frame)
  so you can see the true trajectory in RViz.
* Optionally broadcasts TF ``world -> <drone>/base_link`` from ground truth.
  This is only for Phase 1, so the LiDAR cloud shows up in the world frame.
  From Phase 2 on, your odometry owns ``<drone>/odom -> <drone>/base_link``,
  so launch with ``publish_gt_tf:=false`` (a frame can't have two parents).
* Optionally writes the trajectory as a TUM file
  (``timestamp x y z qx qy qz qw``) that ``evo`` can read directly.
"""

import math
import os

import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import Odometry, Path
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from tf2_ros import TransformBroadcaster


class GroundTruthNode(Node):

    def __init__(self):
        super().__init__('ground_truth')
        p = self.declare_parameter
        self.drone = p('drone_name', 'drone1').value
        self.world_frame = p('world_frame', 'world').value
        self.publish_tf = bool(p('publish_tf', True).value)
        tum_file = p('tum_file', '').value
        self.path_min_dist = float(p('path_min_distance', 0.05).value)

        self.base_frame = f'{self.drone}/base_link'
        self.tf_broadcaster = TransformBroadcaster(self) if self.publish_tf else None

        self.path = Path()
        self.path.header.frame_id = self.world_frame
        self.path_pub = self.create_publisher(Path, f'/{self.drone}/ground_truth/path', 10)
        self.create_timer(0.5, self._publish_path)

        self.tum = None
        self.tum_lines = 0
        if tum_file:
            tum_file = os.path.expanduser(tum_file)
            os.makedirs(os.path.dirname(os.path.abspath(tum_file)), exist_ok=True)
            self.tum = open(tum_file, 'w', encoding='utf-8')
            self.get_logger().info(f'Writing ground truth (TUM format) to {tum_file}')

        self.create_subscription(Odometry, f'/{self.drone}/ground_truth/odom', self._on_odom, 50)

    def _on_odom(self, msg: Odometry):
        pose = msg.pose.pose
        stamp = msg.header.stamp

        if self.tf_broadcaster is not None:
            t = TransformStamped()
            t.header.stamp = stamp
            t.header.frame_id = self.world_frame
            t.child_frame_id = self.base_frame
            t.transform.translation.x = pose.position.x
            t.transform.translation.y = pose.position.y
            t.transform.translation.z = pose.position.z
            t.transform.rotation = pose.orientation
            self.tf_broadcaster.sendTransform(t)

        if self.tum is not None:
            ts = stamp.sec + stamp.nanosec * 1e-9
            q, pp = pose.orientation, pose.position
            self.tum.write(f'{ts:.9f} {pp.x:.6f} {pp.y:.6f} {pp.z:.6f} '
                           f'{q.x:.9f} {q.y:.9f} {q.z:.9f} {q.w:.9f}\n')
            self.tum_lines += 1
            if self.tum_lines % 100 == 0:
                self.tum.flush()

        last = self.path.poses[-1].pose.position if self.path.poses else None
        if last is None or math.dist((last.x, last.y, last.z),
                                     (pose.position.x, pose.position.y, pose.position.z)) \
                >= self.path_min_dist:
            ps = PoseStamped()
            ps.header.stamp = stamp
            ps.header.frame_id = self.world_frame
            ps.pose = pose
            self.path.poses.append(ps)

    def _publish_path(self):
        if self.path.poses:
            self.path.header.stamp = self.path.poses[-1].header.stamp
            self.path_pub.publish(self.path)

    def destroy_node(self):
        if self.tum is not None:
            self.tum.close()
            self.tum = None
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = GroundTruthNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
