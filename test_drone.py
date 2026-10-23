"""Take off, hover for five seconds and land. Simulator-truth test only."""
import argparse
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool


class DroneTest(Node):
    def __init__(self, drone):
        super().__init__('test_drone')
        self.height = None
        self.received_at = 0.0
        ns = f'/drone_{drone}'
        self.velocity = self.create_publisher(Twist, f'{ns}/cmd_vel', 10)
        self.enable = self.create_publisher(Bool, f'{ns}/enable', 10)
        self.create_subscription(Odometry, f'/evaluation/drone_{drone}/ground_truth', self.on_pose, 10)

    def on_pose(self, message):
        self.height = message.pose.pose.position.z
        self.received_at = time.monotonic()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--drone', type=int, choices=(0, 1, 2), default=0)
    args = parser.parse_args()
    rclpy.init()
    node = DroneTest(args.drone)
    stage = 'takeoff'
    held_since = None
    start = time.monotonic()
    landed = False
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
            now = time.monotonic()
            if now - start > 60:
                raise RuntimeError('Flight test timed out.')
            if node.height is None:
                if now - start > 15:
                    raise RuntimeError('No pose received. Start the simulation in the same ROS domain.')
                continue
            if now - node.received_at > 1:
                raise RuntimeError('Pose feedback stopped.')
            node.enable.publish(Bool(data=True))
            target = 0.12 if stage == 'land' else 1.0
            command = Twist()
            command.linear.z = max(-0.3, min(0.3, target - node.height))
            node.velocity.publish(command)
            if stage == 'takeoff' and abs(node.height - 1.0) < 0.1:
                held_since = now
                stage = 'hover'
                print('At 1 m. Hovering for five seconds.', flush=True)
            elif stage == 'hover':
                if abs(node.height - 1.0) >= 0.1:
                    held_since = now
                elif now - held_since >= 5:
                    stage = 'land'
                    print('Hover passed. Landing.', flush=True)
            elif stage == 'land' and node.height < 0.15:
                landed = True
                print('PASS: took off, hovered and landed.', flush=True)
                break
    except KeyboardInterrupt:
        print('Test interrupted.', flush=True)
    finally:
        node.velocity.publish(Twist())
        # Disable motors only after landing; an interrupted airborne test stays enabled.
        if landed:
            node.enable.publish(Bool(data=False))
            rclpy.spin_once(node, timeout_sec=0.1)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
