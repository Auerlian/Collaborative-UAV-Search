"""MOCK localisation: command integration for the kinematic demo, never truth.

Known world-relative starting pad + body velocity commands + simulation clock.
No sensor correction: collision, latency and drift can invalidate this estimate.
"""
import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry


class CommandOdometry(Node):
    def __init__(self):
        super().__init__('command_odometry')
        name = self.declare_parameter('drone_name', 'drone1').value
        pose = self.declare_parameter('spawn_pose', [0., 0., .08, 0., 0., 0.]).value
        self.x, self.y, self.z, _, _, self.yaw = pose
        self.command = Twist()
        self.last = None
        self.pub = self.create_publisher(Odometry, f'/{name}/pose_estimate', 10)
        self.create_subscription(Twist, f'/{name}/cmd_vel', self.on_command, 10)
        self.create_timer(.02, self.tick)
        self.get_logger().warning('MOCK localisation: command integration from known spawn; no sensor correction')

    def integrate(self):
        now = self.get_clock().now()
        dt = 0. if self.last is None else (now - self.last).nanoseconds * 1e-9
        self.last = now
        if dt < 0. or dt > .5:
            return
        v = self.command
        yaw = self.yaw + .5 * v.angular.z * dt
        self.x += (math.cos(yaw) * v.linear.x - math.sin(yaw) * v.linear.y) * dt
        self.y += (math.sin(yaw) * v.linear.x + math.cos(yaw) * v.linear.y) * dt
        self.z += v.linear.z * dt
        self.yaw += v.angular.z * dt

    def on_command(self, msg):
        self.integrate()
        self.command = msg

    def tick(self):
        self.integrate()
        msg = Odometry()
        msg.header.frame_id = 'world'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x, msg.pose.pose.position.y, msg.pose.pose.position.z = self.x, self.y, self.z
        msg.pose.pose.orientation.z = math.sin(self.yaw / 2)
        msg.pose.pose.orientation.w = math.cos(self.yaw / 2)
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = CommandOdometry()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
