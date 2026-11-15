"""One mocked planning goal; only assignment status enters mission control."""
import json

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class AssignmentDemo(Node):
    def __init__(self):
        super().__init__('assignment_demo')
        self.goal = dict(assignment_id='demo-drone1-001', drone='drone1',
                         frame_id='world', x=1.0, y=0.0, z=1.2)
        self.accepted = False
        self.arrived = False
        self.publisher = self.create_publisher(String, '/drone1/assignment', 10)
        self.create_subscription(String, '/drone1/assignment_status', self.on_status, 10)
        self.create_timer(1.0, self.send)

    def send(self):
        if self.get_clock().now().nanoseconds == 0 or self.accepted:
            return
        self.publisher.publish(String(data=json.dumps(self.goal)))
        self.get_logger().info(f"ASSIGN {self.goal['assignment_id']} sim_time_ns="
                               f'{self.get_clock().now().nanoseconds}')

    def on_status(self, msg):
        event = json.loads(msg.data)
        if event['assignment_id'] != self.goal['assignment_id'] or event['drone'] != 'drone1':
            return
        if event['status'] == 'ACCEPTED':
            self.accepted = True
        if event['status'] == 'ARRIVED' and self.accepted:
            self.arrived = True
        self.get_logger().info(msg.data)


def main(args=None):
    rclpy.init(args=args)
    node = AssignmentDemo()
    try:
        while rclpy.ok() and not node.arrived:
            rclpy.spin_once(node, timeout_sec=1.0)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
