"""ROS flight + normal collaboration, with labelled seed-7 planning/perception fixtures.

Run from repo root with ROS and drone_slam_sim sourced. No truth subscriptions.
"""
import json
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from collaboration import Sighting, SecondView, Verdict, Signal, MessageKind
from collaboration_example import MockRun
from coordination_kernel import ReportKind

DOOR_X = 7.444
VERIFY_TASK = 'verify-seed7-candidate'
ROUTES = {
    'drone1': [[5.85, -3.9, 1.0], [DOOR_X, -3.9, 1.0], [DOOR_X, -1.8, 1.0]],
    'drone2': [[9.1, -3.9, 1.0], [DOOR_X, -3.9, 1.0], [DOOR_X, -2.6, 1.0]],
}


class Handoff(Node):
    def __init__(self):
        super().__init__('seed7_handoff')
        self.single = self.declare_parameter('single', False).value
        self.mock = MockRun('seed7-live-handoff')
        self.goal = None
        self.accepted = False
        self.done = False
        self.attempt = None
        self.started = False
        self.event_index = 0
        self.pubs = {}
        for drone in ROUTES:
            self.pubs[drone] = self.create_publisher(String, f'/{drone}/assignment', 10)
            self.create_subscription(String, f'/{drone}/assignment_status', self.on_status, 10)
        self.create_timer(1., self.tick)

    def seconds(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def assign(self, drone, assignment):
        points = ROUTES[drone]
        self.goal = dict(assignment_id=assignment, drone=drone, frame_id='world',
                         x=points[-1][0], y=points[-1][1], z=points[-1][2], waypoints=points)
        self.accepted = False
        self.get_logger().info(f'ASSIGN {json.dumps(self.goal)} sim_time={self.seconds():.3f}')

    def verification_routes(self, now):
        return self.mock.routes(VERIFY_TASK, {'uav-1': 1., 'uav-2': 2.}, now)

    def tick(self):
        now = self.seconds()
        if now < 12. or self.done:
            return
        if not self.started:
            self.started = True
            self.mock.collab.send_signal(Signal.START, now)
            self.mock.ack(Signal.START, ('uav-1', 'uav-2', 'uav-3'), now)
            self.mock.collab.deliver(now)
            self.assign('drone1', 'seed7-door-001')
        if self.attempt:
            # The checked demo route is still available. Refresh it without offering new work.
            self.mock.collab.schedule((), self.verification_routes(now), (), now)
        if not self.accepted:
            self.pubs[self.goal['drone']].publish(String(data=json.dumps(self.goal)))

    def on_status(self, msg):
        event = json.loads(msg.data)
        if self.goal is None or event['assignment_id'] != self.goal['assignment_id'] or event['drone'] != self.goal['drone']:
            return
        self.get_logger().info(msg.data)
        now = self.seconds()
        if event['status'] == 'ACCEPTED' and not self.accepted:
            self.accepted = True
            if self.attempt:
                # Actual flight acceptance starts the normal scheduler attempt.
                self.mock.report(self.attempt, ReportKind.ACCEPTED, now)
                self.mock.report(self.attempt, ReportKind.APPLIED, now)
                self.mock.collab.deliver(now, budget=0)
        elif event['status'] == 'ARRIVED' and self.accepted:
            if self.goal['drone'] == 'drone1':
                if self.single:
                    self.done = True
                    return
                self.get_logger().warning('MOCK SIGHTING from drone1; no detector or target truth used')
                seen = Sighting('seed7-candidate', self.mock.observation('mock-seed7-first', 'uav-1', now),
                                'room11-near', 'room11-door')
                self.mock.send(MessageKind.FINDING, 'uav-1', seen, now)
                self.mock.collab.deliver(now)
                # Explicit mock fleet, inspection capability, route feasibility and costs.
                self.get_logger().warning('MOCK fleet health/capabilities/poses and checked-route costs')
                attempts = self.mock.collab.schedule(self.mock.fleet(now), self.verification_routes(now), (), now)
                if len(attempts) != 1:
                    raise RuntimeError(f'Expected one verification attempt: {self.mock.scheduler.summary()}')
                self.attempt = attempts[0]
                execution = self.mock.scheduler.ledger[self.mock.scheduler.find_attempt(self.attempt)]
                chosen = execution.proposal.key.uav
                if chosen != 'uav-2':
                    raise RuntimeError(f'Unexpected verifier {chosen}; no checked route provided')
                self.get_logger().info(f'VERIFIER {chosen} mapped to drone2; reporter excluded by scheduler')
                self.assign('drone2', self.attempt)
            else:
                self.get_logger().warning('MOCK SECOND-VIEW CONFIRMATION after live drone2 arrival')
                view = SecondView('seed7-candidate', VERIFY_TASK, self.attempt,
                                  'room11-door', Verdict.CONFIRMED,
                                  self.mock.observation('mock-seed7-second', 'uav-2', now))
                self.mock.send(MessageKind.FINDING, 'uav-2', view, now)
                self.mock.report(self.attempt, ReportKind.SUCCEEDED, now, quiescent=True)
                results = self.mock.collab.deliver(now, budget=3)
                candidate = self.mock.collab.candidates['seed7-candidate']
                if candidate.status != 'confirmed':
                    raise RuntimeError(f'Candidate did not verify: {candidate.status}. Delivery results: {results}')
                self.get_logger().info('LIVE HANDOFF COMPLETE; candidate confirmed through collaboration/kernel')
                self.done = True
        for entry in self.mock.scheduler.events[self.event_index:]:
            self.get_logger().info('COLLAB ' + json.dumps(entry, default=str))
        self.event_index = len(self.mock.scheduler.events)


def main():
    rclpy.init()
    node = Handoff()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=1.)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
