import math
import threading
import unittest

from drone_flight.flight_publisher import (
    body_to_map, drone_number, DroneFlight, give_way_radius, peer_in_the_way,
    peer_obstacle_points, PEER_STOP_RADIUS_M, PEER_YIELD_MAX_S, PEER_YIELD_RADIUS_M)
from nav_msgs.msg import Odometry
import numpy as np
from visualization_msgs.msg import MarkerArray


class HelperTests(unittest.TestCase):
    def test_drone_numbers(self):
        self.assertEqual(drone_number('drone2/base_link'), 2)
        self.assertEqual(drone_number('/mission_planner/drone3/slam_pose'), 3)
        self.assertIsNone(drone_number('base_link'))

    def test_peer_points_surround_the_teammate(self):
        pts = peer_obstacle_points([(1.0, 2.0, 1.5)])
        self.assertEqual(pts.shape, (11, 3))
        np.testing.assert_allclose(pts.mean(axis=0), [1.0, 2.0, 1.5], atol=1e-5)
        self.assertEqual(peer_obstacle_points([]).shape, (0, 3))

    def test_higher_number_gives_way_first(self):
        self.assertEqual(give_way_radius(2, 1), PEER_YIELD_RADIUS_M)
        self.assertEqual(give_way_radius(1, 2), PEER_STOP_RADIUS_M)
        self.assertEqual(give_way_radius(None, 2), PEER_STOP_RADIUS_M)

    def test_in_the_way_only_when_closing(self):
        # tb_mission_4: drone1 at (2.67,-5.60) heading -x, drone2 at (1.89,-5.96) heading +x.
        own, peer = (1.89, -5.96, 1.2), (2.67, -5.60, 1.2)
        self.assertTrue(peer_in_the_way(own, (1.0, 0.0, 0.0), peer, PEER_YIELD_RADIUS_M))
        self.assertFalse(peer_in_the_way(own, (-1.0, 0.0, 0.0), peer, PEER_YIELD_RADIUS_M))
        far = (4.0, -5.96, 1.2)
        self.assertFalse(peer_in_the_way(own, (1.0, 0.0, 0.0), far, PEER_YIELD_RADIUS_M))
        self.assertFalse(peer_in_the_way(own, (0.0, 0.0, 0.0), peer, PEER_YIELD_RADIUS_M))

    def test_body_to_map_matches_the_setpoint_rotation(self):
        np.testing.assert_allclose(body_to_map((1.0, 0.0, 0.2), math.pi / 2), [0.0, 1.0, 0.2],
                                   atol=1e-9)


class Clock:
    def __init__(self):
        self.ns = 100_000_000_000

    def now(self):
        ns = self.ns
        return type('Now', (), {'nanoseconds': ns})()


def odometry(x, y, z, frame='map'):
    msg = Odometry()
    msg.header.frame_id = frame
    msg.pose.pose.position.x, msg.pose.pose.position.y, msg.pose.pose.position.z = x, y, z
    return msg


class NodeTests(unittest.TestCase):
    def setUp(self):
        f = DroneFlight.__new__(DroneFlight)
        f.r_max = 2.0
        f.map_frame = 'map'
        f.peer_lock = threading.Lock()
        f.peer_poses = {}
        f.yield_since = None
        f.own_number = 2
        self.clock = Clock()
        f.get_clock = lambda: self.clock
        f.get_logger = lambda: type('L', (), {'info': lambda *a, **k: None})()
        self.f = f

    def test_teammate_becomes_an_obstacle_in_the_histogram(self):
        empty = self.f.create_histogram(MarkerArray(), 0.0, 0.0, 1.5, 0.0)
        with_peer = self.f.create_histogram(MarkerArray(), 0.0, 0.0, 1.5, 0.0,
                                            peer_obstacle_points([(1.0, 0.0, 1.5)]))
        self.assertEqual(float(empty.sum()), 0.0)
        ahead = float(with_peer[0, :].sum() + with_peer[-1, :].sum())
        self.assertGreater(ahead, 0.0)
        self.assertEqual(float(with_peer[45, :].sum()), 0.0)  # behind is free

    def test_stale_or_foreign_frame_teammates_are_ignored(self):
        self.f.peer_callback('/mission_planner/drone1/slam_pose', odometry(1.0, 0.0, 1.5))
        self.f.peer_callback('/mission_planner/drone3/slam_pose',
                             odometry(5.0, 0.0, 1.5, frame='odom'))
        self.assertEqual(self.f.fresh_peers(), [(1, (1.0, 0.0, 1.5))])
        self.clock.ns += 2_000_000_000
        self.assertEqual(self.f.fresh_peers(), [])

    def test_gives_way_then_stops_waiting(self):
        self.f.peer_callback('/mission_planner/drone1/slam_pose', odometry(1.2, 0.0, 1.5))
        self.assertTrue(self.f.must_give_way((0.0, 0.0, 1.5), (1.0, 0.0, 0.0)))
        # Moving away: go.
        self.assertFalse(self.f.must_give_way((0.0, 0.0, 1.5), (-1.0, 0.0, 0.0)))
        self.assertTrue(self.f.must_give_way((0.0, 0.0, 1.5), (1.0, 0.0, 0.0)))
        self.clock.ns += int((PEER_YIELD_MAX_S + 0.1) * 1e9)
        self.f.peer_callback('/mission_planner/drone1/slam_pose', odometry(1.2, 0.0, 1.5))
        # Waited long enough.
        self.assertFalse(self.f.must_give_way((0.0, 0.0, 1.5), (1.0, 0.0, 0.0)))

    def test_lower_number_keeps_going_at_yield_distance(self):
        self.f.own_number = 1
        self.f.peer_callback('/mission_planner/drone2/slam_pose', odometry(1.2, 0.0, 1.5))
        self.assertFalse(self.f.must_give_way((0.0, 0.0, 1.5), (1.0, 0.0, 0.0)))


if __name__ == '__main__':
    unittest.main()
