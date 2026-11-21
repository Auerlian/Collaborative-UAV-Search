import unittest

import numpy as np
from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry
from visualization_msgs.msg import Marker, MarkerArray

from drone_flight.flight_publisher import DroneFlight, pose_components


class NavigationMathTests(unittest.TestCase):
    def setUp(self):
        self.flight = DroneFlight.__new__(DroneFlight)
        self.flight.r_max = 2.0

    def test_map_goal_is_rotated_into_body_frame(self):
        goal = self.flight.get_target_pos(0.0, 4.0, 3.0, 2.0, 1.0, 1.0, 0.5)
        np.testing.assert_allclose(goal, [3.0, 2.0, 1.5], atol=1e-6)

        rotated = self.flight.get_target_pos(np.pi / 2, 2.0, 0.0, 0.0, 0.0, 0.0, 0.0)
        np.testing.assert_allclose(rotated, [0.0, -2.0, 0.0], atol=1e-6)

    def test_navigation_pose_requires_expected_fused_map_frames_and_valid_quaternion(self):
        msg = Odometry()
        msg.header.frame_id = 'map'
        msg.child_frame_id = 'drone2/base_link'
        msg.pose.pose.position.x = 1.0
        msg.pose.pose.position.y = 2.0
        msg.pose.pose.position.z = 1.5
        msg.pose.pose.orientation.w = 1.0
        self.assertEqual(pose_components(msg, 'map', 'drone2/base_link'),
                         (1.0, 0.0, 0.0, 0.0, 1.0, 2.0, 1.5))
        self.assertIsNone(pose_components(msg, 'map', 'drone1/base_link'))
        msg.pose.pose.orientation.w = 0.0
        self.assertIsNone(pose_components(msg, 'map', 'drone2/base_link'))

    def test_empty_map_produces_no_obstacle_cost(self):
        bins = self.flight.create_histogram(MarkerArray(), 0.0, 0.0, 0.0, 0.0)
        self.assertEqual(bins.shape, (90, 22))
        self.assertEqual(float(bins.sum()), 0.0)

    def test_navigation_requires_a_nonempty_occupied_cell_snapshot(self):
        self.assertFalse(self.flight.has_usable_obstacle_map(None))
        self.assertFalse(self.flight.has_usable_obstacle_map(MarkerArray()))
        empty = Marker()
        empty.ns = 'map'
        self.assertFalse(self.flight.has_usable_obstacle_map(MarkerArray(markers=[empty])))
        occupied = Marker()
        occupied.ns = 'map'
        occupied.points = [Point(x=1.0, y=0.0, z=0.0)]
        self.assertTrue(self.flight.has_usable_obstacle_map(MarkerArray(markers=[occupied])))

    def test_obstacle_points_add_cost_and_closing_direction_is_selected(self):
        marker = Marker()
        marker.ns = 'map'
        marker.points = [Point(x=1.0, y=0.0, z=0.0)]
        bins = self.flight.create_histogram(MarkerArray(markers=[marker]), 0.0, 0.0, 0.0, 0.0)
        self.assertGreater(float(bins.sum()), 0.0)

        direction, speed = self.flight.select_best_direction(
            np.zeros((90, 22), dtype=np.float32), np.array([2.0, 0.0, 0.0]),
            np.array([1.0, 0.0, 0.0]),
        )
        self.assertAlmostEqual(float(np.linalg.norm(direction)), 1.0, places=5)
        self.assertGreater(direction[0], 0.9)
        self.assertGreater(speed, 0.0)

    def test_fully_blocked_histogram_returns_a_stop_command(self):
        direction, speed = self.flight.select_best_direction(
            np.ones((90, 22), dtype=np.float32), np.array([1.0, 0.0, 0.0]),
            np.array([1.0, 0.0, 0.0]),
        )
        np.testing.assert_array_equal(direction, np.zeros(3, dtype=np.float32))
        self.assertEqual(speed, 0.0)


if __name__ == '__main__':
    unittest.main()
