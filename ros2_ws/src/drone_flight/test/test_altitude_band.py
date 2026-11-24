import math
import threading
import unittest

from drone_flight.flight_publisher import DroneFlight, pitch_allowed
import numpy as np

PITCHES = np.radians([37.0, 9.0, 1.0, -3.0, -35.0])


def blocked_level_histogram():
    """Block every direction except steep up (row 0) and steep down (last row), as by a wall."""
    bins = np.ones((90, 22), dtype=np.float32)
    bins[:, :4] = 0.0
    bins[:, -4:] = 0.0
    return bins


class PitchAllowedTests(unittest.TestCase):
    def test_free_inside_the_band(self):
        self.assertTrue(pitch_allowed(PITCHES, 1.15, 1.15).all())
        self.assertTrue(pitch_allowed(PITCHES, 1.07, 1.15).all())

    def test_climb_or_level_only_below_the_band(self):
        np.testing.assert_array_equal(pitch_allowed(PITCHES, 1.0, 1.15),
                                      [True, True, True, False, False])

    def test_descend_or_level_only_above_the_band(self):
        np.testing.assert_array_equal(pitch_allowed(PITCHES, 1.27, 1.15),
                                      [False, False, False, True, True])

    def test_never_climbs_into_the_ceiling_lamps(self):
        # Gazebo deploy 2026-11-24: rotors 0.30 m above the reported height struck lamps (bottom 1.55 m).
        np.testing.assert_array_equal(pitch_allowed(PITCHES, 1.21, 1.15),   # band 1.25, capped
                                      [False, False, False, True, True])

    def test_never_below_the_minimum_flight_altitude(self):
        # A low goal still may not pull the drone under 0.8 m.
        np.testing.assert_array_equal(pitch_allowed(PITCHES, 0.7, 0.5),
                                      [True, True, True, False, False])

    def test_no_altitude_means_no_restriction(self):
        self.assertTrue(pitch_allowed(PITCHES, None, 1.5).all())


class SelectionTests(unittest.TestCase):
    def setUp(self):
        self.flight = DroneFlight.__new__(DroneFlight)
        self.flight.r_max = 2.0
        self.flight.mutex = threading.Lock()

    def test_low_drone_takes_the_climbing_window_not_the_diving_one(self):
        goal = np.array([2.0, 0.0, 0.4])           # ahead and a little up: 1.1 m flying to 1.5 m
        dive = math.radians(-35)
        pre = np.array([math.cos(dive), 0.0, math.sin(dive)])  # was diving
        direction, speed = self.flight.select_best_direction(blocked_level_histogram(), goal, pre,
                                                             altitude=1.1, target_z=1.5)
        self.assertGreater(speed, 0.0)
        self.assertGreater(direction[2], 0.0)

    def test_without_the_band_the_previous_dive_wins(self):
        goal = np.array([2.0, 0.0, 0.0])
        pre = np.array([math.cos(math.radians(-35)), 0.0, math.sin(math.radians(-35))])
        direction, _ = self.flight.select_best_direction(blocked_level_histogram(), goal, pre)
        self.assertLess(direction[2], 0.0)

    def test_high_drone_with_only_climbing_windows_stops(self):
        bins = np.ones((90, 22), dtype=np.float32)
        bins[:, :4] = 0.0                          # only steep-up windows are free
        direction, speed = self.flight.select_best_direction(bins, np.array([2.0, 0.0, 0.0]),
                                                             np.array([1.0, 0.0, 0.0]),
                                                             altitude=1.9, target_z=1.5)
        self.assertEqual(speed, 0.0)
        np.testing.assert_array_equal(direction, np.zeros(3, dtype=np.float32))


if __name__ == '__main__':
    unittest.main()
