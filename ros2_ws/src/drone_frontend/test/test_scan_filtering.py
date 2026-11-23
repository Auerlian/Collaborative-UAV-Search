"""Self-hits leave keyframe scans; scans between keyframes go to the map on a period."""

from drone_frontend.keyframe_processor import in_range, map_scan_due
import numpy as np


def test_points_on_the_airframe_and_invalid_returns_are_dropped():
    points = np.array([[0.2, 0.1, -0.1],      # x500 arm, 0.25 m from the lidar
                       [0.0, 0.0, -0.45],     # leg
                       [3.0, 0.0, 0.0],       # wall
                       [np.inf, 0.0, 0.0],    # no return
                       [np.nan, 1.0, 0.0],
                       [50.0, 0.0, 0.0]])     # beyond max range
    kept = in_range(points, 0.5, 40.0)
    assert kept.tolist() == [[3.0, 0.0, 0.0]]


def test_map_scans_follow_the_period():
    assert map_scan_due(10.0, None, 0.5)
    assert not map_scan_due(10.3, 10.0, 0.5)
    assert map_scan_due(10.5, 10.0, 0.5)
    assert map_scan_due(2.0, 10.0, 0.5)       # sim clock restarted
    assert not map_scan_due(10.0, None, 0.0)  # turned off
