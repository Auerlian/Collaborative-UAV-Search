"""Scans between keyframes are placed with the robot's latest map -> odom correction."""

import numpy as np

from slam_backend.backend_node import map_scan_pose


def test_no_pose_before_the_first_keyframe():
    assert map_scan_pose(None, np.eye(4)) is None


def test_scan_pose_composes_correction_and_odometry():
    correction = np.eye(4)
    correction[:3, 3] = [20.0, 0.0, 0.0]                 # drone2 spawns 20 m along x
    correction[:3, :3] = [[0, -1, 0], [1, 0, 0], [0, 0, 1]]  # its odom frame turned 90 degrees
    odom = np.eye(4)
    odom[:3, 3] = [1.0, 0.0, 1.5]
    pose = map_scan_pose(correction, odom)
    assert np.allclose(pose[:3, 3], [20.0, 1.0, 1.5])
