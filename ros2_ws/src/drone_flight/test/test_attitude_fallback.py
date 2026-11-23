"""A diverged SLAM attitude is replaced by PX4's heading, level."""

import math

from drone_flight.slam_pose_math import level_quaternion_from_px4_heading, MAX_TILT_DEG, tilt_deg
import numpy as np
from scipy.spatial.transform import Rotation


def test_tilt_of_upside_down_and_level_poses():
    assert tilt_deg(Rotation.from_euler('x', -146, degrees=True).as_matrix()) > MAX_TILT_DEG
    assert tilt_deg(Rotation.from_euler('xyz', [5, -10, 80], degrees=True).as_matrix()) < 15


def test_px4_heading_becomes_the_same_direction_in_the_enu_map():
    for heading, yaw in ((0.0, math.pi / 2), (math.pi / 2, 0.0), (math.pi, -math.pi / 2)):
        q = level_quaternion_from_px4_heading(heading)
        r = Rotation.from_quat(q)
        assert abs(math.remainder(r.as_euler('xyz')[2] - yaw, 2 * math.pi)) < 1e-9
        assert tilt_deg(r.as_matrix()) < 1e-6
        assert np.isclose(np.linalg.norm(q), 1.0)
