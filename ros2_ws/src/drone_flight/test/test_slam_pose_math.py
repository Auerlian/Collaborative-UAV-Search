import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from drone_flight.slam_pose_math import (corrected_pose, map_xy_from_px4_ned,
                                          map_z_from_px4_ned, transform_matrix)


def test_corrected_pose_composes_map_odom_with_odom_base():
    map_to_odom = transform_matrix([2, 3, 0], Rotation.from_euler('z', np.pi / 2).as_quat())
    odom_to_base = transform_matrix([1, 0, 0], [0, 0, 0, 1])
    result = corrected_pose(map_to_odom, odom_to_base)
    assert np.allclose(result[:3, 3], [2, 4, 0])
    assert np.allclose(result[:3, :3], map_to_odom[:3, :3])


def test_invalid_pose_inputs_are_rejected():
    with pytest.raises(ValueError):
        transform_matrix([0, 0], [0, 0, 0, 1])
    with pytest.raises(ValueError):
        transform_matrix([0, 0, 0], [0, 0, 0, 0])
    with pytest.raises(ValueError):
        corrected_pose(np.eye(3), np.eye(4))


def test_px4_ned_down_coordinate_becomes_map_up_coordinate():
    assert map_z_from_px4_ned(0.08, -1.25) == pytest.approx(1.33)
    assert map_z_from_px4_ned(0.08, 0.0) == pytest.approx(0.08)
    with pytest.raises(ValueError):
        map_z_from_px4_ned(0.0, float('nan'))


def test_px4_ned_horizontal_axes_align_to_generated_enu_map():
    # A vehicle starts at (2.1, 2.6) and moves 0.4 m north and 0.1 m west.
    # NED x is north; NED y is east (negative for west).
    assert map_xy_from_px4_ned(2.1, 2.6, 0.4, -0.1) == pytest.approx((2.0, 3.0))
    with pytest.raises(ValueError):
        map_xy_from_px4_ned(0.0, 0.0, 0.0, float('nan'))
