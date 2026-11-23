"""Keyframe height comes from the floor in the scan, and implausible floors are skipped."""

import numpy as np
from scipy.spatial.transform import Rotation

from slam_backend.backend_node import floor_height, floor_prior


def floor_scan(height, tilt_deg=0.0, seed=0):
    rng = np.random.default_rng(seed)
    floor = np.column_stack([rng.uniform(-6, 6, 400), rng.uniform(-6, 6, 400),
                             np.full(400, -height)])
    walls = np.column_stack([np.full(200, 4.5), rng.uniform(-4, 4, 200),
                             rng.uniform(-height, 1.5, 200)])
    level = np.vstack([floor, walls])
    rotation = Rotation.from_euler('xy', [tilt_deg, -tilt_deg / 2], degrees=True).as_matrix()
    return level @ rotation, rotation       # points as the tilted drone sees them


def test_height_above_the_floor_is_measured_through_tilt():
    points, rotation = floor_scan(1.4, tilt_deg=6.0)
    assert abs(floor_height(points, rotation) - 1.4) < 0.03


def test_floor_is_seen_from_the_ground_but_not_without_a_floor():
    points, rotation = floor_scan(0.1)      # landed: sets the floor reference from the spawn pose
    assert abs(floor_height(points, rotation) - 0.1) < 0.03
    walls_only = floor_scan(1.4)[0]
    walls_only = walls_only[(walls_only[:, 0] > 4.0) & (walls_only[:, 2] > -1.35)]   # no floor
    assert floor_height(walls_only, np.eye(3)) is None


def test_floor_prior_is_gated_against_the_odometry_guess():
    assert floor_prior(1.6, 0.1, 1.4) == 1.5
    assert floor_prior(1.6, 0.1, 0.7) is None   # a table top 0.7 m under the drone
    assert floor_prior(1.6, None, 1.4) is None


def test_the_floor_is_found_when_walls_below_the_drone_outnumber_it():
    # Gazebo deploy 2026-11-23: hovering 1.4 m up in a small room, the walls below the drone had
    # more points than the floor, and the largest plane (a wall) was taken as no floor at all.
    rng = np.random.default_rng(3)
    floor = np.column_stack([rng.uniform(-1.5, 1.5, 120), rng.uniform(-1.5, 1.5, 120),
                             np.full(120, -1.4)])
    walls = [np.column_stack([np.full(300, x), rng.uniform(-2, 2, 300),
                              rng.uniform(-1.4, 1.0, 300)]) for x in (1.6, -1.6)]
    assert abs(floor_height(np.vstack([floor, *walls]), np.eye(3)) - 1.4) < 0.03
