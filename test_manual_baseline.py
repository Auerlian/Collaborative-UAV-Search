"""Checks of the manual baseline's keyboard control and scoring, without ROS: python3 -m pytest test_manual_baseline.py"""
import math
from pathlib import Path

import numpy as np
import pytest

import manual_pilot as mp
from manual_baseline import ScoreKeeper
from target_map import TARGET_HEIGHT_M, camera_from_sdf

CAMERA = camera_from_sdf(Path(__file__).resolve().parent / 'drones' / 'drone_1.sdf')


# ----- keyboard to PX4 velocity -----
@pytest.mark.parametrize('keys, heading, expected', [
    ({'w'}, 0.0, (0.5, 0.0)),                 # facing north, forward is north
    ({'w'}, math.pi / 2, (0.0, 0.5)),         # facing east, forward is east
    ({'d'}, 0.0, (0.0, 0.5)),                 # facing north, right is east
    ({'a'}, math.pi / 2, (0.5, 0.0)),         # facing east, left is north
    ({'s'}, 0.0, (-0.5, 0.0)),
    ({'w', 's'}, 0.0, (0.0, 0.0)),
])
def test_moves_relative_to_heading(keys, heading, expected):
    north, east, _, _ = mp.command(keys, heading, 1.0)
    assert (north, east) == pytest.approx(expected, abs=1e-9)


def test_diagonal_is_no_faster():
    north, east, _, _ = mp.command({'w', 'd'}, 0.3, 1.0)
    assert math.hypot(north, east) == pytest.approx(mp.SPEED_MPS)


def test_vertical_and_turn_signs():
    assert mp.command({'r'}, 0.0, 1.0)[2] < 0          # NED: up is negative down
    assert mp.command({'f'}, 0.0, 1.0)[2] > 0
    assert mp.command({'q'}, 0.0, 1.0)[3] < 0          # turn left: anticlockwise from above, negative in NED
    assert mp.command({'e'}, 0.0, 1.0)[3] > 0


def test_height_limits():
    assert mp.command({'r'}, 0.0, mp.MAX_ALTITUDE_M)[2] == 0
    assert mp.command({'f'}, 0.0, mp.MIN_ALTITUDE_M)[2] == 0
    assert mp.command({'f'}, 0.0, None)[2] > 0           # no height yet: not limited


def test_nothing_held_is_hover():
    assert mp.command(set(), 1.0, 1.0) == (0.0, 0.0, 0.0, 0.0)


def test_heading_from_quaternion():
    for yaw in (0.0, 0.7, -2.0, math.pi / 2):
        q = [math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)]
        assert mp.yaw_ned(q) == pytest.approx(yaw)


# ----- scoring -----
def box_for(pose, target_xy):
    """The detector box a target standing at target_xy makes from a level pose (x, y, z, yaw): TargetMap in reverse."""
    k = np.asarray(CAMERA['K']).reshape(3, 3)
    fx, cx, cy = k[0, 0], k[0, 2], k[1, 2]
    mount = CAMERA['mount_xyz_rpy']
    x, y, z, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    rot = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
    origin = np.array([x, y, z]) + rot @ np.asarray(mount[:3])
    d = rot.T @ (np.array([target_xy[0], target_xy[1], 0.0]) - origin)
    cp, sp = math.cos(mount[4]), math.sin(mount[4])
    r = np.array([cp * d[0] - sp * d[2], d[1], sp * d[0] + cp * d[2]])
    u, v = cx - fx * r[1] / r[0], cy - fx * r[2] / r[0]
    tall = fx * TARGET_HEIGHT_M / math.dist(origin, (target_xy[0], target_xy[1], TARGET_HEIGHT_M / 2))
    return {'x1': u - 8, 'x2': u + 8, 'y1': v - tall, 'y2': v, 'confidence': 0.9}


def make_keeper(time_limit=600.0):
    return ScoreKeeper(CAMERA, [{'name': 'target_0', 'xy': [3.0, 0.0]}], 1, time_limit)


def fly(keeper, t, x, y, yaw=0.0, z=1.15):
    keeper.on_pose(t, x, y, z, yaw)
    keeper.on_tilt(2.0)
    keeper.tick(t, 1000.0 + 2 * t)                       # the simulation runs at half real time


def test_box_projection_round_trips():
    keeper = make_keeper()
    pose = (0.0, 0.0, 1.15, 0.0)
    box = box_for(pose, (3.0, 0.4))
    point = keeper.targets.floor_point(pose, (box['x1'] + box['x2']) / 2, box['y2'], 640, 480)
    assert point == pytest.approx([3.0, 0.4], abs=1e-6)


def test_confirms_with_the_mission_rule_and_times_from_takeoff():
    keeper = make_keeper()
    fly(keeper, 10.0, 0.0, 0.0, z=0.3)                   # on the ground: the clock has not started
    assert keeper.takeoff_t is None
    fly(keeper, 12.0, 0.0, 0.0)
    assert keeper.takeoff_t == 12.0
    # Three sightings from one place are not enough: the mission needs two viewpoints 1 m apart.
    for t in (20.0, 20.5, 21.0):
        fly(keeper, t, 0.0, 0.0)
        keeper.on_detections(t, [box_for((0.0, 0.0, 1.15, 0.0), (3.0, 0.0))], 640, 480)
    assert keeper.targets.summary()['found_count'] == 0
    fly(keeper, 30.0, 0.0, 1.5, yaw=-0.46)
    keeper.on_detections(30.0, [box_for((0.0, 1.5, 1.15, -0.46), (3.0, 0.0))], 640, 480)
    fly(keeper, 30.2, 0.0, 1.5, yaw=-0.46)
    record = keeper.record(30.2, 1060.4)
    assert keeper.outcome == 'all found'
    assert record['time_to_all_s'] == pytest.approx(18.0)            # confirmed at t = 30, took off at 12
    assert record['matched_count'] == 1 and record['false_confirmations'] == 0
    assert record['found'][0]['t_from_takeoff'] == pytest.approx(18.0)
    assert record['real_time_factor'] == pytest.approx(0.5, abs=0.01)
    assert record['path_m'] == pytest.approx(1.5, abs=0.01)


def test_boxes_the_wrong_size_do_not_count():
    keeper = ScoreKeeper(CAMERA, [], 1, 600.0)
    fly(keeper, 1.0, 0.0, 0.0)
    for t, y, yaw in ((2.0, 0.0, 0.0), (2.5, 0.0, 0.0), (3.0, 1.5, -0.46), (3.5, 1.5, -0.46)):
        fly(keeper, t, 0.0, y, yaw)
        box = box_for((0.0, y, 1.15, yaw), (3.0, 0.0))
        box['y1'] = box['y2'] - 4 * (box['y2'] - box['y1'])      # four times too tall for the target at that range
        keeper.on_detections(t, [box], 640, 480)
    assert keeper.targets.summary()['found_count'] == 0 and keeper.targets.summary()['candidates'] == 0


def test_crash_ends_the_run():
    keeper = make_keeper()
    fly(keeper, 1.0, 0.0, 0.0)
    for t in (2.0, 2.5, 3.2):
        keeper.on_pose(t, 0.0, 0.0, 1.0, 0.0)
        keeper.on_tilt(80.0)
        keeper.tick(t, t)
    assert keeper.outcome == 'crashed' and 'tipped over' in keeper.crash
    keeper.on_detections(4.0, [box_for((0.0, 0.0, 1.15, 0.0), (3.0, 0.0))], 640, 480)
    assert keeper.targets.summary()['candidates'] == 0   # nothing counts after the end


def test_time_limit_and_pilot_status_hides_truth():
    keeper = make_keeper(time_limit=60.0)
    fly(keeper, 5.0, 0.0, 0.0)
    fly(keeper, 64.0, 0.0, 0.0)
    assert keeper.outcome is None
    fly(keeper, 65.0, 0.0, 0.0)
    assert keeper.outcome == 'time limit'
    status = keeper.status(70.0)
    assert status['t'] == 60.0 and status['found'] == 0 and status['total'] == 1
    assert 'xy' not in str(status) and 'target_0' not in str(status)


def test_sim_speed():
    assert mp.sim_speed([(100.0, 10.0)]) is None
    assert mp.sim_speed([(100.0, 10.0), (110.0, 12.0)]) == pytest.approx(0.2)
