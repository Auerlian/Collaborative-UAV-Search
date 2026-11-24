"""Direct legs hold the door's centre line, and a drone that tips over is disarmed."""

import math
import threading
from types import SimpleNamespace

from drone_flight.flight_publisher import DroneFlight, FORCE_DISARM, TIPPED_OVER_DEG
from drone_flight.guidance import line_carrot, square_yaw, tilt_from_px4_quaternion
import numpy as np
from scipy.spatial.transform import Rotation


def test_an_overshoot_is_steered_back_onto_the_line_before_going_on():
    # Gazebo deploy 2026-11-24: approach point (7.3, -5.07), far side (5.7, -5.07); the drone
    # overshot to y = -5.39, flew straight at the far side, into the wall end at y = -5.58.
    start, target = (7.3, -5.07, 1.5), (5.7, -5.07, 1.5)
    carrot = line_carrot(start, target, (7.07, -5.21, 1.5))   # 0.14 m off: drone3's strike
    assert abs(carrot[1] + 5.07) < 1e-9 and abs(carrot[0] - 7.07) < 1e-9   # back to the line
    carrot = line_carrot(start, target, (7.0, -5.11, 1.5))     # near the line: go on along it
    assert abs(carrot[1] + 5.07) < 1e-9 and abs(carrot[0] - 6.6) < 1e-9
    assert np.allclose(line_carrot(start, target, (5.8, -5.07, 1.5)), target)   # not past it
    assert np.allclose(line_carrot(target, target, (5.0, -5.0, 1.5)), target)


def test_tilt_from_the_px4_attitude():
    for roll, pitch, expected in ((0, 0, 0), (10, 0, 10), (0, -30, 30), (90, 0, 90),
                                  (180, 0, 180)):
        x, y, z, w = Rotation.from_euler('ZYX', [1.0, pitch, roll], degrees=True).as_quat()
        assert abs(tilt_from_px4_quaternion([w, x, y, z]) - expected) < 1e-6


def test_a_drone_that_stays_tipped_over_is_disarmed_once(monkeypatch):
    sent, logged, clock = [], [], [100.0]
    node = SimpleNamespace(crashed=None, _tipped_since=None,
                           publish_vehicle_command=lambda c, p1, p2: sent.append((c, p1, p2)),
                           get_logger=lambda: SimpleNamespace(error=logged.append))
    monkeypatch.setattr('drone_flight.flight_publisher.time.monotonic', lambda: clock[0])
    x, y, z, w = Rotation.from_euler('x', TIPPED_OVER_DEG + 15, degrees=True).as_quat()
    tipped = SimpleNamespace(q=[w, x, y, z])
    level = SimpleNamespace(q=[1.0, 0.0, 0.0, 0.0])
    DroneFlight.vehicle_attitude_callback(node, tipped)
    clock[0] += 0.3
    DroneFlight.vehicle_attitude_callback(node, level)     # a gust, not a crash
    DroneFlight.vehicle_attitude_callback(node, tipped)
    clock[0] += 0.3
    DroneFlight.vehicle_attitude_callback(node, tipped)
    assert node.crashed is None and not sent
    clock[0] += 0.3
    DroneFlight.vehicle_attitude_callback(node, tipped)
    assert node.crashed and 'tipped over' in logged[0]
    assert sent and all(p1 == 0.0 and p2 == FORCE_DISARM for _, p1, p2 in sent)
    count = len(sent)
    DroneFlight.vehicle_attitude_callback(node, tipped)
    assert len(sent) == count                                  # once


def test_the_drone_turns_square_to_the_door_by_the_shortest_way():
    west = np.pi
    assert abs(abs(square_yaw(np.radians(170), west)) - np.pi) < 1e-9
    assert abs(square_yaw(np.radians(100), west) - np.pi / 2) < 1e-9
    assert abs(square_yaw(np.radians(-40), west) - 0.0) < 1e-9
    assert abs(square_yaw(np.radians(-50), west) + np.pi / 2) < 1e-9


def test_teammates_too_close_are_backed_away_from_by_the_lower_priority_drone():
    from drone_flight.flight_publisher import separation_velocity, SEPARATION_SPEED
    # Gazebo deploy 2026-11-24: drone1 (4.3, -5.28) and drone3 (4.68, -5.40), both at 1.5 m.
    d1, d3 = (4.3, -5.28, 1.5), (4.68, -5.40, 1.5)
    away3 = separation_velocity(d3, 3, [(1, d1)])
    assert away3 is not None and away3[0] > 0                      # drone3 backs off, east
    assert abs(np.hypot(*away3) - SEPARATION_SPEED) < 1e-9
    assert separation_velocity(d1, 1, [(3, d3)]) is not None       # 0.4 m: closer than hard limit
    # 1 m apart: the priority drone holds, the other backs off
    assert separation_velocity((4.3, -4.3, 1.5), 1, [(3, (4.3, -5.3, 1.5))]) is None
    assert separation_velocity((4.3, -4.3, 1.5), 3, [(1, (4.3, -5.3, 1.5))]) is not None
    assert separation_velocity(d3, 3, [(1, (4.3, -5.28, 0.05))]) is None   # a crashed drone below
    # on a door leg heading west, a teammate beside it: back out east, along the leg
    along = separation_velocity((5.0, -5.0, 1.5), 3, [(1, (5.0, -4.2, 1.5))], axis=(-1.0, 0.0))
    assert along[0] > 0 and abs(along[1]) < 1e-9


def test_a_crashed_teammate_on_the_floor_is_not_an_obstacle_in_the_air():
    from drone_flight.flight_publisher import DroneFlight
    node = SimpleNamespace(now_s=lambda: 10.0, peer_poses={
        '/mission_planner/drone2/slam_pose': (9.8, (1.0, 0.0, 0.16)),     # wreck on the floor
        '/mission_planner/drone3/slam_pose': (9.8, (2.0, 0.0, 1.2))})     # flying
    assert [n for n, _ in DroneFlight.fresh_peers(node, 1.15)] == [3]
    assert sorted(n for n, _ in DroneFlight.fresh_peers(node)) == [2, 3]


def test_above_the_ceiling_the_drone_always_descends():
    from drone_flight.flight_publisher import ceiling_capped, MAX_CLIMB_ALTITUDE_M
    from drone_flight.flight_publisher import takeoff_climb_speed
    assert np.allclose(ceiling_capped((0.3, 0.0, 0.0), 1.1), (0.3, 0.0, 0.0))   # below: as it is
    level = ceiling_capped((0.3, 0.0, 0.0), 1.42)                               # drone3 at 1.42 m
    assert level[0] == 0.3 and level[2] < -0.2
    assert ceiling_capped((0.0, 0.0, 0.5), MAX_CLIMB_ALTITUDE_M + 0.01)[2] < 0  # a climb reversed
    assert takeoff_climb_speed(0.2, 1.15) == 1.0 and takeoff_climb_speed(1.05, 1.15) == 0.2


def test_lower_numbers_have_right_of_way_and_waiting_is_not_blocked():
    from drone_flight.flight_publisher import teammate_near, yields_to_me
    assert yields_to_me(1, 3) and not yields_to_me(3, 1) and not yields_to_me(None, 2)
    assert teammate_near((0.0, 0.0, 1.1), [(1, (1.5, 0.5, 1.1))])
    assert not teammate_near((0.0, 0.0, 1.1), [(1, (2.5, 0.0, 1.1))])


def test_backing_away_never_drives_into_a_wall_and_lamps_are_left_to_height_rules():
    from drone_flight.flight_publisher import separation_velocity
    # drone2 at (-8.3, -7.0) backed away from drone1 into the corner by a wall at y = -7.5
    wall = np.array([[x, -7.5, z] for x in np.arange(-9.0, -7.0, 0.1) for z in (1.0, 1.2)])
    d1, d2 = (-7.9, -6.4, 1.1), (-8.3, -7.0, 1.1)
    assert separation_velocity(d2, 2, [(1, d1)]) != (0.0, 0.0)              # free: it backs off
    # a wall behind: not back, but sideways along it, away from it and not towards drone1
    v = np.array(separation_velocity(d2, 2, [(1, d1)], obstacles=wall))
    assert np.linalg.norm(v) > 0.2 and v[1] >= 0.0 and abs(float(v @ (np.array(d1[:2]) - d2[:2]))) < 1e-6
    corner = np.vstack([wall, [[x, y, z] for x in (-8.9,) for y in np.arange(-7.5, -5.0, 0.1) for z in (1.0, 1.2)]])
    assert separation_velocity((-8.5, -7.1, 1.1), 2, [(1, (-8.0, -6.5, 1.1))], obstacles=corner) == (0.0, 0.0)
    lamp = np.array([[-8.6, -7.6, 1.55]])                                    # overhead: not a wall
    assert separation_velocity(d2, 2, [(1, d1)], obstacles=lamp) != (0.0, 0.0)


def test_poses_between_slam_updates_turn_with_px4_heading():
    from drone_flight.slam_pose_adapter import yaw_turned
    from scipy.spatial.transform import Rotation as R
    east = R.from_euler('z', 0.0).as_quat()                  # map yaw 0 (ENU: facing east)
    turned = yaw_turned(east, np.radians(-90.0))   # PX4 heading turned 90 deg anticlockwise
    assert abs(R.from_quat(turned).as_euler('zyx')[0] - np.pi / 2) < 1e-9   # facing north


def test_a_goals_speed_caps_the_commanded_speed():
    import threading
    from types import SimpleNamespace
    from drone_flight.flight_publisher import DroneFlight
    node = SimpleNamespace(setpoint_lock=threading.Lock(), max_speed=0.0, goal_max_speed=0.3)
    DroneFlight.set_command(node, np.array([1.0, 0.0, 0.0]), 1.0, 0.0)
    assert node.cmd_speed == 0.3                              # a door leg
    node.goal_max_speed = 1.2
    DroneFlight.set_command(node, np.array([1.0, 0.0, 0.0]), 1.0, 0.0)
    assert node.cmd_speed == 1.0                              # an open leg: as 3D-VFH asked


def test_px4_height_is_corrected_by_the_floor_the_lidar_sees():
    from drone_flight.slam_pose_adapter import BASE_LINK_HEIGHT_M, updated_height_bias
    # PX4 reads 1.17 m; the floor is 1.53 m under base_link: truly 1.29 m (as in the deploy)
    bias = 0.0
    for _ in range(30):
        bias = updated_height_bias(bias, 1.53 - BASE_LINK_HEIGHT_M, 1.17)
    assert abs(bias - 0.12) < 0.01
    # a table top 0.75 m below seen as the floor is ignored
    assert updated_height_bias(bias, 0.78 - BASE_LINK_HEIGHT_M, 1.17) == bias


def test_floor_readings_are_matched_to_px4_height_at_their_stamp_and_only_in_steady_flight():
    from drone_flight.slam_pose_adapter import px4_height_at
    climbing = [(100.0 + 0.1 * i, 1.0 + 0.02 * i) for i in range(30)]     # 0.2 m/s up
    assert px4_height_at(climbing, 101.0) is None                           # moving: skip
    steady = [(100.0 + 0.1 * i, 1.15) for i in range(30)]
    assert px4_height_at(steady, 101.02) == 1.15
    assert px4_height_at(steady, 110.0) is None                  # no sample near the stamp


def test_the_rangefinder_corrects_height_over_the_floor_and_ignores_furniture():
    from drone_flight.slam_pose_adapter import RANGE_GATE_M, RANGE_SENSOR_HEIGHT_M, RANGE_SMOOTHING
    from drone_flight.slam_pose_adapter import updated_height_bias

    def step(bias, r, raw):
        return updated_height_bias(bias, r - RANGE_SENSOR_HEIGHT_M, raw, RANGE_SMOOTHING,
                                   RANGE_GATE_M)
    bias = 0.0
    for _ in range(100):                     # 5 s over the floor: truly 1.29 m, PX4 reads 1.20 m
        bias = step(bias, 1.29 + RANGE_SENSOR_HEIGHT_M, 1.20)
    assert abs(bias - 0.09) < 0.01
    held = bias
    for _ in range(100):                     # over a 0.75 m table: skipped, the bias holds
        bias = step(bias, 1.29 - 0.75 + RANGE_SENSOR_HEIGHT_M, 1.20)
    assert bias == held


def _envelope_run(envelope, bias, t, seconds, implied):
    """Feed 20 Hz readings; implied is a constant or a function of the time since the start."""
    for i in range(int(seconds * 20)):
        e = implied(i / 20.0) if callable(implied) else implied
        bias = envelope.update(bias, t, e)
        t += 0.05
    return bias, t


def test_the_rangefinder_bias_does_not_follow_furniture_that_changes_height_gradually():
    from drone_flight.slam_pose_adapter import FloorEnvelope
    env = FloorEnvelope()
    for i in range(200):                                         # on the ground: PX4 reads 0.05 m high
        bias = env.update(0.0 if i == 0 else bias, 100.0 + 0.05 * i, -0.05, above_floor=0.0)
    assert abs(bias + 0.05) < 0.01
    bias, t = _envelope_run(env, bias, 110.0, 10.0, -0.05)      # flying over the floor
    # run 220006-9bce: the readings slid 0.45 m shorter over 3 s (furniture), and the old gate followed them
    bias, t = _envelope_run(env, bias, t, 3.0, lambda s: -0.05 - 0.15 * s)
    bias, t = _envelope_run(env, bias, t, 5.0, -0.50)            # hovering over it
    assert abs(bias + 0.05) < 0.01
    bias, t = _envelope_run(env, bias, t, 2.0, -0.05)            # back over the floor: still right
    assert abs(bias + 0.05) < 0.01


def test_the_rangefinder_bias_recovers_and_follows_baro_drift_both_ways():
    from drone_flight.slam_pose_adapter import FloorEnvelope, HEIGHT_BIAS_LIMIT_M
    env = FloorEnvelope()
    bias, t = _envelope_run(env, -0.46, 100.0, 5.0, -0.05)       # a wrong bias: back to the floor in seconds
    assert abs(bias + 0.05) < 0.02
    bias, t = _envelope_run(env, bias, t, 5.0, 0.15)             # baro now reads 0.15 m low: quickly
    assert abs(bias - 0.15) < 0.02
    bias, t = _envelope_run(env, bias, t, 60.0, 0.05)            # ... then 0.05 m low: slowly, but followed
    assert abs(bias - 0.05) < 0.02
    bias, t = _envelope_run(env, bias, t, 10.0, 0.9)             # never beyond the baro's plausible error
    assert bias <= HEIGHT_BIAS_LIMIT_M + 1e-9


def test_noisy_floor_readings_do_not_ratchet_the_bias_up():
    # run 223704-95c4: readings during climbs (PX4's height lagging) pushed an upper-percentile bias to +0.25 m
    from drone_flight.slam_pose_adapter import FloorEnvelope
    rng = np.random.default_rng(7)
    env = FloorEnvelope()
    bias, t = 0.0, 100.0
    for _ in range(20 * 180):
        bias = env.update(bias, t, float(rng.uniform(-0.1, 0.1)))
        t += 0.05
    assert abs(bias) < 0.03


def test_a_long_hover_over_a_bed_moves_the_bias_only_slowly():
    from drone_flight.slam_pose_adapter import FloorEnvelope, RANGE_DOWN_MPS
    env = FloorEnvelope()
    bias, t = _envelope_run(env, 0.0, 100.0, 10.0, 0.0)
    bias, t = _envelope_run(env, bias, t, 30.0, -0.5)            # 30 s over a 0.5 m bed
    assert bias > -RANGE_DOWN_MPS * 15.0 - 1e-6                  # at most 15 s of slow fall after 20 s


