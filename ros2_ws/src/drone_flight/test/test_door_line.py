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


def test_no_drone_moves_towards_a_wall_closer_than_half_a_metre():
    from drone_flight.flight_publisher import keep_off_command, wall_keep_off, without_closing_on_walls
    # run 220006-9bce: drone3 at (6.66, 6.81), a wall face at x = 6.95, something pushing it east
    wall = np.array([[6.95, y, z] for y in np.arange(5.5, 7.5, 0.1) for z in (1.0, 1.2)])
    ghost = np.array([[6.20, y, z] for y in np.arange(6.6, 7.0, 0.1) for z in (1.0, 1.2)])
    pts = np.vstack([wall, ghost])
    own = (6.66, 6.81, 1.15)
    off = wall_keep_off(own, pts)
    v = keep_off_command(np.array([0.1, 0.0, 0.0]), *off) if off else np.array([0.1, 0.0, 0.0])
    guarded = without_closing_on_walls(v, own, pts)
    assert guarded[0] < 0.002                                           # (almost) nothing towards the wall
    assert np.allclose(without_closing_on_walls(np.array([-0.2, 0.1, 0.0]), own, wall), [-0.2, 0.1, 0.0])
    # a corner: neither wall is closed on
    corner = np.vstack([wall, [[x, 7.45, 1.1] for x in np.arange(5.5, 6.95, 0.1)]])
    v = without_closing_on_walls(np.array([0.2, 0.2, 0.0]), (6.6, 7.1, 1.15), corner)
    assert v[0] < 0.002 and v[1] < 0.002
    # further than 0.5 m, or only noise: untouched
    assert np.allclose(without_closing_on_walls(np.array([0.2, 0.0, 0.0]), (6.3, 6.5, 1.15), wall), [0.2, 0, 0])
    assert np.allclose(without_closing_on_walls(np.array([0.2, 0.0, 0.0]), own, wall[:2]), [0.2, 0, 0])


def test_a_drone_near_a_wall_is_pushed_off_it_and_never_towards_it():
    from drone_flight.flight_publisher import keep_off_command, wall_keep_off
    # drone2: 0.45 m from the outer wall face at y = -7.45, at 1.2 m
    wall = np.array([[x, -7.45, z] for x in np.arange(-1.0, 1.0, 0.1) for z in (1.0, 1.2, 1.4)])
    off = wall_keep_off((0.1, -7.0, 1.2), wall)
    assert off is not None and off[0][1] > 0.9 and off[1] > 0.1         # pushed north, away
    v = keep_off_command(np.array([0.1, -0.3, 0.0]), *off)   # commanded towards the wall
    assert v[1] > 0.0 and abs(v[0] - 0.1) < 1e-9                        # along the wall is kept
    assert wall_keep_off((0.1, -6.6, 1.2), wall) is None                # 0.85 m off: free
    assert wall_keep_off((0.1, -7.0, 2.2), wall + [0, 0, -1.6]) is None  # wall top far below
    assert wall_keep_off((0.1, -7.0, 1.2), wall[:2]) is None            # two points: noise


def test_no_drone_closes_on_a_teammate_within_a_metre():
    # 190751-308c, ~462 s: drone2 (right of way) at (-1.87,-3.28) flew its door leg west to (-2.30,-3.20);
    # drone3 hovered at (-2.58,-3.13), pinned against a wall by the keep-off. They touched at 0.55 m.
    from drone_flight.flight_publisher import without_closing
    own, peers = (-1.87, -3.28, 1.13), [(3, (-2.58, -3.13, 1.12))]
    v = without_closing(np.array([-0.3, 0.05, 0.0]), own, peers)
    offset = np.array([-2.58 + 1.87, -3.13 + 3.28])
    assert float(v[:2] @ offset) <= 1e-9                   # no longer closing
    sideways = without_closing(np.array([0.0, -0.3, 0.0]), own, [(3, (-2.58, -3.28, 1.12))])
    assert np.allclose(sideways, [0.0, -0.3, 0.0])         # steering round stays allowed
    away = without_closing(np.array([0.3, 0.0, 0.1]), own, peers)
    assert np.allclose(away, [0.3, 0.0, 0.1])              # moving away stays allowed
    far = without_closing(np.array([-0.3, 0.0, 0.0]), own, [(3, (-3.0, -3.28, 1.12))])
    assert np.allclose(far, [-0.3, 0.0, 0.0])              # 1.13 m: free
    # Between two teammates: closing on neither.
    both = without_closing(np.array([0.3, 0.3, 0.0]), (0.0, 0.0, 1.1),
                           [(1, (0.8, 0.0, 1.1)), (3, (0.0, 0.8, 1.1))])
    assert both[0] <= 1e-9 and both[1] <= 1e-9


def test_the_setpoint_loop_guards_against_closing_on_a_teammate():
    from drone_flight.flight_publisher import DroneFlight
    logged = []
    node = SimpleNamespace(peer_poses={}, pose_lock=threading.Lock(), now_s=lambda: 10.0,
                           latest_pose=(9.95, [0, 0, 0, 0, 0.0, 0.0, 1.1]), hold_xy=(0.0, 0.0),
                           get_logger=lambda: SimpleNamespace(info=lambda *a, **k: logged.append(a)))
    node.fresh_peers = lambda z: [(1, (0.7, 0.0, 1.1))]
    node.note_blocked = lambda peer, own: None
    v, speed = DroneFlight.teammate_guard(node, np.array([1.0, 0.0, 0.0], dtype=np.float32), 0.3, 0.0)
    assert speed == 1.0 and abs(float(v[0])) < 1e-6 and node.hold_xy is None and logged
    yaw = math.pi / 2       # body +y is map -x: away from the teammate, so unchanged
    v, speed = DroneFlight.teammate_guard(node, np.array([0.0, 1.0, 0.0], dtype=np.float32), 0.3, yaw)
    assert speed == 0.3 and np.allclose(v, [0.0, 1.0, 0.0])
    v, speed = DroneFlight.teammate_guard(node, np.zeros(3, dtype=np.float32), 0.0, 0.0)
    assert speed == 0.0                                    # hovering: untouched


def test_with_a_wall_behind_a_giving_way_drone_steps_sideways():
    # 200956-9231: drone3 at (-7.76,-0.61) facing drone1 at (-7.09,-0.48) with the room's west wall behind it.
    from drone_flight.flight_publisher import separation_velocity, sidestep_direction
    wall = np.array([[-8.3, y, z] for y in np.arange(-3.0, 2.0, 0.1) for z in (1.0, 1.2)])
    d1, d3 = (-7.09, -0.48, 1.15), (-7.76, -0.61, 1.15)
    v = np.array(separation_velocity(d3, 3, [(1, d1)], obstacles=wall))
    offset = np.array(d3[:2]) - np.array(d1[:2])
    assert np.linalg.norm(v) > 0.2 and abs(float(v @ offset)) < 1e-6        # sideways, not into the wall
    # sideways and back all blocked (a doorway with the wall behind): none
    box = np.array([[x, y, 1.1] for x in np.arange(-9.0, -5.0, 0.1) for y in (-1.3, 0.1)])
    assert sidestep_direction(d3, d1[:2], np.vstack([wall, box])) is None
    # nothing near: sideways first
    side = sidestep_direction(d1, d3[:2], None)
    assert abs(float(side @ (np.array(d1[:2]) - np.array(d3[:2])))) < 1e-6


def _deadlock_node(own_number, t):
    logged = []
    node = SimpleNamespace(own_number=own_number, map_points=None, now_s=lambda: t[0],
                           get_logger=lambda: SimpleNamespace(info=lambda *a, **k: logged.append(a)))
    return node, logged


def test_the_right_of_way_drone_steps_aside_after_a_deadlock():
    from drone_flight.flight_publisher import DEADLOCK_S, DEADLOCK_YIELDER_S, DroneFlight
    t = [100.0]
    node, logged = _deadlock_node(1, t)
    own, peer = (-7.09, -0.48, 1.15), (3, (-7.76, -0.61, 1.15))
    for _ in range(int(DEADLOCK_S * 10) - 5):            # 10 Hz, just under the limit
        DroneFlight.note_blocked(node, peer, own)
        t[0] += 0.1
    assert getattr(node, 'sidestep', None) is None
    for _ in range(10):
        DroneFlight.note_blocked(node, peer, own)
        t[0] += 0.1
    assert node.sidestep is not None and logged
    # a short gap resets the count for the next deadlock
    node2, _ = _deadlock_node(1, t)
    DroneFlight.note_blocked(node2, peer, own)
    t[0] += 3.0
    DroneFlight.note_blocked(node2, None, own)
    assert node2._blocked_since is None
    # the drone that should give way waits longer
    node3, _ = _deadlock_node(3, t)
    for _ in range(int(DEADLOCK_S * 10) + 10):
        DroneFlight.note_blocked(node3, (1, (-7.09, -0.48, 1.15)), (-7.76, -0.61, 1.15))
        t[0] += 0.1
    assert getattr(node3, 'sidestep', None) is None and DEADLOCK_YIELDER_S > DEADLOCK_S


def test_a_sidestep_moves_aside_then_waits_until_the_teammate_has_passed():
    from drone_flight.flight_publisher import DroneFlight, SEPARATION_SPEED, SIDESTEP_S, SIDESTEP_WAIT_S
    t = [100.0]
    here = [(0.0, 0.0)]
    peer = [(0.8, 0.0, 1.1)]
    node = SimpleNamespace(now_s=lambda: t[0], hold_z=1.1, hold_height=lambda: 1.1, hold_xy=None,
                           hold_xy_now=lambda: here[0], fresh_peers=lambda: [(3, peer[0])],
                           sidestep=(100.0, np.array([0.0, 1.0]), 3), _blocked_since=None)
    v, speed = DroneFlight.sidestep_command(node, 0.0)
    assert speed == 1.0 and np.allclose(v[:2], [0.0, SEPARATION_SPEED])   # yaw 0: body = map
    t[0] += SIDESTEP_S + 1.0
    here[0] = (0.0, 1.25)
    v, _ = DroneFlight.sidestep_command(node, 0.0)                         # teammate still close: hold
    assert np.allclose(v[:2], 0.0) and node.hold_xy == (0.0, 1.25)
    peer[0] = (-1.0, 0.0, 1.1)                                             # it has passed: carry on
    assert DroneFlight.sidestep_command(node, 0.0) is None and node.sidestep is None
    node.sidestep = (t[0], np.array([0.0, 1.0]), 3)
    t[0] += SIDESTEP_S + SIDESTEP_WAIT_S
    assert DroneFlight.sidestep_command(node, 0.0) is None                 # never waits for ever


def test_poses_go_out_at_px4_rate_with_px4_heading_however_slow_slam_is():
    # Gazebo run 040439: SLAM poses every 2-3 s under load; drone_flight held height on them and oscillated
    # into furniture and lamps. Between SLAM poses the adapter now publishes PX4's position and heading.
    import math as m
    from types import SimpleNamespace
    from builtin_interfaces.msg import Time
    from drone_flight.slam_pose_adapter import SlamPoseAdapter
    sent = []
    node = SimpleNamespace(
        last_slam=(np.array([0.0, 0.0, 0.0, 1.0]), 0.3, 0.0, [0.0] * 36),     # SLAM's pose: 10 minutes old
        latest_px4_position=(1.0, 2.0, 1.15), latest_px4_heading=m.pi / 2,      # PX4: facing east (NED 90 deg)
        px4_rate_period=0.1, last_px4_rate_publish=0.0, map_frame='map', base_frame='drone1/base_link',
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=lambda: Time(sec=5))),
        publisher=SimpleNamespace(publish=sent.append))
    SlamPoseAdapter.publish_between_slam_poses(node)
    assert len(sent) == 1
    p, q = sent[0].pose.pose.position, sent[0].pose.pose.orientation
    assert (p.x, p.y, p.z) == (1.0, 2.0, 1.15)
    yaw = m.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    assert abs(yaw) < 1e-9                       # NED heading 90 deg = map +x (east)
    SlamPoseAdapter.publish_between_slam_poses(node)
    assert len(sent) == 1                        # at most px4_rate_period apart


def test_px4_heading_offset_is_learned_from_healthy_slam_and_corrects_the_poses():
    # Gazebo run 111826: PX4's heading was a steady ~5.5 deg off the map on all three drones while a healthy
    # SLAM was within 0.3 deg. Scans and sightings placed with PX4's heading were turned by that much.
    import math as m
    import time as t
    from collections import deque
    from types import SimpleNamespace
    from builtin_interfaces.msg import Time
    from scipy.spatial.transform import Rotation
    from drone_flight.slam_pose_adapter import SlamPoseAdapter, heading_offset, learn_heading_offset
    from drone_flight.slam_pose_math import HeadingOffset
    sent = []
    true_yaw = 0.3
    px4_heading = m.pi / 2 - (true_yaw - m.radians(5.5))          # PX4 reads 5.5 deg off
    node = SimpleNamespace(
        last_slam=(np.array([0.0, 0.0, 0.0, 1.0]), 0.0, 0.0, [0.0] * 36),
        latest_px4_position=(1.0, 2.0, 1.15), latest_px4_heading=px4_heading,
        heading_history=deque([(t.monotonic() - 1.0, px4_heading), (t.monotonic(), px4_heading)]),
        px4_rate_period=0.1, last_px4_rate_publish=0.0, map_frame='map', base_frame='drone1/base_link',
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=lambda: Time(sec=5))),
        publisher=SimpleNamespace(publish=sent.append))
    slam = np.eye(4)
    slam[:3, :3] = Rotation.from_euler('z', true_yaw).as_matrix()
    slam[:3, 3] = (1.05, 2.0, 1.1)
    assert heading_offset(node) == 0.0
    for _ in range(HeadingOffset.MIN_SAMPLES):
        learn_heading_offset(node, slam, 0.0)
    assert abs(m.degrees(heading_offset(node)) - 5.5) < 0.01
    SlamPoseAdapter.publish_between_slam_poses(node)
    q = sent[-1].pose.pose.orientation
    yaw = m.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    assert abs(yaw - true_yaw) < 1e-6                              # the map heading, not PX4's
    # A SLAM pose far from PX4's position (diverged) teaches nothing.
    far = slam.copy()
    far[:3, :3] = Rotation.from_euler('z', 1.0).as_matrix()
    far[:3, 3] = (4.0, 2.0, 1.1)
    before = len(node.heading_offset.samples)
    learn_heading_offset(node, far, 0.0)
    assert len(node.heading_offset.samples) == before
