"""Facing the way of travel (drone_flight/heading.py): plain Python, no ROS."""
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from drone_flight.heading import (  # noqa: E402
    enu_to_ned_yaw, FACE_DEADBAND_RAD, FACE_RATE_RAD_S, TravelHeading, wrap)

DT = 1.0 / 30.0                       # drone_flight's control rate


def fly(h, yaw, v_body, speed, seconds):
    """Control loop steps; the yaw follows the command at once (PX4 keeps up at 20 deg/s)."""
    out = []
    for _ in range(int(round(seconds / DT))):
        target = h.update(yaw, v_body, speed, DT)
        # the velocity is in the body frame of the yaw it was chosen in: the world direction stays
        world = yaw + math.atan2(v_body[1], v_body[0])
        yaw = target
        v_body = (math.cos(world - yaw), math.sin(world - yaw))
        out.append(target)
    return yaw, out


def test_it_turns_to_the_travel_direction_at_the_slow_rate():
    h = TravelHeading(0.0)
    yaw, out = fly(h, 0.0, (0.0, 1.0), 1.0, 6.0)          # flying left, facing ahead
    assert abs(wrap(yaw - math.pi / 2)) < math.radians(3), 'ends facing the way it flies'
    steps = [abs(wrap(b - a)) for a, b in zip(out, out[1:])]
    assert max(steps) <= FACE_RATE_RAD_S * DT + 1e-9, 'no faster than 20 deg/s'
    assert abs(wrap(out[int(1.0 / DT)])) < math.radians(25), 'still turning after 1 s'


def test_straight_ahead_and_small_wobbles_do_not_turn_it():
    h = TravelHeading(0.3)
    for k in range(300):
        wobble = math.radians(8) * math.sin(k / 5)        # 3D-VFH switching between bins
        assert h.update(0.3, (math.cos(wobble), math.sin(wobble)), 1.0, DT) == 0.3
    assert FACE_DEADBAND_RAD > math.radians(8)


def test_slow_or_hovering_it_holds_its_heading():
    h = TravelHeading(1.0)
    assert h.update(1.0, (0.0, 1.0), 0.2, DT) == 1.0      # creeping sideways through a door
    assert h.update(1.0, (0.0, 0.0), 0.0, DT) == 1.0      # hovering


def test_the_short_way_round_across_plus_minus_pi():
    h = TravelHeading(math.radians(170))
    ahead = (math.cos(math.radians(30)), math.sin(math.radians(30)))
    yaw, out = fly(h, math.radians(170), ahead, 1.0, 3.0)
    assert abs(wrap(yaw - math.radians(-160))) < math.radians(3)
    assert all(abs(abs(t) - math.pi) < math.radians(25) for t in out), 'through 180, not 0'


def test_px4_yaw_is_ned():
    assert abs(enu_to_ned_yaw(0.0) - math.pi / 2) < 1e-9                # east
    assert abs(enu_to_ned_yaw(math.pi / 2)) < 1e-9                      # north
    assert abs(abs(enu_to_ned_yaw(-math.pi / 2)) - math.pi) < 1e-9      # south
