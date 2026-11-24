"""ROS-free guidance helpers for the navigator: holding a heading and flying a straight door leg.

Angles are ENU (map frame, counter-clockwise from +x), radians, like flight_publisher.get_yaw().
"""
import math

import numpy as np

YAW_TOLERANCE_RAD = math.radians(3.0)
YAW_RATE_MAX = 0.5          # rad/s, gentle enough for the fixed room-search camera
YAW_GAIN = 1.2              # 1/s
DIRECT_SPEED_MAX = 0.3      # m/s, straight legs through a known doorway
DIRECT_SLOWDOWN_M = 0.6     # start slowing this far from the goal


def wrap_angle(angle):
    """Wrap to [-pi, pi)."""
    return (float(angle) + math.pi) % (2.0 * math.pi) - math.pi


def yaw_rate_toward(current, target, max_rate=YAW_RATE_MAX, gain=YAW_GAIN):
    """ENU yaw rate that turns the short way from `current` to `target`, bounded by `max_rate`."""
    error = wrap_angle(target - current)
    return max(-max_rate, min(max_rate, gain * error))


def yaw_settled(current, target, tolerance=YAW_TOLERANCE_RAD):
    return abs(wrap_angle(target - current)) <= tolerance


def enu_yaw_rate_to_ned(rate):
    """PX4 TrajectorySetpoint.yawspeed is about NED down: positive is clockwise seen from above."""
    return -float(rate)


def direct_leg_command(delta_body, max_speed=DIRECT_SPEED_MAX, slowdown=DIRECT_SLOWDOWN_M):
    """Unit direction and speed for a straight leg towards a goal `delta_body` (body-frame metres).

    Used only for short legs on a known clear line, e.g. through a doorway centre line, where the
    3D-VFH histogram (which inflates every cell by the drone's 3D half-diagonal, 0.72 m) sees a 1.0 m
    door as closed.
    """
    delta = np.asarray(delta_body, dtype=np.float32).reshape(3)
    distance = float(np.linalg.norm(delta))
    if distance < 1e-6:
        return np.zeros(3, dtype=np.float32), 0.0
    speed = max_speed * min(1.0, distance / slowdown)
    return (delta / distance).astype(np.float32), max(0.05, speed)


def direct_leg_timeout(distance_m, max_speed=DIRECT_SPEED_MAX, margin_s=20.0):
    """Generous time limit for a straight leg: twice the nominal flight time plus a margin."""
    return 2.0 * float(distance_m) / max_speed + margin_s


DOOR_LOOKAHEAD_M = 0.4         # carrot distance along a direct leg's line
DOOR_MAX_CROSS_TRACK_M = 0.08  # beyond this off the line, only close back onto it


def line_carrot(start, target, position, lookahead=DOOR_LOOKAHEAD_M,
                max_cross_track=DOOR_MAX_CROSS_TRACK_M):
    """
    Return the map point to steer to on a straight leg: on the line from start to target.

    Gazebo deploy 2026-11-24: a drone overshot its door approach point by 0.3 m, then flew
    straight at the far side of a 1.0 m door from there, struck the wall end and tumbled into a
    teammate. Steering to a point on the line (and, while off it by more than max_cross_track,
    only back onto it) keeps the drone on the door's centre line.
    """
    a, b, p = (np.asarray(v, dtype=np.float64).reshape(3) for v in (start, target, position))
    leg = b - a
    length = float(np.linalg.norm(leg))
    if length < 1e-6:
        return b
    along = float(np.clip((p - a) @ leg / length, 0.0, length))
    closest = a + leg * (along / length)
    if float(np.linalg.norm((p - closest)[:2])) > max_cross_track:
        return closest
    return a + leg * (min(length, along + lookahead) / length)


def tilt_from_px4_quaternion(q_wxyz) -> float:
    """Degrees between the body's down axis and the world's down axis, from a PX4 attitude."""
    _, x, y, _ = (float(v) for v in q_wxyz)
    return math.degrees(math.acos(max(-1.0, min(1.0, 1.0 - 2.0 * (x * x + y * y)))))


def square_yaw(current_yaw, heading):
    """
    Return the yaw nearest current_yaw that puts the drone's flat side to a doorway on heading.

    The X500 is 0.63 m across its flat sides (rotors at 0.174 m, 0.14 m propellers) but 0.77 m
    corner to corner: in a 1.0 m door that is 0.19 m of margin a side square-on and 0.11 m
    diagonally (Gazebo deploy 2026-11-24: 0.14 m off the centre line, diagonally, it struck the frame).
    The airframe is square, so any multiple of 90 degrees from the heading will do.
    """
    quarter = math.pi / 2.0
    turns = round(wrap_angle(current_yaw - heading) / quarter)
    return wrap_angle(heading + turns * quarter)
