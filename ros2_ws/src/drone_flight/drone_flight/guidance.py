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


