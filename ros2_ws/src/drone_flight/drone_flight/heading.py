"""
Facing the way the drone travels while it moves (the face_travel parameter; off by default).

Without it the drone holds the heading it had when a leg started and turns only at a goal
that asks for a heading, so in transit its forward camera often looks sideways or backwards.
With it, each setpoint also carries a heading that follows the smoothed direction of travel:
turned no faster than the goal turns (20 deg/s, kept slow for SLAM tracking), not for small
changes (the 3D-VFH direction switching between neighbouring bins), and held when slow
(hovering, creeping through a doorway). No ROS here, so it can be tested on its own.
"""
import math

FACE_MIN_SPEED_MPS = 0.3            # slower than this: hold the heading
FACE_DEADBAND_RAD = math.radians(15.0)   # turn only when travel is this far off the heading ...
FACE_DONE_RAD = math.radians(2.0)        # ... and turn until within this of it
FACE_RATE_RAD_S = math.radians(20.0)     # the same slow rate as drone_flight's turns at a goal
FACE_SMOOTH = 0.3                   # share of each new travel direction taken in


def wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def enu_to_ned_yaw(yaw_enu: float) -> float:
    """PX4's yaw (NED: from north, clockwise) for an ENU yaw (from east, anticlockwise)."""
    return wrap(math.pi / 2.0 - yaw_enu)


class TravelHeading:
    """The heading (ENU rad) to command while travelling, updated once per control step."""

    def __init__(self, yaw: float):
        self.target = wrap(yaw)
        self.direction = None
        self.turning = False

    def update(self, yaw: float, v_body, speed: float, dt: float) -> float:
        """
        yaw: the drone's heading (ENU) the step's velocity was chosen in; v_body: that
        velocity's direction in the body frame (x ahead, y left); speed: its magnitude (m/s);
        dt: seconds since the last step.
        """
        vx, vy = float(v_body[0]), float(v_body[1])
        if math.hypot(vx, vy) * speed >= FACE_MIN_SPEED_MPS:
            travel = wrap(yaw + math.atan2(vy, vx))
            if self.direction is None:
                self.direction = travel
            else:
                self.direction = wrap(self.direction + FACE_SMOOTH * wrap(travel - self.direction))
        if self.direction is None:
            return self.target
        err = wrap(self.direction - self.target)
        if abs(err) > FACE_DEADBAND_RAD:
            self.turning = True
        if self.turning:
            step = max(-FACE_RATE_RAD_S * dt, min(FACE_RATE_RAD_S * dt, err))
            self.target = wrap(self.target + step)
            if abs(err) <= FACE_DONE_RAD:
                self.turning = False
        return self.target
