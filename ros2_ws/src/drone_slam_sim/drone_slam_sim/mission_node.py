"""Waypoint mission for one drone, e.g. room1 -> room2 -> room3 -> room1.

IMPORTANT: this node flies the drone using the simulator's GROUND-TRUTH pose.
Flight control is not part of the SLAM problem, so that's acceptable here.
Your SLAM code must never subscribe to ``/<drone>/ground_truth/*``. Only the
mission controller and the evaluation tools may use it.

Behaviour
---------
1. Wait for the first ground-truth pose, then wait ``start_delay`` seconds
   (gives your odometry time to initialise while the drone is still).
2. Take off vertically to ``altitude`` (optionally spin 360 deg).
3. For every leg of ``route``: exit door -> entry door -> next room centre,
   optionally spinning 360 deg in place at each room centre (good for
   mapping and for loop closures).
4. Repeat ``loops`` times (0 = forever), then land (or hover).

Commands are rate-limited (max acceleration and max yaw acceleration), so
the motion is smooth and the IMU sees realistic accelerations.

Topics
------
sub  /<drone>/ground_truth/odom   nav_msgs/Odometry  (from the gz bridge)
pub  /<drone>/cmd_vel             geometry_msgs/Twist (body frame, to the gz bridge)
"""

import json
import math
from dataclasses import dataclass
from enum import Enum, auto

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from drone_slam_sim import world_geometry as geo


# --- Small math helpers ------------------------------------------------------
def wrap_angle(a: float) -> float:
    """Wrap an angle to [-pi, pi]."""
    return math.atan2(math.sin(a), math.cos(a))


def yaw_from_quaternion(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def clamp(v: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, v))


def norm(v) -> float:
    return math.sqrt(sum(c * c for c in v))


def step_towards(current, desired, max_step):
    """Move vector ``current`` towards ``desired`` by at most ``max_step`` (norm)."""
    delta = [d - c for c, d in zip(current, desired)]
    n = norm(delta)
    if n <= max_step or n == 0.0:
        return list(desired)
    s = max_step / n
    return [c + s * d for c, d in zip(current, delta)]


# --- Mission description -----------------------------------------------------
@dataclass
class Waypoint:
    x: float
    y: float
    z: float
    stop: bool          # come to rest here (else pass through)
    spin: bool = False  # 360 deg yaw rotation after arriving (only if stop)
    label: str = ''


class Phase(Enum):
    WAIT_FOR_POSE = auto()
    WAIT_TO_START = auto()
    FLY = auto()
    SPIN = auto()
    LAND = auto()
    HOVER = auto()
    DONE = auto()


def build_route(start_xy, altitude, rooms, spin):
    """Waypoint list. Index 0 is the take-off point (only used on the first loop)."""
    for r in rooms:
        if r not in geo.ROOM_CENTERS:
            raise ValueError(f'unknown room "{r}" in route')
    route = [Waypoint(start_xy[0], start_xy[1], altitude, stop=True, spin=spin,
                      label=f'take-off ({rooms[0]})')]
    for src, dst in zip(rooms[:-1], rooms[1:]):
        ex, ey = geo.door_point(src, dst)
        nx, ny = geo.door_point(dst, src)
        cx, cy = geo.ROOM_CENTERS[dst]
        route += [
            Waypoint(ex, ey, altitude, stop=False, label=f'{src} exit door'),
            Waypoint(nx, ny, altitude, stop=False, label=f'{dst} entry door'),
            Waypoint(cx, cy, altitude, stop=True, spin=spin, label=f'{dst} centre'),
        ]
    return route


# --- Node --------------------------------------------------------------------
class MissionNode(Node):

    def __init__(self):
        super().__init__('mission')
        p = self.declare_parameter
        self.drone = p('drone_name', 'drone1').value
        self.assigned_mode = bool(p('assigned_mode', False).value)
        self.assignment = None
        self.assignment_status = None
        self.rooms = list(p('route', list(geo.DEFAULT_ROUTE)).value)
        self.altitude = float(p('altitude', 1.5).value)
        self.loops = int(p('loops', 1).value)                 # 0 = forever
        self.spin_in_rooms = bool(p('spin_in_rooms', True).value)
        self.land_at_end = bool(p('land_at_end', True).value)
        self.start_delay = float(p('start_delay', 3.0).value)
        self.rate = float(p('control_rate', 50.0).value)
        self.max_speed = float(p('max_speed', 1.0).value)
        self.max_vz = float(p('max_vertical_speed', 0.5).value)
        self.max_accel = float(p('max_accel', 0.5).value)
        self.max_yaw_rate = float(p('max_yaw_rate', 0.5).value)
        self.max_yaw_accel = float(p('max_yaw_accel', 1.0).value)
        self.spin_rate = float(p('spin_rate', 0.4).value)
        self.kp_pos = float(p('kp_position', 1.0).value)
        self.kp_yaw = float(p('kp_yaw', 1.5).value)
        self.pos_tol = float(p('position_tolerance', 0.15).value)
        self.pass_tol = float(p('pass_tolerance', 0.5).value)

        self.cmd_pub = self.create_publisher(Twist, f'/{self.drone}/cmd_vel', 10)
        pose_topic = p('pose_topic', f'/{self.drone}/ground_truth/odom').value
        self.create_subscription(Odometry, pose_topic, self._on_odom, 10)
        self.timer = self.create_timer(1.0 / self.rate, self._on_timer)

        self.status_pub = self.create_publisher(String, f'/{self.drone}/assignment_status', 10)
        self.create_subscription(String, f'/{self.drone}/assignment', self._on_assignment, 10)
        self.pose = None            # (x, y, z, yaw) from ground truth
        self.ground_z = None        # z at start, used as landing height
        self.route = []
        self.wp_index = 0
        self.loops_done = 0
        self.phase = Phase.WAIT_FOR_POSE
        self.phase_t0 = None
        self.hold = None            # position target for SPIN / LAND / HOVER
        self.spin_accum = 0.0
        self.spin_prev_yaw = 0.0
        self.cmd_v = [0.0, 0.0, 0.0]    # world-frame velocity command (after smoothing)
        self.cmd_yaw_rate = 0.0
        self.last_tick = None

        self.get_logger().info(
            f'Mission for {self.drone}: route {" -> ".join(self.rooms)}, '
            f'altitude {self.altitude} m, loops {self.loops or "inf"}. Waiting for configured pose source...')

    def _report_assignment(self, status):
        self.assignment_status = status
        event = dict(assignment_id=self.assignment['assignment_id'], drone=self.drone,
                     status=status, sim_time_ns=self.get_clock().now().nanoseconds)
        self.status_pub.publish(String(data=json.dumps(event)))
        self.get_logger().info(json.dumps(event, sort_keys=True))

    def _on_assignment(self, msg):
        if not self.assigned_mode or self.pose is None:
            return
        try:
            goal = json.loads(msg.data)
            if (goal['drone'] != self.drone or goal['frame_id'] != 'world'
                    or not isinstance(goal['assignment_id'], str) or not goal['assignment_id']):
                raise ValueError('invalid identity or frame')
            points = goal['waypoints'] if 'waypoints' in goal else [[goal[k] for k in ('x', 'y', 'z')]]
            if not isinstance(points, list) or not 1 <= len(points) <= 16:
                raise ValueError('invalid waypoint count')
            points = [[float(v) for v in point] for point in points]
            if any(len(point) != 3 or not all(math.isfinite(v) for v in point)
                   or not .2 <= point[2] <= 3. for point in points):
                raise ValueError('invalid waypoint')
        except (ValueError, KeyError, TypeError):
            self.get_logger().warning('Rejected malformed assignment')
            return
        if self.assignment is not None:
            if goal == self.assignment:
                self._report_assignment(self.assignment_status)
            return  # one assignment for this milestone; never replace active work
        self.assignment = goal
        self.route = [Waypoint(*point, stop=True, label=f"{goal['assignment_id']}:{i}")
                      for i, point in enumerate(points)]
        self.wp_index = 0
        self._report_assignment('ACCEPTED')
        self._set_phase(Phase.FLY)

    # -- callbacks -----------------------------------------------------------
    def _on_odom(self, msg: Odometry):
        p = msg.pose.pose.position
        self.pose = (p.x, p.y, p.z, yaw_from_quaternion(msg.pose.pose.orientation))
        if self.phase is Phase.WAIT_FOR_POSE:
            self.ground_z = p.z
            self.route = build_route((p.x, p.y), self.altitude, self.rooms, self.spin_in_rooms)
            if self.assigned_mode:
                self.hold = (p.x, p.y, p.z)
                self._set_phase(Phase.HOVER)
            else:
                self._set_phase(Phase.WAIT_TO_START)
            self.get_logger().info(
                f'Got pose ({p.x:.2f}, {p.y:.2f}, {p.z:.2f}). '
                + ('Waiting for assignment.' if self.assigned_mode else
                 f'Taking off in {self.start_delay:.1f} s.'))

    def _on_timer(self):
        if self.pose is None:
            return
        now = self.get_clock().now()
        dt = 1.0 / self.rate if self.last_tick is None else (now - self.last_tick).nanoseconds * 1e-9
        self.last_tick = now
        if dt <= 0.0:
            return
        dt = min(dt, 0.2)

        x, y, z, yaw = self.pose
        v_des, yaw_rate_des = [0.0, 0.0, 0.0], 0.0

        if self.phase is Phase.WAIT_TO_START:
            if self._phase_elapsed() >= self.start_delay:
                self.wp_index = 0
                self._set_phase(Phase.FLY)

        elif self.phase is Phase.FLY:
            wp = self.route[self.wp_index]
            target = (wp.x, wp.y, wp.z)
            v_des = self._velocity_to(target, stop=wp.stop)
            v_des, yaw_rate_des = self._face_travel_direction(target, v_des)
            dist = norm([target[0] - x, target[1] - y, target[2] - z])
            arrived = (dist < self.pos_tol and norm(self.cmd_v) < 0.15) if wp.stop \
                else dist < self.pass_tol
            if arrived:
                self.get_logger().info(f'Reached {wp.label}')
                if self.assignment is not None:
                    if self.wp_index + 1 < len(self.route):
                        self.wp_index += 1
                        return
                    self.hold = target
                    self._report_assignment('ARRIVED')
                    self._set_phase(Phase.HOVER)
                    return
                if wp.stop and wp.spin:
                    self.hold = target
                    self.spin_accum, self.spin_prev_yaw = 0.0, yaw
                    self._set_phase(Phase.SPIN)
                else:
                    self._advance()

        elif self.phase is Phase.SPIN:
            v_des = self._velocity_to(self.hold, stop=True)
            self.spin_accum += abs(wrap_angle(yaw - self.spin_prev_yaw))
            self.spin_prev_yaw = yaw
            yaw_rate_des = self.spin_rate
            if self.spin_accum >= 2.0 * math.pi:
                self._advance()

        elif self.phase is Phase.LAND:
            v_des = self._velocity_to(self.hold, stop=True)
            if z - self.ground_z < 0.03:
                self.get_logger().info('Landed. Mission complete.')
                self._set_phase(Phase.DONE)

        elif self.phase is Phase.HOVER:
            v_des = self._velocity_to(self.hold, stop=True)

        if self.phase is Phase.DONE:
            self.cmd_v, self.cmd_yaw_rate = [0.0, 0.0, 0.0], 0.0
        else:
            # Smooth the commands: limited acceleration and yaw acceleration.
            self.cmd_v = step_towards(self.cmd_v, v_des, self.max_accel * dt)
            self.cmd_yaw_rate += clamp(yaw_rate_des - self.cmd_yaw_rate,
                                       -self.max_yaw_accel * dt, self.max_yaw_accel * dt)
        self._publish(yaw)

    # -- mission logic -------------------------------------------------------
    def _advance(self):
        self.wp_index += 1
        if self.wp_index < len(self.route):
            self._set_phase(Phase.FLY)
            return
        self.loops_done += 1
        if self.loops == 0 or self.loops_done < self.loops:
            self.get_logger().info(f'Loop {self.loops_done} done, starting the next one.')
            self.wp_index = 1          # skip the take-off waypoint
            self._set_phase(Phase.FLY)
        elif self.land_at_end:
            x, y, _, _ = self.pose
            self.hold = (x, y, self.ground_z)
            self.get_logger().info('Route finished, landing.')
            self._set_phase(Phase.LAND)
        else:
            x, y, z, _ = self.pose
            self.hold = (x, y, z)
            self.get_logger().info('Route finished, hovering.')
            self._set_phase(Phase.HOVER)

    def _velocity_to(self, target, stop: bool):
        """World-frame velocity towards ``target`` (P-control + braking curve)."""
        x, y, z, _ = self.pose
        e = [target[0] - x, target[1] - y, target[2] - z]
        dist = norm(e)
        if dist < 1e-3:
            return [0.0, 0.0, 0.0]
        speed = self.max_speed
        if stop:
            # Slow down early enough to stop at the target with max_accel.
            speed = min(speed, self.kp_pos * dist, 0.9 * math.sqrt(2.0 * self.max_accel * dist))
        v = [c * speed / dist for c in e]
        if abs(v[2]) > self.max_vz:           # keep straight-line motion
            s = self.max_vz / abs(v[2])
            v = [c * s for c in v]
        return v

    def _face_travel_direction(self, target, v):
        """Yaw towards the target; don't fly sideways while turning."""
        x, y, _, yaw = self.pose
        dx, dy = target[0] - x, target[1] - y
        if math.hypot(dx, dy) < 0.5:          # close (or climbing), keep current heading
            return v, 0.0
        err = wrap_angle(math.atan2(dy, dx) - yaw)
        yaw_rate = clamp(self.kp_yaw * err, -self.max_yaw_rate, self.max_yaw_rate)
        scale = max(0.0, math.cos(err))
        return [v[0] * scale, v[1] * scale, v[2]], yaw_rate

    # -- output --------------------------------------------------------------
    def _publish(self, yaw: float):
        """Convert the world-frame velocity into the body frame and publish it.

        The drone is always level (kinematic model), so only yaw matters.
        """
        vx, vy, vz = self.cmd_v
        c, s = math.cos(yaw), math.sin(yaw)
        msg = Twist()
        msg.linear.x = c * vx + s * vy
        msg.linear.y = -s * vx + c * vy
        msg.linear.z = vz
        msg.angular.z = self.cmd_yaw_rate
        self.cmd_pub.publish(msg)

    def stop(self):
        """Send a zero command (VelocityControl keeps applying the last one)."""
        self.cmd_pub.publish(Twist())

    def _set_phase(self, phase: Phase):
        self.phase = phase
        self.phase_t0 = self.get_clock().now()

    def _phase_elapsed(self) -> float:
        return (self.get_clock().now() - self.phase_t0).nanoseconds * 1e-9


def main(args=None):
    rclpy.init(args=args)
    node = MissionNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            node.stop()
        except Exception:  # context may already be shut down
            pass
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
