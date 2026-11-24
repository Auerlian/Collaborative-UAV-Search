import math
import re
import threading
import time
import numpy as np

import rclpy
from rclpy.node import Node
from rcl_interfaces.msg import SetParametersResult
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy, QoSDurabilityPolicy

from px4_msgs.msg import TrajectorySetpoint, VehicleStatus, OffboardControlMode, VehicleCommand, VehicleAttitude
from visualization_msgs.msg import MarkerArray
from custom_action_interfaces.action import TargetSetpointCoordinates
from nav_msgs.msg import Odometry
from drone_flight.guidance import (DIRECT_SLOWDOWN_M, DIRECT_SPEED_MAX, direct_leg_command,
                                    direct_leg_timeout, enu_yaw_rate_to_ned,
                                    line_carrot, square_yaw, tilt_from_px4_quaternion, yaw_rate_toward,
                                    yaw_settled)

TIPPED_OVER_DEG = 60.0     # PX4 attitude this far off level ...
TIPPED_OVER_S = 0.5        # ... for this long: the drone has crashed, so its motors are stopped
FORCE_DISARM = 21196.0     # MAV_CMD_COMPONENT_ARM_DISARM param2: disarm even in flight
from rclpy.qos import qos_profile_sensor_data


def pose_components(msg, map_frame: str, base_frame: str):
    """Return (w,y,x,z,u,v,g) only for a valid map-frame fused pose."""
    if (msg.header.frame_id.lstrip('/') != map_frame.lstrip('/') or
            msg.child_frame_id.lstrip('/') != base_frame.lstrip('/')):
        return None
    p = msg.pose.pose.position
    q = msg.pose.pose.orientation
    values = (p.x, p.y, p.z, q.x, q.y, q.z, q.w)
    if not all(math.isfinite(value) for value in values):
        return None
    norm = math.sqrt(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w)
    if not 0.99 < norm < 1.01:
        return None
    return q.w, q.y, q.x, q.z, p.x, p.y, p.z


def command_target_system(configured: int, reported: int | None) -> int:
    """
    Return the MAVLink system id for VehicleCommand.

    The configured id wins, else the one PX4 reports, else 1. PX4 SITL instance N has system
    id N + 1 and drops commands addressed to another system, so a fixed target of 1 only ever
    reached the first drone.
    """
    if configured > 0:
        return configured
    return reported if reported else 1


ALTITUDE_BAND_M = 0.1     # VFH may climb/descend freely within target_z +- this
MIN_FLIGHT_ALTITUDE_M = 0.8
# Never climb above this: generated worlds hang ceiling lamps with bottoms at 1.55 m, and the rotors sit
# 0.30 m above the height PX4 reports (Gazebo model frame; base_link is 0.24 m up). Drones that climbed to
# 1.42 m, and hovered at 1.24 m, beside lamps struck them (Gazebo deploys 2026-11-24).
MAX_CLIMB_ALTITUDE_M = 1.2    # rotors at 1.50 m, under lamp bottoms at 1.55 m


def pitch_allowed(theta_p, altitude, target_z, band=ALTITUDE_BAND_M,
                  floor=MIN_FLIGHT_ALTITUDE_M, ceiling=MAX_CLIMB_ALTITUDE_M):
    """
    Return a mask of candidate pitches (rad) that keep the drone near its goal height.

    3D-VFH scores directions only by angle to the goal and to the previous direction, so near
    walls it used to pick the steepest free window (+-35 deg) and ride it down to the floor
    (tb_mission_2: drone1 flipped, drone2 tumbled). Below the band only level-or-climbing
    directions are allowed; above it, level-or-descending.
    """
    theta_p = np.asarray(theta_p, dtype=float)
    if altitude is None or target_z is None:
        return np.ones(theta_p.shape, dtype=bool)
    low = max(floor, target_z - band)
    high = max(low, min(target_z + band, max(ceiling, target_z)))
    if altitude < low:
        return theta_p >= 0.0
    if altitude > high:
        return theta_p <= 0.0
    return np.ones(theta_p.shape, dtype=bool)


HOLD_GAIN = 0.8            # 1/s: vertical speed per metre of height error while holding
HOLD_SPEED_LIMIT = 0.3     # m/s
HOLD_POSE_MAX_AGE_S = 2.0  # a height this old is still good enough for the slow hold loop


def sim_or_wall_seconds(clock_ns: int, wall_s: float) -> float:
    """Return node-clock seconds once /clock is running (it reads 0 before), else wall seconds."""
    return clock_ns * 1e-9 if clock_ns > 0 else wall_s


def altitude_hold_speed(hold_z, z, gain=HOLD_GAIN, limit=HOLD_SPEED_LIMIT) -> float:
    """
    Return the up-positive vertical speed that pulls a hovering drone back to hold_z.

    Offboard control here is velocity-only, so a zero setpoint has no height reference: PX4
    drifted 1.3 m up during one 36 s hold in tb_mission_3 and the drone scraped the ceiling.
    """
    if hold_z is None or z is None or not (math.isfinite(hold_z) and math.isfinite(z)):
        return 0.0
    return float(np.clip(gain * (hold_z - z), -limit, limit))


PEER_MAX_AGE_S = 1.0        # teammate poses older than this are ignored
PEER_BODY_RADIUS_M = 0.35   # x500 with props: points on this ring stand in for a teammate
PEER_STOP_RADIUS_M = 1.0    # never keep moving toward a teammate closer than this
PEER_YIELD_RADIUS_M = 1.6   # the higher-numbered drone already gives way from this far
PEER_YIELD_MAX_S = 10.0     # after this long, stop waiting and let 3D-VFH steer around


def drone_number(name: str):
    """Return N for 'droneN/...' or '/mission_planner/droneN/...', else None."""
    match = re.search(r'drone(\d+)', name or '')
    return int(match.group(1)) if match else None


def peer_obstacle_points(peers, radius=PEER_BODY_RADIUS_M):
    """Return pseudo obstacle points (N x 3) for teammates: centre, a ring and top/bottom."""
    if not peers:
        return np.empty((0, 3), dtype=np.float32)
    angles = np.linspace(0.0, 2.0 * math.pi, 8, endpoint=False)
    offsets = [(0.0, 0.0, 0.0), (0.0, 0.0, 0.15), (0.0, 0.0, -0.15)]
    offsets += [(radius * math.cos(a), radius * math.sin(a), 0.0) for a in angles]
    offsets = np.asarray(offsets, dtype=np.float32)
    centres = np.asarray(peers, dtype=np.float32).reshape(-1, 1, 3)
    return (centres + offsets[None, :, :]).reshape(-1, 3)


def give_way_radius(own_number, peer_number) -> float:
    """Return the give-way distance: higher-numbered drones yield first, from further away."""
    if own_number is not None and peer_number is not None and own_number > peer_number:
        return PEER_YIELD_RADIUS_M
    return PEER_STOP_RADIUS_M


def peer_in_the_way(own_xyz, direction_map, peer_xyz, radius) -> bool:
    """Return True when a teammate is within `radius` and the map-frame direction closes on it."""
    offset = np.asarray(peer_xyz, dtype=float) - np.asarray(own_xyz, dtype=float)
    direction = np.asarray(direction_map, dtype=float)
    if np.linalg.norm(offset) >= radius or np.linalg.norm(direction) < 1e-6:
        return False
    return float(direction @ offset) > 0.0


OVERHEAD_IGNORE_M = 0.45    # rotors 0.30 m above the reported height, plus a margin
BACK_OFF_CLEAR_M = 0.7      # backing away needs this much room behind
SEPARATION_M = 1.1          # centre to centre: X500s with props touch at 0.77 m
SEPARATION_HARD_M = 0.85    # closer than this, both drones back off whatever their priority
SEPARATION_SPEED = 0.25     # m/s
SEPARATION_LAYER_M = 0.6    # teammates further apart in height (one landed or crashed) are ignored
DEADLOCK_S = 10.0           # blocked this long by the teammate guard: step aside (right of way)
DEADLOCK_YIELDER_S = 20.0   # ... and the drone that should have given way, if it is still blocked
SIDESTEP_S = 5.0            # step aside this long at SEPARATION_SPEED (1.25 m) ...
SIDESTEP_WAIT_S = 12.0      # ... then hover here until the teammate is PEER_YIELD_RADIUS_M away, at most this long


def ceiling_capped(v, z, ceiling=MAX_CLIMB_ALTITUDE_M):
    """
    Return the velocity v (x, y, z up) with its climb removed, and a descent added, above the ceiling.

    Gazebo deploy 2026-11-24 (search at 1.15 m): drones spent 7-20% of their flight above the 1.20 m
    ceiling, up to 1.42 m (rotors at 1.72 m, above lamp bottoms at 1.55 m): takeoff overshoot and
    level legs drifting up. The 3D-VFH pitch limit alone never brought them back down.
    """
    v = np.asarray(v, dtype=float).copy()
    if z is not None and z > ceiling:
        v[2] = min(v[2], -float(np.clip(2.0 * (z - ceiling) + 0.05, 0.05, 0.3)))
    return v


def takeoff_climb_speed(z, takeoff_altitude) -> float:
    """Climb at up to 1 m/s, slowing over the last 0.5 m so the drone does not overshoot into the lamps."""
    return float(np.clip(2.0 * (takeoff_altitude - z), 0.2, 1.0))


POSITION_HOLD_GAIN = 0.6     # 1/s
POSITION_HOLD_LIMIT = 0.2    # m/s
POSITION_HOLD_DEADBAND = 0.03


def position_hold_velocity(hold_xy, xy):
    """Return the map-frame (vx, vy) that pulls a hovering drone back to the spot where it stopped."""
    if hold_xy is None or xy is None:
        return 0.0, 0.0
    error = np.asarray(hold_xy, dtype=float) - np.asarray(xy, dtype=float)
    if float(np.linalg.norm(error)) < POSITION_HOLD_DEADBAND:
        return 0.0, 0.0
    v = POSITION_HOLD_GAIN * error
    norm = float(np.linalg.norm(v))
    if norm > POSITION_HOLD_LIMIT:
        v *= POSITION_HOLD_LIMIT / norm
    return float(v[0]), float(v[1])


WALL_KEEP_M = 0.6          # keep the drone's centre this far from walls and furniture (X500 reach: 0.39 m)
WALL_PUSH_MPS = 0.2
WALL_MIN_POINTS = 3         # fewer map points this close are noise
WALL_STOP_M = 0.5           # and never move towards a map point closer than this (X500 reach: 0.39 m)


def wall_keep_off(own_xyz, obstacles, keep=WALL_KEEP_M, push=WALL_PUSH_MPS):
    """
    Return the map-frame unit direction away from map points closer than `keep`, and the push speed, else None.

    Gazebo deploy 2026-11-24: backing away from a teammate pushed a drone to 0.45 m from an outer wall; 3D-VFH
    then dithered along the wall for 40 s, its height swinging 1.0-1.33 m, until it struck it and tipped over.
    Only points near the drone's height count (not the floor, low furniture under the gear, or lamps overhead).
    """
    if obstacles is None or not len(obstacles):
        return None
    own = np.asarray(own_xyz, dtype=float)
    pts = np.asarray(obstacles, dtype=float).reshape(-1, 3)
    near = pts[(pts[:, 2] > own[2] - 0.3) & (pts[:, 2] < own[2] + OVERHEAD_IGNORE_M)]
    if not len(near):
        return None
    d = own[:2] - near[:, :2]
    dist = np.hypot(d[:, 0], d[:, 1])
    close = dist < keep
    if int(close.sum()) < WALL_MIN_POINTS:
        return None
    weights = (keep - dist[close]) / keep
    away = (d[close] / np.maximum(dist[close], 1e-3)[:, None] * weights[:, None]).sum(axis=0)
    norm = float(np.linalg.norm(away))
    if norm < 1e-6:
        return None
    depth = float(keep - dist[close].min())
    return away / norm, push * min(1.0, depth / 0.2)


def keep_off_command(v_map, away, push):
    """Remove the part of a map-frame velocity that heads towards the obstacle and add the push away."""
    v = np.asarray(v_map, dtype=float).copy()
    toward = float(v[:2] @ -away)
    if toward > 0.0:
        v[:2] += toward * away
    v[:2] += push * away
    return v


def wall_points_near(own_xyz, obstacles):
    """Map points near the drone's height (not the floor, low furniture under the gear or lamps overhead)."""
    if obstacles is None or not len(obstacles):
        return np.zeros((0, 3))
    own = np.asarray(own_xyz, dtype=float)
    pts = np.asarray(obstacles, dtype=float).reshape(-1, 3)
    return pts[(pts[:, 2] > own[2] - 0.3) & (pts[:, 2] < own[2] + OVERHEAD_IGNORE_M)]


def without_closing_on_walls(v_map, own_xyz, obstacles, radius=WALL_STOP_M):
    """
    Remove the part of a map-frame velocity that heads towards any map point closer than `radius` (xy).

    Gazebo run 220006-9bce: drone3, hovering at a viewpoint 0.75 m from a wall with a bed beside it, was
    pushed by the keep-off at 0.1 m/s straight into the wall and tipped over 0.29 m from it. The keep-off
    pushes along the sum of the directions away from close points, which can point at another obstacle (or
    cancel out between two). Moving along or away from the walls stays allowed.
    """
    v = np.asarray(v_map, dtype=float).copy()
    near = wall_points_near(own_xyz, obstacles)
    if not len(near):
        return v
    offset = near[:, :2] - np.asarray(own_xyz, dtype=float)[:2]
    dist = np.hypot(offset[:, 0], offset[:, 1])
    close = (dist < radius) & (dist > 1e-6)
    if int(close.sum()) < WALL_MIN_POINTS:
        return v
    toward = offset[close] / dist[close][:, None]
    for _ in range(3):          # a corner: clearing one wall can close on the other
        closing = toward @ v[:2]
        k = int(np.argmax(closing))
        if closing[k] <= 1e-9:
            break
        v[:2] -= closing[k] * toward[k]
    return v


def without_closing(v_map, own_xyz, peers, radius=PEER_STOP_RADIUS_M):
    """
    Remove the part of a map-frame velocity that closes on any teammate within `radius` (xy).

    The last word in the setpoint loop, in every phase and whatever the priority, after the wall keep-off
    and give-way timeouts. Gazebo deploy 2026-11-24 (190751-308c): drone2 (right of way) flew a door leg
    into the doorway drone3 hovered in; drone3's back-off was cancelled by the wall keep-off, and they
    touched at 0.55 m. Moving sideways or away stays allowed, so 3D-VFH can still steer round.
    """
    v = np.asarray(v_map, dtype=float).copy()
    own = np.asarray(own_xyz, dtype=float)
    for _ in range(2):          # a second pass: clearing one teammate can close on another
        for _, xyz in peers:
            offset = np.asarray(xyz, dtype=float)[:2] - own[:2]
            distance = float(np.hypot(*offset))
            if distance >= radius or distance < 1e-6:
                continue
            toward = offset / distance
            closing = float(v[:2] @ toward)
            if closing > 0.0:
                v[:2] -= closing * toward
    return v


def separation_velocity(own_xyz, own_number, peers, axis=None, obstacles=None):
    """
    Return a map-frame (vx, vy) that backs this drone away from a teammate too close, else None.

    Gazebo deploy 2026-11-24: drone1 at a viewpoint and drone3 lining up for a door hovered 0.4-0.6 m
    apart for 10 s, each giving way, until the give-way timed out and they collided. Separation runs
    in every phase (hover, turn, takeoff, legs). The lower-numbered drone has right of way and holds;
    the other backs off, unless they are closer than SEPARATION_HARD_M, when both do. On a straight
    leg (axis: its unit direction) the drone backs off along the leg, never into a door frame.
    """
    own = np.asarray(own_xyz, dtype=float)
    nearest = None
    for number, xyz in peers:
        offset = own - np.asarray(xyz, dtype=float)
        if abs(offset[2]) > SEPARATION_LAYER_M:
            continue
        distance = float(np.hypot(offset[0], offset[1]))
        yields = own_number is None or number is None or number < own_number
        if distance < SEPARATION_HARD_M or (yields and distance < SEPARATION_M):
            if nearest is None or distance < nearest[0]:
                nearest = (distance, offset[:2], number)
    if nearest is None:
        return None
    distance, away, number = nearest
    if distance < 1e-3:   # exactly on top: split by number
        away = np.array([1.0, 0.0]) if (own_number or 0) > (number or 0) else np.array([-1.0, 0.0])
    away = away / np.linalg.norm(away)
    if axis is not None:
        axis = np.asarray(axis, dtype=float)[:2]
        axis = axis / np.linalg.norm(axis)
        along = float(away @ axis)
        away = axis * (1.0 if along > 0.1 else -1.0)   # beside the leg: back out the way it came
    if obstacles is not None and len(obstacles) and room_behind(own, away, obstacles) is False:
        # Gazebo deploy 2026-11-24: backing away pushed a drone into a corner, onto a bed and into a wall.
        # No room behind: step sideways where there is room (off a straight leg only), else hold.
        side = sidestep_direction(own, own[:2] - away, obstacles, back_out=False) if axis is None else None
        if side is None:
            return 0.0, 0.0     # the teammate with right of way holds too, then steps aside (DEADLOCK_S)
        away = side
    return tuple(float(v) * SEPARATION_SPEED for v in away)


def sidestep_direction(own_xyz, peer_xy, obstacles, back_out=True):
    """
    Return a map-frame unit (x, y) to step out of a teammate's way: sideways first, then straight back, else None.

    Gazebo deploy 2026-11-24 (200956-9231): drone1 and drone3 met head-on, drone3 with a wall behind it, and
    held 0.7-1.0 m apart for nine minutes. A direction counts only with BACK_OFF_CLEAR_M free along it.
    """
    own = np.asarray(own_xyz, dtype=float)
    offset = own[:2] - np.asarray(peer_xy, dtype=float)[:2]
    norm = float(np.linalg.norm(offset))
    if norm < 1e-6:
        return None
    away = offset / norm
    candidates = [np.array([-away[1], away[0]]), np.array([away[1], -away[0]])]
    if back_out:
        candidates.append(away)
    for direction in candidates:
        if obstacles is None or not len(obstacles) or room_behind(own, direction, obstacles):
            return direction
    return None


def room_behind(own, direction, obstacles, clear=BACK_OFF_CLEAR_M, half_width=0.45) -> bool:
    """True if no map point near the drone's height lies within `clear` along the (unit, xy) direction."""
    pts = np.asarray(obstacles, dtype=float).reshape(-1, 3)
    near = (pts[:, 2] > own[2] - 0.3) & (pts[:, 2] < own[2] + OVERHEAD_IGNORE_M)
    d = pts[near, :2] - own[:2]
    along = d @ direction
    lateral = np.abs(d[:, 0] * direction[1] - d[:, 1] * direction[0])
    return not bool(((along > 0.0) & (along < clear) & (lateral < half_width)).any())


TEAMMATE_WAIT_M = 2.0       # stalled with a teammate this close counts as waiting, not as blocked


def yields_to_me(own_number, peer_number) -> bool:
    """True if the teammate gives way to this drone (it has the higher number: lower numbers go first)."""
    return own_number is not None and peer_number is not None and peer_number > own_number


def teammate_near(own_xyz, peers, radius=TEAMMATE_WAIT_M) -> bool:
    own = np.asarray(own_xyz, dtype=float)
    return any(float(np.hypot(*(np.asarray(xyz, dtype=float) - own)[:2])) < radius for _, xyz in peers)


def body_to_map(v_body, yaw):
    """Rotate a body-frame (yaw-only) direction into the map frame, like the setpoint publisher."""
    bx, by, bz = map(float, np.asarray(v_body, dtype=float).reshape(-1)[:3])
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([c * bx - s * by, s * bx + c * by, bz])


def needs_arm_retry(setpoints: int, arming_state: int, nav_state: int, every: int = 10) -> bool:
    """Re-send offboard mode and arm every `every` setpoints until PX4 is armed in offboard."""
    if setpoints < every or setpoints % every:
        return False
    return not (arming_state == VehicleStatus.ARMING_STATE_ARMED
                and nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD)


def capped_speed(speed: float, limit: float) -> float:
    """
    Return the commanded speed under a positive limit (a non-positive limit means no limit).

    The limit is the drone's risk-profile speed, set by mission control (fleet_deploy) and changed
    during a mission when it moves the drone to another profile.
    """
    return min(speed, limit) if limit > 0 else speed


class DroneFlight(Node):

    def __init__(self):
        super().__init__('drone_flight')
        self.set_parameters([Parameter('use_sim_time', Parameter.Type.BOOL, True)])

        # The first PX4 instance keeps its historical unprefixed topics. Later
        # instances are exposed by px4_demo/start.py under /px4_1 and /px4_2.
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('base_frame', 'drone1/base_link')
        self.declare_parameter('pose_topic', '/mission_planner/drone1/slam_pose')
        self.declare_parameter('pose_max_age_s', 0.5)
        self.declare_parameter('status_topic', '/fmu/out/vehicle_status_v1')
        self.declare_parameter('offboard_mode_topic', '/fmu/in/offboard_control_mode')
        self.declare_parameter('trajectory_setpoint_topic', '/fmu/in/trajectory_setpoint')
        self.declare_parameter('vehicle_command_topic', '/fmu/in/vehicle_command')
        self.declare_parameter('obstacle_map_topic', '/occupied_cells_vis_array')
        # 0 = address commands to the system id PX4 reports in vehicle_status (instance N: N + 1).
        self.declare_parameter('target_system', 0)
        self.target_system = int(self.get_parameter('target_system').value)
        self.px4_system_id = None
        self.arming_state = 0
        self.map_frame = self.get_parameter('map_frame').value
        self.base_frame = self.get_parameter('base_frame').value
        self.get_logger().info(
            f'Navigation frames: {self.map_frame} -> {self.base_frame}; '
            f'fused pose: {self.get_parameter("pose_topic").value}; '
            f'PX4 status: {self.get_parameter("status_topic").value}')

        self.octomap_node_points = None
        self.mutex = threading.Lock()
        self.setpoint_lock = threading.Lock()
        self.cmd_v_best = np.zeros(3, dtype=np.float32)
        self.cmd_speed = 0.0
        self.cmd_yaw = 0.0
        self.cmd_yaw_rate = 0.0  # ENU rad/s; only non-zero while turning to a goal heading
        self.nav_state = VehicleStatus.NAVIGATION_STATE_MAX
        self.hold_z = None  # map-frame height held while hovering; set by the first goal
        self.peer_lock = threading.Lock()
        self.peer_poses = {}  # topic -> (received sim s, (x, y, z))
        self.yield_since = None

        self.r_max = 2.0

        # Separate callback groups so execute_callback does not block subscribers/TF/heartbeat
        self.sensor_cb_group = ReentrantCallbackGroup()
        self.action_cb_group = MutuallyExclusiveCallbackGroup()
        self.heartbeat_cb_group = MutuallyExclusiveCallbackGroup()

        self.pose_lock = threading.Lock()
        self.latest_pose = None
        self.pose_max_age_s = float(self.get_parameter('pose_max_age_s').value)
        if not math.isfinite(self.pose_max_age_s) or self.pose_max_age_s <= 0:
            raise ValueError('pose_max_age_s must be positive and finite')
        self.pose_sub = self.create_subscription(
            Odometry, self.get_parameter('pose_topic').value,
            self.pose_callback, qos_profile_sensor_data)
        # Speed limit (m/s) from the drone's risk profile; settable while flying (ros2 param set).
        self.max_speed = float(self.declare_parameter('max_speed_mps', 0.0).value)
        self.add_on_set_parameters_callback(self.on_parameters)
        # Teammates' fused poses (comma-separated topics): 3D-VFH obstacles and give-way checks.
        self.declare_parameter('peer_pose_topics', '')
        self.own_number = drone_number(self.base_frame)
        peer_topics = str(self.get_parameter('peer_pose_topics').value).split(',')
        self.peer_topics = [t.strip() for t in peer_topics if t.strip()]
        self.peer_subs = [
            self.create_subscription(
                Odometry, topic, lambda msg, topic=topic: self.peer_callback(topic, msg),
                qos_profile_sensor_data, callback_group=self.sensor_cb_group)
            for topic in self.peer_topics]
        if self.peer_topics:
            self.get_logger().info(f'Avoiding teammates: {", ".join(self.peer_topics)}')

        qos_profile = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            durability=QoSDurabilityPolicy.VOLATILE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1
        )

        self.status_sub = self.create_subscription(
            VehicleStatus,
            self.get_parameter('status_topic').value,
            self.vehicle_status_callback,
            qos_profile,
            callback_group=self.sensor_cb_group
        )
        # Gazebo deploy 2026-11-24: a drone that struck a wall end tumbled, PX4 kept its motors running,
        # and it careered round the room into a teammate. A drone tipped over is disarmed and stays down.
        self.crashed = None
        self.last_goal_xyz = None       # where the last goal ended (a direct leg's line starts there)
        self._tipped_since = None
        attitude_topic = re.sub(r'vehicle_status(_v\d+)?$', 'vehicle_attitude',
                                self.get_parameter('status_topic').value)
        self.attitude_sub = self.create_subscription(
            VehicleAttitude, attitude_topic, self.vehicle_attitude_callback, qos_profile_sensor_data,
            callback_group=self.sensor_cb_group)

        self.publisher_offboard_mode = self.create_publisher(
            OffboardControlMode,
            self.get_parameter('offboard_mode_topic').value,
            qos_profile
        )

        self.publisher_trajectory = self.create_publisher(
            TrajectorySetpoint,
            self.get_parameter('trajectory_setpoint_topic').value,
            qos_profile
        )

        self.publisher_vehicle_command = self.create_publisher(
            VehicleCommand,
            self.get_parameter('vehicle_command_topic').value,
            qos_profile
        )

        self.subscription = self.create_subscription(
            MarkerArray,
            self.get_parameter('obstacle_map_topic').value,
            self.listener_callback,
            QoSProfile(
                history=QoSHistoryPolicy.KEEP_LAST,
                depth=1,
                reliability=QoSReliabilityPolicy.RELIABLE,
                durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
            ),
            callback_group=self.sensor_cb_group
        )

        self._action_server = ActionServer(
            self,
            TargetSetpointCoordinates,
            'target_setpoint_coordinates',
            execute_callback=self.execute_callback,
            goal_callback=self.goal_callback,
            # Accept cancels: Mission Control's "Cancel waypoint" and a new grid goal must stop the
            # current flight. Cancels used to be rejected, so the drone kept flying to the old goal.
            cancel_callback=lambda _request: CancelResponse.ACCEPT,
            callback_group=self.action_cb_group
        )

        # Dedicated 20 Hz timer to keep PX4 offboard heartbeat & setpoint alive
        self.heartbeat_timer = self.create_timer(
            0.05,
            self.offboard_heartbeat_timer_callback,
            callback_group=self.heartbeat_cb_group
        )

    def now_s(self):
        """
        Return simulation seconds (use_sim_time), or wall seconds until /clock arrives.

        Pose freshness and leg deadlines used wall time; with Gazebo below real time (RTF 0.4-0.8
        with three drones) 5 Hz lidar poses kept crossing the 0.5 s limit, so drones spent long
        spells holding still.
        """
        return sim_or_wall_seconds(self.get_clock().now().nanoseconds, time.monotonic())

    def get_coords(self):
        with self.pose_lock:
            latest = self.latest_pose
        if latest is None:
            return None
        received, coords = latest
        age = self.now_s() - received
        if age > self.pose_max_age_s:
            self.get_logger().warning(
                f'Fused pose is stale ({age:.3f}s > {self.pose_max_age_s:.3f}s).',
                throttle_duration_sec=2.0)
            return None
        return coords

    def pose_callback(self, msg):
        coords = pose_components(msg, self.map_frame, self.base_frame)
        if coords is None:
            self.get_logger().warning(
                f'Dropping fused pose with unexpected frame or invalid values; expected '
                f'{self.map_frame} -> {self.base_frame}.', throttle_duration_sec=2.0)
            return
        with self.pose_lock:
            self.latest_pose = (self.now_s(), coords)

    def peer_callback(self, topic, msg):
        p = msg.pose.pose.position
        if msg.header.frame_id.lstrip('/') != self.map_frame.lstrip('/'):
            return
        if not all(math.isfinite(c) for c in (p.x, p.y, p.z)):
            return
        with self.peer_lock:
            self.peer_poses[topic] = (self.now_s(), (p.x, p.y, p.z))

    def fresh_peers(self, own_z=None):
        """
        Return [(drone number, (x, y, z))] for teammates with a pose under PEER_MAX_AGE_S.

        With own_z, only teammates within SEPARATION_LAYER_M in height: a crashed teammate on the floor
        is not an obstacle in the air (Gazebo deploy 2026-11-24: a wreck made six approach legs in a
        row give way and abort).
        """
        now = self.now_s()
        with getattr(self, 'peer_lock', threading.Lock()):
            poses = dict(getattr(self, 'peer_poses', {}))
        return [(drone_number(topic), xyz) for topic, (received, xyz) in poses.items()
                if now - received <= PEER_MAX_AGE_S
                and (own_z is None or abs(float(xyz[2]) - float(own_z)) <= SEPARATION_LAYER_M)]

    def must_give_way(self, own_xyz, direction_map):
        """Pause (up to PEER_YIELD_MAX_S) while the direction closes on a nearby teammate."""
        own = getattr(self, 'own_number', None)
        blocking = [n for n, xyz in self.fresh_peers(own_xyz[2])
                    if peer_in_the_way(own_xyz, direction_map, xyz, give_way_radius(own, n))]
        if not blocking:
            self.yield_since = None
            return False
        now = self.now_s()
        if self.yield_since is None:
            self.yield_since = now
            self.get_logger().info(f'Giving way to drone{blocking[0]}')
        return now - self.yield_since < PEER_YIELD_MAX_S

    def get_yaw(self, w, y, x, z):
        yaw = math.atan2((2.0 * ((w * z) + (x * y))), (1.0 - 2.0 * (pow(z, 2) + pow(y, 2))))
        return yaw

    def get_target_pos(self, yaw, target_x, target_y, target_z, u, v, g):
        yaw_matrix = np.array([
            [math.cos(yaw),  math.sin(yaw), 0.0],
            [-math.sin(yaw), math.cos(yaw), 0.0],
            [0.0,            0.0,           1.0]
        ], dtype=np.float32)
        target_delta = np.array([target_x - u, target_y - v, target_z - g], dtype=np.float32)
        return yaw_matrix @ target_delta

    def listener_callback(self, msg):
        points = [(p.x, p.y, p.z) for m in msg.markers if m.ns == 'map' for p in m.points]
        self.map_points = np.asarray(points, dtype=np.float32).reshape(-1, 3)   # for backing away
        with self.mutex:
            first_snapshot = self.octomap_node_points is None
            self.octomap_node_points = msg
        if first_snapshot:
            occupied = sum(
                len(marker.points) for marker in msg.markers
                if marker.ns == 'map'
            )
            self.get_logger().info(
                f'Received occupied-cell map snapshot: {occupied} points in {len(msg.markers)} markers.'
            )

    @staticmethod
    def has_usable_obstacle_map(msg):
        """Require an occupied-cell snapshot before enabling PX4 motion."""
        return msg is not None and any(
            marker.ns == 'map' and marker.points for marker in msg.markers
        )

    def create_histogram(self, msg, u, v, g, yaw, extra_points=None):
        a = math.radians(4.0)
        theta_max = math.radians(45.0)
        r_max = self.r_max

        num_yaw_bins = int(round((2.0 * math.pi) / a))           # 90
        num_pitch_bins = int(math.floor((2.0 * theta_max) / a))  # 22
        bins = np.zeros((num_yaw_bins, num_pitch_bins), dtype=np.float32)

        pts_list = [] if msg is None else [
            (p.x, p.y, p.z)
            for m in msg.markers
            if m.ns == 'map'
            for p in m.points
        ]
        if extra_points is not None and len(extra_points):
            pts_list.extend(map(tuple, np.asarray(extra_points, dtype=np.float32).tolist()))
        if not pts_list:
            return bins

        pts = np.asarray(pts_list, dtype=np.float32)
        dx = pts[:, 0] - u
        dy = pts[:, 1] - v
        dz = pts[:, 2] - g

        d_N = np.sqrt(dx * dx + dy * dy + dz * dz)
        # Overhead things (lamps) at least OVERHEAD_IGNORE_M up are left to the height rules (search height,
        # lamp legs, ceiling): with them inflated here, points under a lamp were unreachable and a drone
        # aborted the same approach on 12 room attempts (Gazebo deploy 2026-11-24).
        valid = (d_N > 0.0) & (d_N <= r_max) & (dz < OVERHEAD_IGNORE_M)
        if not np.any(valid):
            return bins

        dx = dx[valid]
        dy = dy[valid]
        dz = dz[valid]
        d_N = d_N[valid]

        cos_y = math.cos(yaw)
        sin_y = math.sin(yaw)

        px = cos_y * dx + sin_y * dy
        py = -sin_y * dx + cos_y * dy
        pz = dz

        theta_y = np.arctan2(py, px)
        theta_p = np.arctan2(pz, np.sqrt(px * px + py * py))

        in_pitch = (theta_p >= -theta_max) & (theta_p <= theta_max)
        if not np.any(in_pitch):
            return bins

        theta_y = theta_y[in_pitch]
        theta_p = theta_p[in_pitch]
        d_N = d_N[in_pitch]

        octomap_node_size = 0.2
        octomap_node_radius = (octomap_node_size * math.sqrt(3.0)) / 2.0
        drone_size = 0.63
        drone_radius = (drone_size * math.sqrt(3.0)) / 2.0
        rsn = octomap_node_radius + drone_radius

        b_param = 1.0
        a_param = 1.0 + b_param * (((2.0 * r_max - 1.0) / 2.0) ** 2)
        o_N = 1.0

        theta_y_pos = np.where(theta_y >= 0.0, theta_y, 2.0 * math.pi + theta_y)
        iN = np.floor(theta_y_pos / a).astype(np.int64) % num_yaw_bins
        jN = np.clip(np.floor((theta_max - theta_p) / a).astype(np.int64), 0, num_pitch_bins - 1)

        phi = np.arctan2(rsn, d_N)
        n_rad = np.clip(np.floor(phi / a).astype(np.int64), 0, num_yaw_bins // 2)

        l_N = np.maximum(d_N - rsn, 0.0)
        weights = (o_N ** 2) * (a_param - b_param * (l_N ** 2))

        for n_val in np.unique(n_rad).tolist():
            mask = n_rad == n_val
            i_sub = iN[mask]
            j_sub = jN[mask]
            w_sub = weights[mask]

            offsets = np.arange(-n_val, n_val + 1, dtype=np.int64)
            span = offsets.size
            i_grid = np.broadcast_to(
                ((i_sub[:, None] + offsets[None, :]) % num_yaw_bins)[:, :, None],
                (len(i_sub), span, span),
            )
            j_grid = np.broadcast_to(
                (j_sub[:, None] + offsets[None, :])[:, None, :],
                (len(j_sub), span, span),
            )
            w_grid = np.broadcast_to(w_sub[:, None, None], (len(w_sub), span, span))

            valid_pitch = (j_grid >= 0) & (j_grid < num_pitch_bins)
            np.add.at(bins, (i_grid[valid_pitch], j_grid[valid_pitch]), w_grid[valid_pitch])

        return bins

    def select_best_direction(self, bins, drone_target_coords, v_pre, altitude=None,
                              target_z=None):
        a = math.radians(4.0)
        theta_max = math.radians(45.0)
        num_yaw_bins, num_pitch_bins = bins.shape
        window_size = 4

        v_goal_raw = np.asarray(drone_target_coords, dtype=np.float32).reshape(-1)
        d_goal = float(np.linalg.norm(v_goal_raw))
        if d_goal == 0.0:
            return np.zeros(3, dtype=np.float32), 0.0
        v_goal = v_goal_raw / d_goal

        v_pre = np.asarray(v_pre, dtype=np.float32).reshape(-1)
        pre_norm = float(np.linalg.norm(v_pre))
        if pre_norm <= 1e-12:
            v_pre = v_goal
        else:
            v_pre = v_pre / pre_norm

        bins_wrapped = np.concatenate([bins, bins[: window_size - 1, :]], axis=0)
        windows = np.lib.stride_tricks.sliding_window_view(bins_wrapped, (window_size, window_size))
        safe_mask = np.all(windows == 0.0, axis=(-2, -1))

        safe_indices = np.argwhere(safe_mask)
        if safe_indices.size == 0:
            return np.zeros(3, dtype=np.float32), 0.0

        center_i = (safe_indices[:, 0].astype(np.float32) + window_size / 2.0) % num_yaw_bins
        center_j = safe_indices[:, 1].astype(np.float32) + window_size / 2.0

        theta_y = center_i * a
        theta_y = np.where(theta_y > math.pi, theta_y - 2.0 * math.pi, theta_y)
        theta_p = theta_max - (center_j * a)

        keep = pitch_allowed(theta_p, altitude, target_z)
        if not np.any(keep):
            return np.zeros(3, dtype=np.float32), 0.0
        theta_y, theta_p = theta_y[keep], theta_p[keep]

        cos_p = np.cos(theta_p)
        V_safe = np.stack([
            cos_p * np.cos(theta_y),
            cos_p * np.sin(theta_y),
            np.sin(theta_p),
        ], axis=1)

        dot_goal = np.clip(V_safe @ v_goal, -1.0, 1.0)
        dot_pre = np.clip(V_safe @ v_pre, -1.0, 1.0)

        delta_goal = np.arccos(dot_goal)
        delta_pre = np.arccos(dot_pre)

        w1 = 5.0
        w2 = 3.0
        scores = (w1 * delta_goal) + (w2 * delta_pre)

        best_idx = int(np.argmin(scores))
        v_best = V_safe[best_idx]
        best_delta_goal = float(delta_goal[best_idx])

        if d_goal < 0.5:
            self.r_max = 0.5
            print(f"Distance to goal: {d_goal:.2f}m, setting r_max to 0.5m")
        elif d_goal < 1.0:
            self.r_max = 1.0
            print(f"Distance to goal: {d_goal:.2f}m, setting r_max to 1.0m")
        elif d_goal < 2.5:
            self.r_max = 1.5
            print(f"Distance to goal: {d_goal:.2f}m, setting r_max to 1.5m")
        else:
            self.r_max = 2.0


        if best_delta_goal > a:
            speed = 0.5
        else:
            speed = min(1.0, max(0.3, 0.5 * d_goal))

        return v_best, speed

    def publish_trajectory_setpoint(self, v_best: np.ndarray, speed: float, yaw: float, yaw_rate: float = 0.0):
        v_body = np.asarray(v_best, dtype=np.float32).reshape(-1) * speed
        vx_body, vy_body, vz_body = map(float, v_body)

        vx_enu = math.cos(yaw) * vx_body - math.sin(yaw) * vy_body
        vy_enu = math.sin(yaw) * vx_body + math.cos(yaw) * vy_body
        vz_enu = vz_body

        vx_ned = vy_enu
        vy_ned = vx_enu
        vz_ned = -vz_enu

        msg = TrajectorySetpoint()
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)

        msg.position = [float('nan'), float('nan'), float('nan')]
        msg.acceleration = [float('nan'), float('nan'), float('nan')]
        msg.velocity = [float(vx_ned), float(vy_ned), float(vz_ned)]

        msg.yaw = float('nan')
        msg.yawspeed = enu_yaw_rate_to_ned(yaw_rate)

        self.publisher_trajectory.publish(msg)

    def hold_still(self):
        """
        Command zero velocity while the fused pose is stale.

        Otherwise the 20 Hz heartbeat keeps streaming the last command (often a 0.3 m/s descent).
        """
        with self.setpoint_lock:
            yaw = self.cmd_yaw
        self.set_command(np.zeros(3, dtype=np.float32), 0.0, yaw)

    def on_parameters(self, parameters):
        """Accept a new max_speed_mps (finite, >= 0) while flying; other parameters are left alone."""
        for parameter in parameters:
            if parameter.name == 'max_speed_mps':
                value = float(parameter.value)
                if not math.isfinite(value) or value < 0.0:
                    return SetParametersResult(successful=False, reason='max_speed_mps must be >= 0')
                self.max_speed = value
                self.get_logger().info(f'Speed limit {value:.2f} m/s (0 = none)')
        return SetParametersResult(successful=True)

    def set_command(self, v_best: np.ndarray, speed: float, yaw: float, yaw_rate: float = 0.0):
        with self.setpoint_lock:
            self.cmd_v_best = np.asarray(v_best, dtype=np.float32).copy()
            self.cmd_speed = capped_speed(capped_speed(float(speed), getattr(self, 'max_speed', 0.0)),
                                          getattr(self, 'goal_max_speed', 0.0))
            self.cmd_yaw = float(yaw)
            self.cmd_yaw_rate = float(yaw_rate)

    def offboard_heartbeat_timer_callback(self):
        with self.setpoint_lock:
            v_best = self.cmd_v_best
            speed = self.cmd_speed
            yaw = self.cmd_yaw
            yaw_rate = getattr(self, 'cmd_yaw_rate', 0.0)

        if speed == 0.0:
            # Hovering (between goals, blocked, turning, stale pose): hold the goal height, and the spot
            # where it stopped. Zero velocity alone drifted 0.1 m/s: a drone holding after the mission
            # drifted 1.2 m into a teammate (Gazebo deploy 2026-11-24).
            vz = altitude_hold_speed(getattr(self, 'hold_z', None), self.hold_height())
            here = self.hold_xy_now()
            if here is not None and getattr(self, 'hold_xy', None) is None:
                self.hold_xy = here
            vx, vy = position_hold_velocity(getattr(self, 'hold_xy', None), here)
            c, s = math.cos(yaw), math.sin(yaw)
            v = np.array([c * vx + s * vy, -s * vx + c * vy, vz], dtype=np.float32)
            norm = float(np.linalg.norm(v))
            if norm > 0.0:
                v_best, speed = v / norm, norm
        else:
            self.hold_xy = None
        away = self.separation()
        if away is not None:
            # Back away from a teammate too close, in any phase; hold height meanwhile.
            c, s = math.cos(yaw), math.sin(yaw)
            vz = altitude_hold_speed(getattr(self, 'hold_z', None), self.hold_height())
            v_best = np.array([c * away[0] + s * away[1], -s * away[0] + c * away[1], vz],
                              dtype=np.float32)
            speed = 1.0
        step = self.sidestep_command(yaw)
        if step is not None:
            v_best, speed = step
        if getattr(self, 'leg_axis', None) is None:
            # Keep off walls and furniture (not on straight legs: doors are crossed close to the frame, on the
            # centre line). See wall_keep_off.
            here = self.hold_xy_now() if hasattr(self, 'hold_xy_now') else None
            height = self.hold_height()
            if here is not None and height is not None:
                off = wall_keep_off((here[0], here[1], height), getattr(self, 'map_points', None))
                c, s = math.cos(yaw), math.sin(yaw)
                vb = np.asarray(v_best, dtype=float) * speed
                v_map = np.array([c * vb[0] - s * vb[1], s * vb[0] + c * vb[1], vb[2]])
                if off is not None:
                    v_map = keep_off_command(v_map, *off)
                    self.hold_xy = None      # the hover spot moves with the drone, not back to the wall
                    if not getattr(self, '_keeping_off', False):
                        near = wall_points_near((here[0], here[1], height), self.map_points)
                        gap = float(np.min(np.hypot(near[:, 0] - here[0], near[:, 1] - here[1])))
                        self.get_logger().info(
                            f'Keeping off a wall closer than {WALL_KEEP_M:.1f} m: at ({here[0]:.2f}, '
                            f'{here[1]:.2f}), nearest point {gap:.2f} m, pushed ({off[0][0]:+.2f}, '
                            f'{off[0][1]:+.2f}) at {off[1]:.2f} m/s', throttle_duration_sec=5.0)
                    self._keeping_off = True
                else:
                    self._keeping_off = False
                guarded = without_closing_on_walls(v_map, (here[0], here[1], height),
                                                   getattr(self, 'map_points', None))
                if off is not None or not np.allclose(guarded, v_map):
                    if not np.allclose(guarded, v_map):
                        self.hold_xy = None
                    v_best = np.array([c * guarded[0] + s * guarded[1], -s * guarded[0] + c * guarded[1],
                                       guarded[2]], dtype=np.float32)
                    speed = 1.0
        v_best, speed = self.teammate_guard(v_best, speed, yaw)
        if speed > 0.0 and getattr(self, 'leg_axis', None) is not None:
            # On a straight leg, hold the leg's height actively, as when hovering: the leg's direction
            # alone descended 0.1 m at 0.02 m/s, and a drone stayed at the 1.20 m ceiling beside a lamp it
            # was meant to pass at 1.10 m (Gazebo deploy 2026-11-24).
            v = np.asarray(v_best, dtype=float) * speed
            v[2] += altitude_hold_speed(getattr(self, 'hold_z', None), self.hold_height())
            v_best, speed = v.astype(np.float32), 1.0
        # A hard ceiling, in every phase (see ceiling_capped).
        height = self.hold_height()
        if height is not None and height > MAX_CLIMB_ALTITUDE_M:
            v_best = ceiling_capped(np.asarray(v_best, dtype=float) * speed, height).astype(np.float32)
            speed = 1.0

        self.publish_offboard_heartbeat()
        self.publish_trajectory_setpoint(v_best, speed, yaw, yaw_rate)

    def teammate_guard(self, v_best, speed, yaw):
        """Return (v_best, speed) with any motion closing on a teammate within PEER_STOP_RADIUS_M removed."""
        if speed <= 0.0 or not hasattr(self, 'peer_poses'):
            return v_best, speed
        with self.pose_lock:
            latest = self.latest_pose
        if latest is None or self.now_s() - latest[0] > HOLD_POSE_MAX_AGE_S:
            return v_best, speed
        own = latest[1][4:7]
        peers = self.fresh_peers(own[2])
        if not peers:
            return v_best, speed
        c, s = math.cos(yaw), math.sin(yaw)
        vb = np.asarray(v_best, dtype=float) * speed
        v_map = np.array([c * vb[0] - s * vb[1], s * vb[0] + c * vb[1], vb[2]])
        guarded = without_closing(v_map, own, peers)
        if np.allclose(guarded, v_map):
            self._guarding = False
            self.note_blocked(None, own)
            return v_best, speed
        self.note_blocked(min(peers, key=lambda p: math.dist(p[1][:2], own[:2])), own)
        if not getattr(self, '_guarding', False):
            self.get_logger().info('Not closing on a teammate within '
                                   f'{PEER_STOP_RADIUS_M:.1f} m', throttle_duration_sec=5.0)
        self._guarding = True
        self.hold_xy = None
        v = np.array([c * guarded[0] + s * guarded[1], -s * guarded[0] + c * guarded[1], guarded[2]],
                     dtype=np.float32)
        return v, 1.0

    def note_blocked(self, peer, own):
        """Track how long the teammate guard has blocked this drone; past DEADLOCK_S, start a sidestep."""
        now = self.now_s()
        if getattr(self, 'sidestep', None) is not None:
            return
        if peer is None:
            if now - getattr(self, '_blocked_last', -1e9) > 1.5:     # brief gaps do not reset the count
                self._blocked_since = None
            return
        number, xyz = peer
        if (getattr(self, '_blocked_since', None) is None or getattr(self, '_blocked_peer', None) != number
                or now - getattr(self, '_blocked_last', -1e9) > 1.5):
            self._blocked_since, self._blocked_peer = now, number
        self._blocked_last = now
        own_number = getattr(self, 'own_number', None)
        right_of_way = own_number is not None and number is not None and own_number < number
        if now - self._blocked_since < (DEADLOCK_S if right_of_way else DEADLOCK_YIELDER_S):
            return
        direction = sidestep_direction(own, xyz, getattr(self, 'map_points', None))
        self._blocked_since = now          # nowhere to go: try again after another wait
        if direction is None:
            return
        self.sidestep = (now, direction, number)
        self.get_logger().info(f'Deadlock with drone{number}: stepping aside to let it pass')

    def sidestep_command(self, yaw):
        """Body-frame (v_best, speed) while stepping aside from a deadlock (see note_blocked), else None."""
        step = getattr(self, 'sidestep', None)
        if step is None or getattr(self, 'crashed', None):
            return None
        start, direction, number = step
        elapsed = self.now_s() - start
        here = self.hold_xy_now()
        peer = [xyz for n, xyz in self.fresh_peers() if n == number]
        far = here is None or not peer or math.dist(peer[0][:2], here) >= PEER_YIELD_RADIUS_M
        if elapsed >= SIDESTEP_S + SIDESTEP_WAIT_S or (elapsed >= SIDESTEP_S and far):
            self.sidestep, self._blocked_since, self.hold_xy = None, None, None
            return None
        vz = altitude_hold_speed(getattr(self, 'hold_z', None), self.hold_height())
        if elapsed < SIDESTEP_S:
            self.hold_xy = None
            vx, vy = (float(d) * SEPARATION_SPEED for d in direction)
        else:                               # wait beside the way, holding the spot
            if getattr(self, 'hold_xy', None) is None:
                self.hold_xy = here
            vx, vy = position_hold_velocity(self.hold_xy, here)
        c, s = math.cos(yaw), math.sin(yaw)
        return np.array([c * vx + s * vy, -s * vx + c * vy, vz], dtype=np.float32), 1.0

    def separation(self):
        """Map-frame (vx, vy) away from a teammate too close (see separation_velocity), or None."""
        if not hasattr(self, 'peer_poses') or getattr(self, 'crashed', None):
            return None
        with self.pose_lock:
            latest = self.latest_pose
        if latest is None or self.now_s() - latest[0] > HOLD_POSE_MAX_AGE_S:
            return None
        own = latest[1][4:7]
        away = separation_velocity(own, getattr(self, 'own_number', None), self.fresh_peers(own[2]),
                                   getattr(self, 'leg_axis', None), getattr(self, 'map_points', None))
        if away is not None and not getattr(self, '_separating', False):
            self.get_logger().info('Backing away from a teammate closer than '
                                   f'{SEPARATION_M:.1f} m', throttle_duration_sec=5.0)
        self._separating = away is not None
        return away

    def hold_xy_now(self):
        """Return the latest fused (x, y) if recent enough for the hold loop, else None."""
        with self.pose_lock:
            latest = self.latest_pose
        if latest is None or self.now_s() - latest[0] > HOLD_POSE_MAX_AGE_S:
            return None
        return float(latest[1][4]), float(latest[1][5])

    def hold_height(self):
        """Return the latest fused height if recent enough for the hold loop, else None."""
        with self.pose_lock:
            latest = self.latest_pose
        if latest is None:
            return None
        received, coords = latest
        if self.now_s() - received > HOLD_POSE_MAX_AGE_S:
            return None
        return coords[6]

    def publish_offboard_heartbeat(self):
        offboard_msg = OffboardControlMode()
        offboard_msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        offboard_msg.position = False
        offboard_msg.velocity = True
        offboard_msg.acceleration = False
        offboard_msg.attitude = False
        offboard_msg.body_rate = False
        self.publisher_offboard_mode.publish(offboard_msg)

    def publish_vehicle_command(self, command: int, param1: float = 0.0, param2: float = 0.0):
        msg = VehicleCommand()
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        msg.param1 = param1
        msg.param2 = param2
        msg.command = command
        msg.target_system = command_target_system(self.target_system, self.px4_system_id)
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = True
        self.publisher_vehicle_command.publish(msg)

    def vehicle_attitude_callback(self, msg):
        tilt = tilt_from_px4_quaternion(msg.q)
        if self.crashed or tilt <= TIPPED_OVER_DEG:
            self._tipped_since = None
            return
        now = time.monotonic()
        self._tipped_since = self._tipped_since or now
        if now - self._tipped_since >= TIPPED_OVER_S:
            self.crashed = f'tipped over ({tilt:.0f} deg off level)'
            self.get_logger().error(f'Crashed: {self.crashed}. Stopping the motors (force disarm); '
                                    'no more goals are accepted.')
            for _ in range(3):
                self.publish_vehicle_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 0.0, FORCE_DISARM)

    def vehicle_status_callback(self, msg):
        self.nav_state = msg.nav_state
        self.arming_state = msg.arming_state
        if msg.system_id and msg.system_id != self.px4_system_id:
            self.px4_system_id = int(msg.system_id)
            target = command_target_system(self.target_system, self.px4_system_id)
            self.get_logger().info(
                f'PX4 system id {self.px4_system_id}; commands go to system {target}')

    def execute_callback(self, goal_handle):
        blocked_handle = 0
        setpoint_counter = 0
        # Climb to the goal's height (at most 1.5 m): a fixed 1.5 m climb put the rotors (0.30 m above
        # the reported height) into the ceiling lamps (bottoms at 1.55 m) the room search flies under.
        takeoff_altitude = min(1.5, max(0.8, float(goal_handle.request.z)))
        v_pre = np.array([1.0, 0.0, 0.0], dtype=np.float32)

        target_x = goal_handle.request.x
        target_y = goal_handle.request.y
        target_z = goal_handle.request.z
        self.hold_z = float(target_z)
        # Optional fields (custom_action_interfaces); defaults keep the original behaviour.
        use_yaw = bool(getattr(goal_handle.request, 'use_yaw', False))
        target_yaw = float(getattr(goal_handle.request, 'yaw', 0.0))
        direct = bool(getattr(goal_handle.request, 'direct', False))
        # Per-leg speed from mission control (doors slow, open legs at the profile's search or transit speed).
        self.goal_max_speed = max(0.0, float(getattr(goal_handle.request, 'max_speed', 0.0) or 0.0))

        rate = self.create_rate(10.0)  # 10 Hz synchronized with simulation clock
        result_msg = TargetSetpointCoordinates.Result()

        # --- Phase 1: Arm, Enter Offboard Mode, and Climb to Safe Altitude ---
        while rclpy.ok():
            if goal_handle.is_cancel_requested:
                return self._cancelled(goal_handle, result_msg)
            if self.crashed:
                goal_handle.abort()
                result_msg.result = f'Goal aborted: the drone has crashed ({self.crashed}).'
                return result_msg
            coords = self.get_coords()
            if coords is None:
                self.hold_still()
                rate.sleep()
                continue

            w, y, x, z, u, v, g = coords
            yaw = self.get_yaw(w, y, x, z)

            # Climb straight up (body/ENU Z), slowing near the takeoff height
            self.set_command(np.array([0.0, 0.0, 1.0], dtype=np.float32),
                             takeoff_climb_speed(g, takeoff_altitude), yaw)

            # First at 10 setpoints, then once a second until PX4 reports armed + offboard: a
            # single dropped command (not ready, or misaddressed) used to leave a drone grounded.
            if needs_arm_retry(setpoint_counter, self.arming_state, self.nav_state):
                if setpoint_counter > 10:
                    self.get_logger().warning(
                        f'PX4 not armed in offboard yet (arming_state={self.arming_state}, '
                        f'nav_state={self.nav_state}); re-sending mode and arm',
                        throttle_duration_sec=5.0)
                self.publish_vehicle_command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0)
                self.publish_vehicle_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0)
            setpoint_counter += 1

            feedback_msg = TargetSetpointCoordinates.Feedback()
            feedback_msg.current_x = float(u)
            feedback_msg.current_y = float(v)
            feedback_msg.current_z = float(g)
            goal_handle.publish_feedback(feedback_msg)

            if g >= takeoff_altitude - 0.15:
                self.set_command(np.zeros(3, dtype=np.float32), 0.0, yaw)
                self.get_logger().info(f"Takeoff complete at z={g:.2f}m. Starting 3D-VFH navigation...")
                break

            rate.sleep()

        if direct:
            return self._fly_direct(goal_handle, rate, result_msg, target_x, target_y, target_z,
                                    use_yaw, target_yaw)

        # --- Phase 2: 3D-VFH Obstacle-Avoiding Navigation to Goal ---
        while rclpy.ok():
            if goal_handle.is_cancel_requested:
                return self._cancelled(goal_handle, result_msg)
            if self.crashed:
                goal_handle.abort()
                result_msg.result = f'Goal aborted: the drone has crashed ({self.crashed}).'
                return result_msg
            coords = self.get_coords()
            if coords is None:
                self.hold_still()
                rate.sleep()
                continue

            w, y, x, z, u, v, g = coords
            yaw = self.get_yaw(w, y, x, z)
            drone_target_coords = self.get_target_pos(yaw, target_x, target_y, target_z, u, v, g)

            with self.mutex:
                points = self.octomap_node_points
            peers = self.fresh_peers(g)   # teammates in the air near its height, not wrecks
            # Only teammates with right of way are obstacles; lower-priority ones make room (see
            # separation_velocity). Each treating the other as a wall left three drones stalled round one
            # doorway, every room attempt aborted and failed (Gazebo deploy 2026-11-24).
            obstacles = [xyz for n, xyz in peers if not yields_to_me(getattr(self, 'own_number', None), n)]
            histogram_bins = self.create_histogram(points, u, v, g, yaw, peer_obstacle_points(obstacles))

            vbest, speed = self.select_best_direction(histogram_bins, drone_target_coords, v_pre,
                                                      altitude=g, target_z=target_z)

            if speed > 0.0 and self.must_give_way((u, v, g), body_to_map(vbest, yaw)):
                # Waiting for a teammate is not "blocked": it must not abort the goal.
                self.set_command(np.zeros(3, dtype=np.float32), 0.0, yaw)
                rate.sleep()
                continue

            if speed == 0.0 and not teammate_near((u, v, g), peers):
                blocked_handle += 1
            elif speed > 0.0:
                blocked_handle = 0
            # (Stalled with a teammate near is waiting, not blocked: the mission's leg time limit still applies.)

            self.set_command(vbest, speed, yaw)

            if speed > 0.0:
                v_pre = vbest

            feedback_msg = TargetSetpointCoordinates.Feedback()
            feedback_msg.current_x = float(u)
            feedback_msg.current_y = float(v)
            feedback_msg.current_z = float(g)
            goal_handle.publish_feedback(feedback_msg)

            if (abs(float(drone_target_coords[0])) < 0.1 and
                abs(float(drone_target_coords[1])) < 0.1 and
                abs(float(drone_target_coords[2])) < 0.1):

                # Command zero velocity hover upon arrival
                self.set_command(np.zeros(3, dtype=np.float32), 0.0, yaw)
                return self._finish_goal(goal_handle, rate, result_msg, use_yaw, target_yaw)

            elif blocked_handle > 30:
                self.set_command(np.zeros(3, dtype=np.float32), 0.0, yaw)

                goal_handle.abort()
                result_msg.result = "Goal aborted due to being blocked."
                blocked_handle = 0
                return result_msg

            rate.sleep()

        goal_handle.abort()
        result_msg.result = "Node shutting down."
        return result_msg

    def _cancelled(self, goal_handle, result_msg):
        """Stop and hold where the drone is, and report the goal as cancelled."""
        self.hold_still()
        goal_handle.canceled()
        result_msg.result = 'Goal cancelled; holding position.'
        return result_msg

    def _publish_position_feedback(self, goal_handle, u, v, g):
        feedback_msg = TargetSetpointCoordinates.Feedback()
        feedback_msg.current_x = float(u)
        feedback_msg.current_y = float(v)
        feedback_msg.current_z = float(g)
        goal_handle.publish_feedback(feedback_msg)

    def _finish_goal(self, goal_handle, rate, result_msg, use_yaw, target_yaw, timeout_s=30.0):
        """Optionally turn in place to the goal heading, then succeed."""
        if use_yaw:
            deadline = self.now_s() + timeout_s
            settled_since = None
            while rclpy.ok():
                if goal_handle.is_cancel_requested:
                    return self._cancelled(goal_handle, result_msg)
                coords = self.get_coords()
                if coords is None:
                    self.hold_still()
                    rate.sleep()
                    continue
                w, y, x, z, u, v, g = coords
                yaw = self.get_yaw(w, y, x, z)
                if yaw_settled(yaw, target_yaw):
                    self.set_command(np.zeros(3, dtype=np.float32), 0.0, yaw, 0.0)
                    settled_since = settled_since or self.now_s()
                    if self.now_s() - settled_since >= 0.5:
                        break
                else:
                    settled_since = None
                    self.set_command(np.zeros(3, dtype=np.float32), 0.0, yaw, yaw_rate_toward(yaw, target_yaw))
                self._publish_position_feedback(goal_handle, u, v, g)
                if self.now_s() > deadline:
                    self.set_command(np.zeros(3, dtype=np.float32), 0.0, yaw, 0.0)
                    goal_handle.abort()
                    result_msg.result = f"Goal aborted: heading not reached within {timeout_s:.0f} s."
                    return result_msg
                rate.sleep()
        coords = self.get_coords()
        if coords is not None:
            self.last_goal_xyz = (float(coords[4]), float(coords[5]), float(coords[6]))
        goal_handle.succeed()
        result_msg.result = "Goal reached successfully."
        return result_msg

    def _fly_direct(self, goal_handle, rate, result_msg, target_x, target_y, target_z, use_yaw, target_yaw):
        """Straight, slow leg without 3D-VFH (see guidance.direct_leg_command), e.g. through a door."""
        try:
            return DroneFlight._fly_direct_line(self, goal_handle, rate, result_msg, target_x,
                                                target_y, target_z, use_yaw, target_yaw)
        finally:
            self.leg_axis = None      # separation backs off in any direction again

    def _fly_direct_line(self, goal_handle, rate, result_msg, target_x, target_y, target_z, use_yaw,
                         target_yaw):
        deadline = None
        line_start = None
        square = None
        while rclpy.ok():
            if goal_handle.is_cancel_requested:
                return self._cancelled(goal_handle, result_msg)
            if self.crashed:
                goal_handle.abort()
                result_msg.result = f'Goal aborted: the drone has crashed ({self.crashed}).'
                return result_msg
            coords = self.get_coords()
            if coords is None:
                self.hold_still()
                rate.sleep()
                continue
            w, y, x, z, u, v, g = coords
            yaw = self.get_yaw(w, y, x, z)
            delta = self.get_target_pos(yaw, target_x, target_y, target_z, u, v, g)
            if line_start is None:
                # The line runs from where the previous goal ended (the door approach point) when the
                # drone is still near it; an overshoot from there is steered back onto the line.
                here = np.array([u, v, g], dtype=np.float64)
                last = self.last_goal_xyz
                line_start = (np.asarray(last) if last is not None
                              and np.linalg.norm(np.asarray(last) - here) < 1.0 else here)
                heading = math.atan2(target_y - line_start[1], target_x - line_start[0])
                self.leg_axis = (math.cos(heading), math.sin(heading))
                square = square_yaw(yaw, heading)
                align_until = self.now_s() + 15.0
            if square is not None:
                # Turn square to the doorway before moving (holding position), then hold that yaw.
                if not yaw_settled(yaw, square) and self.now_s() < align_until:
                    self.set_command(np.zeros(3, dtype=np.float32), 0.0, yaw, yaw_rate_toward(yaw, square))
                    self._publish_position_feedback(goal_handle, u, v, g)
                    rate.sleep()
                    continue
                square = None
            if deadline is None:
                deadline = self.now_s() + direct_leg_timeout(float(np.linalg.norm(delta)))
            self._publish_position_feedback(goal_handle, u, v, g)
            if all(abs(float(c)) < 0.1 for c in delta):
                self.set_command(np.zeros(3, dtype=np.float32), 0.0, yaw)
                return self._finish_goal(goal_handle, rate, result_msg, use_yaw, target_yaw)
            if self.now_s() > deadline:
                self.set_command(np.zeros(3, dtype=np.float32), 0.0, yaw)
                goal_handle.abort()
                result_msg.result = "Goal aborted: direct leg timed out."
                return result_msg
            carrot = line_carrot(line_start, (target_x, target_y, target_z), (u, v, g))
            leg_speed = getattr(self, 'goal_max_speed', 0.0) or DIRECT_SPEED_MAX
            slowdown = max(DIRECT_SLOWDOWN_M, 1.2 * leg_speed)
            direction, speed = direct_leg_command(
                self.get_target_pos(yaw, carrot[0], carrot[1], carrot[2], u, v, g), leg_speed, slowdown)
            # Slow down for the goal itself, not for the carrot (which stays a lookahead ahead).
            speed = min(speed, direct_leg_command(delta, leg_speed, slowdown)[1])
            if speed > 0.0 and self.must_give_way((u, v, g), body_to_map(direction, yaw)):
                self.set_command(np.zeros(3, dtype=np.float32), 0.0, yaw)
                deadline += 0.1  # the wait does not count against the leg's time budget
                rate.sleep()
                continue
            self.set_command(direction, speed, yaw)
            rate.sleep()
        goal_handle.abort()
        result_msg.result = "Node shutting down."
        return result_msg

    def goal_callback(self, goal_request):
        self.get_logger().info(
            f"Received target destination request: x={goal_request.x}, y={goal_request.y}, z={goal_request.z}"
        )
        if self.crashed:
            self.get_logger().warning(f'Rejecting navigation goal: the drone has crashed ({self.crashed}).')
            return GoalResponse.REJECT
        with self.mutex:
            obstacle_map = self.octomap_node_points
        if not self.has_usable_obstacle_map(obstacle_map):
            self.get_logger().warning('Rejecting navigation goal: no occupied-cell map snapshot is available.')
            return GoalResponse.REJECT
        if self.get_coords() is None:
            self.get_logger().warning('Rejecting navigation goal: no fresh fused map-frame pose is available.')
            return GoalResponse.REJECT
        self.r_max = 2.0
        return GoalResponse.ACCEPT


def main(args=None):
    rclpy.init(args=args)
    node = DroneFlight()

    executor = MultiThreadedExecutor()
    executor.add_node(node)

    try:
        executor.spin()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
