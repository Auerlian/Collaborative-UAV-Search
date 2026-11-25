"""Publish SLAM orientation with PX4 local XYZ aligned to the generated ENU map."""

from collections import deque
import time

import numpy as np
from scipy.spatial.transform import Rotation

import rclpy
from geometry_msgs.msg import PointStamped, TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from tf2_ros import Buffer, TransformException, TransformListener
from px4_msgs.msg import VehicleLocalPosition

from .slam_pose_math import (HeadingOffset, corrected_pose, level_quaternion_from_px4_heading, map_xy_from_px4_ned,
                              px4_map_yaw, wrap_angle,
                              map_z_from_px4_ned, MAX_TILT_DEG, tilt_deg, transform_matrix)

PX4_RATE_POSE_PERIOD_S = 0.1         # at most 10 Hz (CPU: three adapters)
BASE_LINK_HEIGHT_M = 0.24            # X500 base_link above the frame PX4 reports (gear on the floor at 0)
HEIGHT_BIAS_SMOOTHING = 0.15
HEIGHT_BIAS_GATE_M = 0.25            # a floor reading further off is a table top or a low bed, not the floor
HEIGHT_MATCH_S = 0.15                # a floor reading is compared with PX4's height this close to its stamp
RANGE_SENSOR_HEIGHT_M = 0.19         # downward rangefinder (drone.sdf range_link) above the reported frame
RANGE_SMOOTHING = 0.12               # per 20 Hz reading: about 0.4 s to follow a change
RANGE_GATE_M = 0.12                  # further off: furniture under the drone, not the floor
# The rangefinder's floor is the upper envelope of its readings: furniture only ever shortens the range.
RANGE_UP_WINDOW_S = 5.0              # the bias rises toward this window's median (2 s: noise ratcheted it up) ...
RANGE_UP_PERCENTILE = 50.0           # (furniture never lengthens a reading, so the median is enough)
RANGE_UP_RATE = 0.05                 # ... 5% per 20 Hz reading (about 1 s)
RANGE_UP_MAX_M = 0.6                 # a reading further above the bias is not the floor (noise)
RANGE_DOWN_WINDOW_S = 20.0           # it falls only when this window's upper percentile is below it ...
RANGE_DOWN_PERCENTILE = 90.0
RANGE_DOWN_MPS = 0.005               # ... and at most this fast (PX4's baro drifts over minutes)
RANGE_MIN_READINGS = 10
RANGE_QUIET_S = 2.0                  # the lidar floor plane is used only when the rangefinder is this quiet
RANGE_ON_GROUND_M = 0.3              # lower: nothing can be under the drone, so follow the readings both ways
HEIGHT_BIAS_LIMIT_M = 0.25           # PX4's baro was off by up to 0.21 m (Gazebo deploys 2026-11-24)
HEIGHT_STEADY_MPS = 0.08             # ... and only while the drone is not climbing or descending


def px4_height_at(history, stamp, match=HEIGHT_MATCH_S, steady=HEIGHT_STEADY_MPS):
    """
    Return PX4's raw height at a scan's stamp from [(seconds, z)], or None if no sample is close or it is moving.

    Compared with PX4's current height instead, a scan arriving ~1 s late during a climb read as "lower
    than PX4 thinks", so the corrected height under-read and the drone climbed on: 1.15 to 1.33 m while it
    read 1.22 m (Gazebo deploy 2026-11-24).
    """
    near = [(abs(t - stamp), t, z) for t, z in history if abs(t - stamp) <= 1.0]
    if not near:
        return None
    gap, t, z = min(near)
    if gap > match:
        return None
    window = [(t2, z2) for t2, z2 in history if abs(t2 - t) <= 0.5]
    if len(window) >= 2:
        (t0, z0), (t1, z1) = window[0], window[-1]
        if t1 > t0 and abs(z1 - z0) / (t1 - t0) > steady:
            return None
    return z


def updated_height_bias(bias, measured_z, px4_z, smoothing=HEIGHT_BIAS_SMOOTHING, gate=HEIGHT_BIAS_GATE_M):
    """Return PX4's height bias after one floor reading, or the old bias if the reading is implausible."""
    error = measured_z - px4_z
    if abs(error - bias) > gate:
        return bias
    return (1.0 - smoothing) * bias + smoothing * error


def clamped_bias(bias, limit=HEIGHT_BIAS_LIMIT_M):
    return float(min(max(bias, -limit), limit))


class FloorEnvelope:
    """
    PX4's height bias from the downward rangefinder, following the floor and never the furniture.

    Gating each reading against the current bias let the bias follow a surface that changed height gradually
    under the drone (a tilted beam sliding down the side of furniture): drone1 went from -0.05 to -0.46 m in
    3 s, then every floor reading was 0.4 m off the gate and rejected for its last 160 s. It flew at a true
    1.40-1.59 m reading 1.15 m into a lamp (Gazebo run 220006-9bce). Furniture only ever shortens the range,
    so the floor is the upper envelope: the bias rises quickly toward the last 5 s's median and falls only
    when the last 20 s's 90th percentile is below it, slowly, within PX4's plausible baro error.
    """

    def __init__(self):
        self.readings = deque()
        self.last_stamp = None

    def update(self, bias, stamp, implied_bias, above_floor=None):
        """
        Return the new bias after one reading: implied_bias = (height the range gives) - PX4 height.

        above_floor (the height the range gives): on the ground the bias follows the readings both ways.
        """
        if self.last_stamp is not None and stamp < self.last_stamp:
            self.readings.clear()                    # the clock went back (simulation reset)
        dt = 0.0 if self.last_stamp is None else min(max(stamp - self.last_stamp, 0.0), 1.0)
        self.last_stamp = stamp
        self.readings.append((stamp, float(implied_bias)))
        while stamp - self.readings[0][0] > RANGE_DOWN_WINDOW_S:
            self.readings.popleft()
        recent = [e for t, e in self.readings if stamp - t <= RANGE_UP_WINDOW_S]
        if len(recent) < RANGE_MIN_READINGS:
            return clamped_bias(bias)
        if above_floor is not None and above_floor < RANGE_ON_GROUND_M:
            return clamped_bias(bias + RANGE_UP_RATE * (float(np.median(recent)) - bias))
        up = float(np.percentile(recent, RANGE_UP_PERCENTILE))
        if up > bias:
            bias += RANGE_UP_RATE * (min(up, bias + RANGE_UP_MAX_M) - bias)
        elif stamp - self.readings[0][0] >= 0.75 * RANGE_DOWN_WINDOW_S:
            top = float(np.percentile([e for _, e in self.readings], RANGE_DOWN_PERCENTILE))
            if top < bias:
                bias += max(top - bias, -RANGE_DOWN_MPS * dt)
        return clamped_bias(bias)




def yaw_turned(q_xyzw, ned_heading_change):
    """Return the orientation turned about map z by a PX4 heading change (NED, clockwise)."""
    turn = Rotation.from_euler('z', -float(ned_heading_change))
    return (turn * Rotation.from_quat(q_xyzw)).as_quat()


def _transform_matrix(message: TransformStamped):
    t = message.transform.translation
    q = message.transform.rotation
    return transform_matrix([t.x, t.y, t.z], [q.x, q.y, q.z, q.w])


def heading_offset(node) -> float:
    """The node's learned PX4 heading offset (radians; 0 until learned)."""
    learned = getattr(node, 'heading_offset', None)
    return learned.value() if learned is not None else 0.0


def learn_heading_offset(self, map_to_base, tilt) -> None:
    """
    Learn SLAM's heading minus PX4's while SLAM is healthy: level, where PX4 says the drone is (0.3 m), and
    the drone not turning (SLAM's pose is ~1 s late).
    """
    history = self.__dict__.get('heading_history')
    position = self.latest_px4_position
    if (self.latest_px4_heading is None or position is None or not history or tilt > MAX_TILT_DEG
            or np.hypot(map_to_base[0, 3] - position[0], map_to_base[1, 3] - position[1]) > 0.3):
        return
    now = time.monotonic()
    recent = [h for t, h in history if now - t <= 1.5]
    if len(recent) < 2 or max(abs(wrap_angle(h - recent[-1])) for h in recent) > np.radians(3.0):
        return
    slam_yaw = Rotation.from_matrix(map_to_base[:3, :3]).as_euler('ZYX')[0]
    offsets = self.__dict__.setdefault('heading_offset', HeadingOffset())
    before = len(offsets.samples)
    offsets.add(slam_yaw, px4_map_yaw(self.latest_px4_heading))
    if before < HeadingOffset.MIN_SAMPLES <= len(offsets.samples):
        if hasattr(self, 'get_logger'):
            self.get_logger().info(f'PX4 heading is {np.degrees(offsets.value()):+.1f} deg off the map (learned from '
                               'SLAM): corrected from now on')


class SlamPoseAdapter(Node):
    """Join timestamped KISS odometry to backend map-to-odom TF corrections."""

    def __init__(self):
        super().__init__('slam_pose_adapter')
        self.declare_parameter('odom_topic', '/drone1/kiss/odometry')
        self.declare_parameter('output_topic', '/mission_planner/drone1/slam_pose')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('base_frame', 'drone1/base_link')
        self.declare_parameter('max_correction_age_s', 2.0)
        self.declare_parameter('px4_local_position_topic', '')
        self.declare_parameter('floor_height_topic', '')   # base_link above the floor, from the SLAM backend
        self.declare_parameter('range_topic', '')          # downward rangefinder (drone.sdf range_link)
        # On: under CPU load (YOLO, three SLAMs) SLAM poses came every 2-3 s, and drone_flight held height on a
        # pose that old: it overshot to 1.6-1.8 m, then dived to 0.4 m, until each drone hit something (Gazebo run
        # 040439, all three lost). Position is PX4's anyway; with this on, every pose's yaw is PX4's heading too
        # (turning SLAM's ~1 s late orientation made the yaw jump back and forth during turns, 2026-11-24).
        self.declare_parameter('px4_rate_pose_hz', 10.0)   # poses between SLAM's, from PX4 (0: off)
        self.declare_parameter('map_origin_x', 0.0)
        self.declare_parameter('map_origin_y', 0.0)
        self.declare_parameter('map_origin_z', 0.0)
        self.declare_parameter('px4_height_max_age_s', 0.5)
        self.declare_parameter('require_px4_position', False)
        # Backward-compatible parameter name; it now requires fresh XYZ, not only z.
        self.declare_parameter('require_px4_height', False)
        self.odom_topic = self.get_parameter('odom_topic').value
        self.output_topic = self.get_parameter('output_topic').value
        self.map_frame = self.get_parameter('map_frame').value
        self.base_frame = self.get_parameter('base_frame').value
        self.max_correction_age_s = float(self.get_parameter('max_correction_age_s').value)
        self.px4_local_position_topic = self.get_parameter('px4_local_position_topic').value
        self.map_origin_x = float(self.get_parameter('map_origin_x').value)
        self.map_origin_y = float(self.get_parameter('map_origin_y').value)
        self.map_origin_z = float(self.get_parameter('map_origin_z').value)
        self.px4_height_max_age_s = float(self.get_parameter('px4_height_max_age_s').value)
        self.require_px4_position = bool(self.get_parameter('require_px4_position').value)
        self.require_px4_position |= bool(self.get_parameter('require_px4_height').value)
        if not np.isfinite(self.max_correction_age_s) or self.max_correction_age_s <= 0:
            raise ValueError('max_correction_age_s must be positive and finite')
        if (not np.isfinite([self.map_origin_x, self.map_origin_y, self.map_origin_z]).all()
                or not np.isfinite(self.px4_height_max_age_s)
                or self.px4_height_max_age_s <= 0):
            raise ValueError('PX4 position origin and age limit must be finite; age limit must be positive')
        if self.require_px4_position and not self.px4_local_position_topic:
            raise ValueError('require_px4_position needs px4_local_position_topic')
        self.latest_px4_position = None
        self.latest_px4_position_variance = None
        self.latest_px4_heading = None
        self.heading_offset = HeadingOffset()      # PX4's heading is a steady few degrees off the map
        self.heading_history = deque(maxlen=40)    # (monotonic s, PX4 heading): no offset sample while turning
        self.attitude_fallbacks = 0
        self.px4_position_received_monotonic = None
        self.px4_subscription = None
        if self.px4_local_position_topic:
            self.px4_subscription = self.create_subscription(
                VehicleLocalPosition, self.px4_local_position_topic,
                self.on_px4_local_position, qos_profile_sensor_data)
        self.tf_buffer = Buffer(cache_time=rclpy.duration.Duration(seconds=10.0))
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.publisher = self.create_publisher(Odometry, self.output_topic, qos_profile_sensor_data)
        self.height_bias = 0.0
        hz = float(self.get_parameter('px4_rate_pose_hz').value)
        self.px4_rate_period = 1.0 / hz if hz > 0 else 0.0
        floor_topic = self.get_parameter('floor_height_topic').value
        if floor_topic:
            self.create_subscription(PointStamped, floor_topic, self.on_floor_height, 10)
        range_topic = self.get_parameter('range_topic').value
        if range_topic:
            self.create_subscription(LaserScan, range_topic, self.on_range, qos_profile_sensor_data)
        self.subscription = self.create_subscription(
            Odometry, self.odom_topic, self.on_odometry, qos_profile_sensor_data)
        self.rejected = 0

    def on_odometry(self, msg):
        if msg.header.frame_id.lstrip('/') == self.map_frame.lstrip('/'):
            # Already corrected: accepting it here would apply map->odom twice.
            self.reject('input odometry is already in the map frame')
            return
        if msg.child_frame_id.lstrip('/') != self.base_frame.lstrip('/'):
            self.reject(f'unexpected odometry child frame {msg.child_frame_id!r}')
            return
        try:
            # Backend corrections are refreshed at keyframe cadence rather
            # than for every KISS scan. Resolve the latest map->odom transform,
            # then bound how far its stamp is from this odometry sample.
            tf = self.tf_buffer.lookup_transform(
                self.map_frame, msg.header.frame_id, rclpy.time.Time())
            odom_ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
            tf_ns = tf.header.stamp.sec * 1_000_000_000 + tf.header.stamp.nanosec
            correction_age = abs(odom_ns - tf_ns) / 1_000_000_000
            # Static TF is timeless and conventionally carries stamp zero.
            if tf_ns != 0 and correction_age > self.max_correction_age_s:
                raise ValueError(f'map correction is {correction_age:.3f}s from odometry stamp')
            map_to_base = corrected_pose(_transform_matrix(tf), transform_matrix(
                [msg.pose.pose.position.x, msg.pose.pose.position.y, msg.pose.pose.position.z],
                [msg.pose.pose.orientation.x, msg.pose.pose.orientation.y,
                 msg.pose.pose.orientation.z, msg.pose.pose.orientation.w]))
        except (TransformException, ValueError) as exc:
            self.reject(str(exc))
            return

        result = Odometry()
        result.header = msg.header
        result.header.frame_id = self.map_frame
        result.child_frame_id = self.base_frame
        p = map_to_base[:3, 3]
        px4_position_variance = None
        if self.px4_local_position_topic:
            age = (float('inf') if self.px4_position_received_monotonic is None else
                   time.monotonic() - self.px4_position_received_monotonic)
            if self.latest_px4_position is None or age > self.px4_height_max_age_s:
                if self.require_px4_position:
                    self.reject(f'PX4 local position unavailable or stale ({age:.3f}s)')
                    return
            else:
                p = np.asarray(self.latest_px4_position, dtype=float)
                px4_position_variance = self.latest_px4_position_variance
        q = Rotation.from_matrix(map_to_base[:3, :3]).as_quat()
        tilt = tilt_deg(map_to_base[:3, :3])
        learn_heading_offset(self, map_to_base, tilt)
        if getattr(self, 'px4_rate_period', 0.0) > 0 and self.latest_px4_heading is not None:
            # The same yaw as the PX4-rate poses in between: SLAM's is ~1 s late (see px4_rate_pose_hz).
            q = level_quaternion_from_px4_heading(self.latest_px4_heading, heading_offset(self))
        if tilt > MAX_TILT_DEG:
            # SLAM has diverged (Gazebo deploy 2026-11-23: KISS-ICP put drones upside down while PX4 flew them
            # level). Flying on that heading breaks navigation: use PX4's heading, level, or drop the pose.
            heading = self.latest_px4_heading
            age = (float('inf') if self.px4_position_received_monotonic is None else
                   time.monotonic() - self.px4_position_received_monotonic)
            if heading is None or age > self.px4_height_max_age_s:
                self.reject(f'SLAM attitude implausible (tilt {tilt:.0f} deg) and no fresh PX4 heading')
                return
            q = level_quaternion_from_px4_heading(heading, heading_offset(self))
            self.attitude_fallbacks += 1
            if self.attitude_fallbacks == 1 or self.attitude_fallbacks % 200 == 0:
                self.get_logger().warning(
                    f'SLAM attitude implausible (tilt {tilt:.0f} deg): using the PX4 heading, level '
                    f'({self.attitude_fallbacks} poses so far)')
        result.pose.pose.position.x, result.pose.pose.position.y, result.pose.pose.position.z = map(float, p)
        (result.pose.pose.orientation.x, result.pose.pose.orientation.y,
         result.pose.pose.orientation.z, result.pose.pose.orientation.w) = map(float, q)
        result.pose.covariance = list(msg.pose.covariance)
        if px4_position_variance is not None:
            result.pose.covariance[0] = px4_position_variance[0]
            result.pose.covariance[7] = px4_position_variance[1]
            result.pose.covariance[14] = px4_position_variance[2]
        result.twist = msg.twist
        self.publisher.publish(result)
        # For the PX4-rate poses in between (see on_px4_local_position).
        self.last_slam = (np.asarray(q, dtype=float), self.latest_px4_heading, time.monotonic(),
                          list(result.pose.covariance))

    def on_px4_local_position(self, msg):
        self.px4_position_received_monotonic = time.monotonic()
        north, east, down = float(msg.x), float(msg.y), float(msg.z)
        eph, epv = float(msg.eph), float(msg.epv)
        if (not msg.xy_valid or not msg.z_valid
                or not np.isfinite([north, east, down]).all()):
            self.latest_px4_position = None
            return
        heading = float(msg.heading)
        self.latest_px4_heading = heading if np.isfinite(heading) else None
        if self.latest_px4_heading is not None:
            self.__dict__.setdefault('heading_history', deque(maxlen=40)).append((time.monotonic(), heading))
        x, y = map_xy_from_px4_ned(self.map_origin_x, self.map_origin_y, north, east)
        z = map_z_from_px4_ned(self.map_origin_z, down)
        self.latest_px4_raw_z = z
        now = self.get_clock().now().nanoseconds * 1e-9
        self.__dict__.setdefault('raw_z_history', deque(maxlen=200)).append((now, z))
        # Corrected by the floor the lidar sees (see on_floor_height): baro drifted 0.1-0.2 m in flight.
        self.latest_px4_position = (x, y, z + getattr(self, 'height_bias', 0.0))
        self.latest_px4_position_variance = tuple(
            sigma * sigma if np.isfinite(sigma) and sigma > 0 else 0.25
            for sigma in (eph, eph, epv)
        )
        self.publish_between_slam_poses()

    def publish_between_slam_poses(self):
        """
        Publish a pose at PX4's rate: its position, and SLAM's last orientation turned by its heading.

        Poses at SLAM's rate came every ~0.4 s on the ThinkBook (light lidar): 0.4 m stale at 1 m/s,
        so the drones were held to 0.3 m/s. With PX4 height fusion the position is PX4's anyway.
        """
        last = getattr(self, 'last_slam', None)
        now = time.monotonic()
        if (last is None or self.latest_px4_position is None or self.latest_px4_heading is None
                or getattr(self, 'px4_rate_period', PX4_RATE_POSE_PERIOD_S) <= 0
                or now - getattr(self, 'last_px4_rate_publish', 0.0) < self.px4_rate_period):
            return
        _, _, _, covariance = last
        q = level_quaternion_from_px4_heading(self.latest_px4_heading, heading_offset(self))
        result = Odometry()
        result.header.stamp = self.get_clock().now().to_msg()
        result.header.frame_id = self.map_frame
        result.child_frame_id = self.base_frame
        result.pose.pose.position.x, result.pose.pose.position.y, result.pose.pose.position.z = map(
            float, self.latest_px4_position)
        (result.pose.pose.orientation.x, result.pose.pose.orientation.y,
         result.pose.pose.orientation.z, result.pose.pose.orientation.w) = map(float, q)
        result.pose.covariance = covariance
        self.publisher.publish(result)
        self.last_px4_rate_publish = now

    def on_floor_height(self, msg):
        """Learn PX4's height bias from base_link's height above the floor in a lidar scan."""
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        last_range = getattr(self, 'last_range_monotonic', None)
        if last_range is not None and time.monotonic() - last_range < RANGE_QUIET_S:
            return          # the rangefinder sees the floor: the largest plane below may be a bed top
        raw = px4_height_at(list(getattr(self, 'raw_z_history', [])), stamp)
        if raw is None:
            return
        measured = float(msg.point.z) - BASE_LINK_HEIGHT_M
        before = getattr(self, 'height_bias', 0.0)
        self.height_bias = clamped_bias(updated_height_bias(before, measured, raw))
        if getattr(self, 'floor_readings', 0) == 0:
            self.get_logger().info(f'height from the floor: PX4 bias {self.height_bias:+.2f} m')
        self.floor_readings = getattr(self, 'floor_readings', 0) + 1

    def on_range(self, msg):
        """
        Learn PX4's height bias from the downward rangefinder where it sees the floor (20 Hz).

        PX4's baro height wandered +-0.15 m in flight; the space between furniture tops and the lamps is
        0.20 m (Gazebo deploys 2026-11-24). The floor is the upper envelope of the readings (FloorEnvelope):
        furniture under the drone only shortens them and is ignored.
        """
        if not msg.ranges:
            return
        r = float(msg.ranges[0])
        if not np.isfinite(r) or r < msg.range_min or r > msg.range_max:
            return
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        # Steady flight only: climbing, PX4's height lags the range and the bias crept up to its +0.25 m
        # limit, so drone3 flew 0.25 m low into a door frame (Gazebo run 223704-95c4).
        raw = px4_height_at(list(getattr(self, 'raw_z_history', [])), stamp, match=0.1)
        if raw is None:
            return
        self.last_range_monotonic = time.monotonic()
        envelope = self.__dict__.setdefault('floor_envelope', FloorEnvelope())
        implied = r - RANGE_SENSOR_HEIGHT_M - raw
        before = getattr(self, 'height_bias', 0.0)
        self.height_bias = envelope.update(before, stamp, implied, r - RANGE_SENSOR_HEIGHT_M)
        used = abs(implied - before) <= 0.05
        self.range_readings = getattr(self, 'range_readings', 0) + 1
        self.range_used = getattr(self, 'range_used', 0) + int(used)
        if self.range_readings in (1, 500) or self.range_readings % 3000 == 0:
            self.get_logger().info(
                f'rangefinder: PX4 height bias {self.height_bias:+.2f} m, floor seen in '
                f'{self.range_used}/{self.range_readings} readings')

    def reject(self, reason):
        self.rejected += 1
        if self.rejected == 1 or self.rejected % 100 == 0:
            self.get_logger().warning(f'dropped {self.rejected} SLAM poses; latest reason: {reason}')


def main(args=None):
    rclpy.init(args=args)
    node = SlamPoseAdapter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
