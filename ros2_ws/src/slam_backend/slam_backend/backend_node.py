import rclpy
from rclpy.node import Node
from dataclasses import dataclass
import time
from collections import deque
import numpy as np
import gtsam
from drone_measurements.msg import Keyframe as KeyframeMsg
from sensor_msgs_py import point_cloud2
from sensor_msgs.msg import PointCloud2
from geometry_msgs.msg import PointStamped, PoseStamped, TransformStamped
from nav_msgs.msg import Path
from std_msgs.msg import Header
from scipy.spatial.transform import Rotation as R
from tf2_ros import TransformBroadcaster
import open3d as o3d
from scipy.spatial import KDTree
from std_srvs.srv import Empty

@dataclass(slots=True)
class Keyframe:
    kf_id: int
    gtsam_key: int                     # gtsam.symbol('a', kf_id) produces an int key
    T_odom: np.ndarray                 # 4x4 float64 transformation matrix
    points: np.ndarray                 # (N, 3) downsampled point cloud
    ring_key: np.ndarray               # 1D Ring Key vector for fast KD-Tree lookup
    scan_context: np.ndarray           # 2D Scan Context matrix for yaw alignment/verification
    stamp: float
    last_T_map: np.ndarray | None = None
    cached_points_map: np.ndarray | None = None
    roll_pitch: tuple | None = None    # PX4's roll and pitch when the scan was taken (see level_pose)
    px4_xyz: tuple | None = None       # PX4's map position then (see off_px4)

def ros_pose_to_matrix(pose_msg) -> np.ndarray:
    T = np.eye(4, dtype=np.float64)
    q = pose_msg.orientation
    T[:3, :3] = R.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
    T[:3, 3] = [pose_msg.position.x, pose_msg.position.y, pose_msg.position.z]
    return T

def matrix_to_gtsam(T: np.ndarray) -> gtsam.Pose3:
    return gtsam.Pose3(T)


def odometry_parent(keyframe_ids, keyframe_id, in_graph):
    """
    Return the newest earlier keyframe id already in the graph, or None for a robot's first.

    The odometry factor normally links keyframe N to N - 1. After a tumble the processors flood
    keyframes and one can be lost (2026-11-23 tb_mission_5: keyframe 65 arrived without 64 and
    the backend died with KeyError: 64, taking every drone's map correction with it). T_odom is
    the robot's odometry pose, so the factor to any earlier keyframe is still a valid constraint.
    """
    earlier = [k for k in keyframe_ids if k < keyframe_id and in_graph(k)]
    return max(earlier) if earlier else None


def map_scan_pose(map_to_odom, odom_pose):
    """
    Return the map pose of a scan taken between keyframes, or None before the robot's first keyframe.

    Keyframes alone gave OctoMap one scan per metre flown, so a short PX4 flight left a map of
    fragments (tb_px4_1: 3 scans). Scans in between are placed with the robot's latest
    map -> odom correction; they are not re-placed after a loop closure (keyframes are).
    """
    if map_to_odom is None:
        return None
    return map_to_odom @ odom_pose


def floor_height(points_base, rotation_map_base, min_points=40):
    """
    Return the drone's height above the floor seen in a keyframe scan, or None if no floor is seen.

    KISS-ICP drifts in height along corridors: the walls do not fix z and the floor is seen only
    ahead. Replaying one SLAM-card flight gave 1.07 m of vertical error (and 4000 map cells below
    the floor) where the live run, which dropped more scans, gave 0.16 m. The floor is flat in
    these worlds, so its height in the scan is an absolute measurement of z.

    The scan is levelled with the keyframe's attitude (its roll and pitch stay within 3 degrees of
    the truth), and the floor is the largest horizontal plane below the drone. It is seen from
    the ground too, so the first keyframe (held by the spawn prior) sets the floor height.
    """
    points = np.asarray(points_base, dtype=np.float64).reshape((-1, 3))
    level = points @ np.asarray(rotation_map_base, dtype=np.float64).T
    below = level[level[:, 2] < -0.05]
    if len(below) < min_points:
        return None
    # The largest plane below a drone in a small room is often a wall: set walls aside and look
    # again (Gazebo deploy 2026-11-23: a drone hovering 1.4 m up was never given its floor).
    for _ in range(4):
        if len(below) < min_points:
            return None
        cloud = o3d.geometry.PointCloud()
        cloud.points = o3d.utility.Vector3dVector(below)
        plane, inliers = cloud.segment_plane(distance_threshold=0.05, ransac_n=3, num_iterations=200)
        if len(inliers) < min_points:
            return None
        normal = np.asarray(plane[:3]) / np.linalg.norm(plane[:3])
        if abs(normal[2]) >= 0.98:
            return float(-np.mean(below[inliers, 2]))
        below = np.delete(below, inliers, axis=0)
    return None


def floor_prior(guess, floor_z, height, gate=0.5):
    """
    Return the map z a floor sighting implies for a keyframe, or None to skip it.

    The sighting is skipped when it disagrees with the odometry guess by more than the gate,
    which is far more than drift between two keyframes: the plane is then a table or a bed.
    """
    if height is None or floor_z is None:
        return None
    z = floor_z + height
    return z if abs(z - guess) <= gate else None


MAX_TILT_DEG = 30.0           # drones in these missions fly below ~15 deg; KISS-ICP that diverges passes this
MAX_SPEED_MPS = 3.0           # they fly at most 1.2 m/s
MAX_TURN_DEG_S = 120.0
MAP_DELAY_S = 2.0             # scans wait this long before entering the map, so a divergence caught late is dropped
                              # (not longer: 3D-VFH steers by this map, and 4 s at 0.67 m/s is 2.7 m unseen)


def implausible_attitude(T_odom) -> float | None:
    """
    Return the tilt in degrees if a keyframe's odometry attitude is implausible for flight, else None.

    A multirotor in these missions never tilts past MAX_TILT_DEG. KISS-ICP that says otherwise has
    diverged, or the drone has crashed: in the Gazebo deploy of 2026-11-23 it put two drones
    upside down (roll -146 and -170 deg) while PX4 flew them level, and their scans, inserted at
    those attitudes, sprayed the shared OctoMap above the roof and under the floor.
    """
    up = float(np.clip(np.asarray(T_odom)[2, 2], -1.0, 1.0))
    tilt = float(np.degrees(np.arccos(up)))
    return tilt if tilt > MAX_TILT_DEG else None


def implausible_motion(previous, current) -> str | None:
    """
    Return why the motion between two (stamp seconds, T_odom) poses is implausible for flight, else None.

    Gazebo deploy 2026-11-23: a diverging KISS-ICP flooded keyframes 0.3 s apart that jumped
    1.8 m and turned 56 deg (6 m/s, 180 deg/s) while the tilt hovered around the threshold.
    """
    (t0, a), (t1, b) = previous, current
    dt = t1 - t0
    if dt <= 0.0:
        return None
    metres = float(np.linalg.norm(np.asarray(b)[:3, 3] - np.asarray(a)[:3, 3]))
    turn = float(np.degrees(R.from_matrix(np.asarray(a)[:3, :3].T @ np.asarray(b)[:3, :3]).magnitude()))
    if metres > 0.5 and metres / dt > MAX_SPEED_MPS:
        return f'moved {metres:.1f} m in {dt:.1f} s'
    if turn > 20.0 and turn / dt > MAX_TURN_DEG_S:
        return f'turned {turn:.0f} deg in {dt:.1f} s'
    return None


NED_TO_ENU = np.array([[0.0, 1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, -1.0]])
FRD_TO_FLU = np.diag([1.0, -1.0, -1.0])
PX4_ATTITUDE_MAX_AGE_S = 0.5
PX4_ATTITUDE_MAX_ERROR_DEG = 25.0


def px4_rotation(q_wxyz) -> np.ndarray:
    """Map (ENU) from body (FLU) rotation, as the SLAM poses use, from a PX4 attitude (FRD to NED)."""
    w, x, y, z = (float(v) for v in q_wxyz)
    return NED_TO_ENU @ R.from_quat([x, y, z, w]).as_matrix() @ FRD_TO_FLU


def px4_roll_pitch(q_wxyz) -> tuple:
    """Roll and pitch (radians, ENU map / FLU body, as the SLAM poses use) from a PX4 attitude."""
    _, pitch, roll = R.from_matrix(px4_rotation(q_wxyz)).as_euler('ZYX')
    return float(roll), float(pitch)


PX4_POSE_MAX_GAP_S = 0.3    # a scan placed with PX4's pose uses a sample at most this far from its stamp


def nearest_pose(history, stamp, max_gap=PX4_POSE_MAX_GAP_S):
    """Return the 4x4 pose in history [(t, xyz, rotation)] nearest to stamp, or None if none is close."""
    if not history:
        return None
    t, xyz, rotation = min(history, key=lambda entry: abs(entry[0] - stamp))
    if abs(t - stamp) > max_gap or rotation is None:
        return None
    pose = np.eye(4)
    pose[:3, :3], pose[:3, 3] = rotation, xyz
    return pose


def level_pose(pose, roll_pitch):
    """
    Return the pose with SLAM's position and yaw, and PX4's roll and pitch.

    Gazebo deploy 2026-11-23 with the light lidar: KISS-ICP put drone3 17-20 deg off level for its
    whole flight while PX4 measured 0.3 deg. Under the divergence threshold, but over 8 m of lidar
    range that is 2.5 m of height error, which sprayed occupied cells below the floor. PX4's roll
    and pitch come from the IMU's gravity reference and do not drift.
    """
    if roll_pitch is None:
        return pose
    pose = np.array(pose, dtype=np.float64)
    yaw = R.from_matrix(pose[:3, :3]).as_euler('ZYX')[0]
    pose[:3, :3] = R.from_euler('ZYX', [yaw, roll_pitch[1], roll_pitch[0]]).as_matrix()
    return pose


# PX4 checks SLAM across (its height is checked with the floor: baro drifted 0.5-0.9 m on 2026-11-23). In Gazebo
# runs 103611 and 111826 PX4 was within 0.08 m of the truth across, while two of three SLAMs drifted to 2-3 m and
# 67 deg: the old 3 m limit let every scan of that drift into the shared map (25-30% of its occupied cells were
# more than 0.5 m from any real surface, 40% of those outside the building).
PX4_MAX_XY_ERROR_M = 0.6
PX4_MAX_YAW_ERROR_DEG = 10.0      # SLAM's heading against PX4's, corrected by its learned offset ...
PX4_MAX_RAW_YAW_ERROR_DEG = 20.0  # ... or raw, before the offset is learned (PX4 reads ~5.5 deg off the map)
FLOOR_MAX_CORRECTION_M = 1.5      # a scan whose floor is further off than this is misplaced, not corrected
FLOOR_OFFSET_MAX_AGE_S = 10.0     # how long a floor correction carries over to scans that see no floor
DISAGREE_QUARANTINE_S = 1.5       # under MAP_DELAY_S: a drifting robot's held scans are dropped, never inserted


class HeadingOffset:
    """SLAM's map heading minus PX4's for one robot, learned while the two agree (a robust median)."""

    WINDOW, MIN_SAMPLES, MAX_SAMPLE_DEG = 120, 8, 20.0

    def __init__(self):
        self.samples = deque(maxlen=self.WINDOW)

    def add(self, sample: float) -> None:
        sample = float((sample + np.pi) % (2 * np.pi) - np.pi)
        if abs(np.degrees(sample)) <= self.MAX_SAMPLE_DEG:
            self.samples.append(sample)

    def value(self):
        return float(np.median(self.samples)) if len(self.samples) >= self.MIN_SAMPLES else None


def yaw_of(pose) -> float:
    return float(R.from_matrix(np.asarray(pose)[:3, :3]).as_euler('ZYX')[0])


def px4_map_position(origin, north, east, down) -> tuple:
    """PX4 local NED position as a map (ENU) position, PX4's origin being the robot's spawn."""
    return (float(origin[0] + east), float(origin[1] + north), float(origin[2] - down))


def off_px4(pose, px4, yaw_offset=None) -> str | None:
    """
    Return how a scan's map pose disagrees with PX4, else None. px4: PX4's position (x, y, z), or its 4x4 pose
    nearest the scan's stamp, whose heading is checked too (turned by yaw_offset, the robot's learned offset).
    """
    if px4 is None:
        return None
    px4 = np.asarray(px4, dtype=float)
    xyz = px4[:3, 3] if px4.shape == (4, 4) else px4
    delta = np.asarray(pose)[:3, 3] - xyz
    horizontal = float(np.hypot(delta[0], delta[1]))
    if horizontal > PX4_MAX_XY_ERROR_M:
        return f'{horizontal:.1f} m across from the PX4 position'
    if px4.shape == (4, 4):
        turned = yaw_of(px4) + (yaw_offset or 0.0)
        error = abs(np.degrees((yaw_of(pose) - turned + np.pi) % (2 * np.pi) - np.pi))
        if error > (PX4_MAX_YAW_ERROR_DEG if yaw_offset is not None else PX4_MAX_RAW_YAW_ERROR_DEG):
            return f'heading {error:.0f} deg off PX4\'s'
    return None


def floor_offset(pose, points, floor_z) -> float | None:
    """
    Return how far to raise a scan placed at this pose so the floor in it sits at floor_z.

    None if the scan shows no floor. Gazebo deploy 2026-11-23: KISS-ICP under-read every takeoff
    with the light lidar, placing the drones 0.5-1.2 m too low, and their scans put 900 cells
    under the floor. The backend's floor factor ignores sightings over 0.5 m off its estimate, so
    it never corrected them. The floor is flat in these worlds, so the floor in the scan fixes
    the height directly.
    """
    if floor_z is None:
        return None
    height = floor_height(points, np.asarray(pose)[:3, :3])
    if height is None:
        return None
    return float(floor_z + height - np.asarray(pose)[2, 3])


def raised(pose, offset):
    """Return the pose raised by offset metres."""
    pose = np.array(pose, dtype=np.float64)
    pose[2, 3] += offset
    return pose


def tilt_between(rotation, roll_pitch) -> float:
    """Degrees between the up axis of a rotation and the up axis PX4's roll and pitch give."""
    up = np.asarray(rotation)[:3, 2]
    px4_up = R.from_euler('ZYX', [0.0, roll_pitch[1], roll_pitch[0]]).as_matrix()[:, 2]
    return float(np.degrees(np.arccos(np.clip(up @ px4_up, -1.0, 1.0))))


def kf_robot(node, kf):
    """The robot a keyframe belongs to."""
    for robot, keyframes in node.keyframes.items():
        if keyframes.get(kf.kf_id) is kf:
            return robot
    return None


class MapGate:
    """
    Hold map insertions for MAP_DELAY_S and drop those of a robot found to have diverged.

    A divergence is only recognised a keyframe or two after it starts; holding insertions back
    lets the scans from those seconds be dropped instead of spraying the shared OctoMap.
    A diverged robot stays quarantined: its odometry frame is wrong from then on.
    """

    def __init__(self, delay_s: float = MAP_DELAY_S):  # noqa: D107
        self.delay = delay_s
        self.items = []          # (stamp seconds, robot, item)
        self.quarantined = {}    # robot -> stamp seconds of the divergence

    def hold(self, robot, stamp, item):
        self.items.append((float(stamp), robot, item))

    def quarantine(self, robot, stamp):
        self.quarantined.setdefault(robot, float(stamp))

    def tainted(self, robot, stamp) -> bool:
        since = self.quarantined.get(robot)
        return since is not None and float(stamp) >= since - self.delay

    def release(self, now) -> list:
        """Items old enough to insert; tainted ones are dropped."""
        ready, kept = [], []
        for stamp, robot, item in self.items:
            if self.tainted(robot, stamp):
                continue
            (ready if stamp + self.delay <= now else kept).append((stamp, robot, item))
        self.items = kept
        return [item for _, _, item in ready]


KEYFRAME_QUEUE_DEPTH = 100  # was 10: three tumbling drones send bursts of keyframes


def np_unflatten_array(array, shape):
    """Reshape a 1D numpy array into the specified shape."""
    return array.reshape(shape)

class SlamBackendNode(Node):
    """Example node that publishes messages and listens for incoming messages."""

    def __init__(self):
        super().__init__('slam_backend')
        
        self.keyframes: dict[str, dict[int, Keyframe]] = {
            'drone1':{},
            'drone2':{},
            'drone3':{}}
        self.robot_ids = {'drone1': 'a', 'drone2': 'b', 'drone3': 'c'}  # Add more robot IDs as needed
        self.count_since_last_loop_closure = 0
        self.octomap_cloud_pub = self.create_publisher(PointCloud2, '/octomap_cloud_in', 50)
        self.gate = MapGate()          # map insertions wait, and diverged robots are quarantined (see diverged)
        self.last_pose = {}            # robot -> (stamp seconds, T_odom) of the last plausible pose
        self.create_timer(0.5, self._release_map)
        # PX4 attitude per robot ("drone1=/fmu/out/vehicle_attitude"): map scans take PX4's roll and pitch
        self.px4_attitude = {}         # robot -> (receipt seconds, (roll, pitch))
        self._attitude_subscriptions = []
        self.px4_position = {}         # robot -> (receipt seconds, map xyz)
        self.px4_rotations = {}        # robot -> latest PX4 attitude as a map-from-body rotation
        self.px4_poses = {}            # robot -> recent (seconds, map xyz, rotation): scans of a diverged robot
        self.disagree_since = {}       # robot -> stamp its scans first disagreed with PX4
        for entry in [t for t in self.declare_parameter('px4_position_topics', ['']).value if t]:
            from px4_msgs.msg import VehicleLocalPosition
            from rclpy.qos import qos_profile_sensor_data
            robot, topic = entry.split('=', 1)
            self._attitude_subscriptions.append(self.create_subscription(
                VehicleLocalPosition, topic,
                lambda message, robot=robot: self._px4_position(robot, message),
                qos_profile_sensor_data))
        topics = [t for t in self.declare_parameter('px4_attitude_topics', ['']).value if t]
        if topics:
            from px4_msgs.msg import VehicleAttitude
            from rclpy.qos import qos_profile_sensor_data
            for entry in topics:
                robot, topic = entry.split('=', 1)
                self._attitude_subscriptions.append(self.create_subscription(
                    VehicleAttitude, topic,
                    lambda message, robot=robot: self._px4_attitude(robot, message),
                    qos_profile_sensor_data))
        self.octomap_reset_client = self.create_client(Empty, '/octomap_server/reset')
        self._octomap_replay_keyframes = []
        self._octomap_replay_index = 0
        self._octomap_replay_timer = None
        self._last_octomap_stamp_ns = 0
        self._last_octomap_reset_time = float('-inf')
        self._octomap_reset_pending = False
        # Keyframes produced before octomap_server subscribes (see send_or_hold_keyframe).
        self._octomap_waiting = []
        self.create_timer(1.0, self._flush_waiting_octomap)
        default_spawns = {
            'drone1': [0.0, 0.0, 0.0, 0.0],
            'drone2': [20.0, 0.0, 0.0, 0.0],
            'drone3': [10.0, float(10.0 * np.sqrt(3.0)), 0.0, 0.0],
        }
        self.spawn_transforms: dict[str, np.ndarray] = {}
        for robot_id, default_xyzyaw in default_spawns.items():
            xyzyaw = np.asarray(
                self.declare_parameter(f'{robot_id}_spawn', default_xyzyaw).value,
                dtype=np.float64,
            )
            if xyzyaw.shape != (4,) or not np.all(np.isfinite(xyzyaw)):
                raise ValueError(
                    f'{robot_id}_spawn must contain four finite values: [x, y, z, yaw]'
                )
            transform = np.eye(4, dtype=np.float64)
            transform[:3, :3] = R.from_euler('z', xyzyaw[3]).as_matrix()
            transform[:3, 3] = xyzyaw[:3]
            self.spawn_transforms[robot_id] = transform

        # Floor sightings fix z only: rotation and x, y are left free (sigma 1 km).
        self.floor_noise = gtsam.noiseModel.Diagonal.Sigmas(
            np.array([1e3, 1e3, 1e3, 1e3, 1e3, 0.05], dtype=float))
        self.floor_z: dict[str, float] = {}
        prior_sigmas = np.array([1e-4, 1e-4, 1e-4, 1e-4, 1e-4, 1e-4], dtype=float)
        self.prior_noise = gtsam.noiseModel.Diagonal.Sigmas(prior_sigmas)

        # KISS-ICP's x, y and attitude hold to a few cm and degrees, but its height drifts up to
        # 1 m along corridors (see floor_height). With z as certain as x and y, the floor factors
        # could only correct height by tilting keyframes, which bent the path 0.6 m sideways
        # (tb_slam_replay_floor). A loose z lets the floor set the height on its own.
        odom_sigmas = np.array([0.02, 0.02, 0.05, 0.05, 0.05, 0.25], dtype=float)
        self.odom_noise = gtsam.noiseModel.Diagonal.Sigmas(odom_sigmas)

        loop_sigmas = np.array([0.05, 0.05, 0.1, 0.1, 0.1, 0.1], dtype=float)
        base_loop_noise = gtsam.noiseModel.Diagonal.Sigmas(loop_sigmas)
        self.loop_noise = gtsam.noiseModel.Robust.Create(
            gtsam.noiseModel.mEstimator.Huber.Create(1.345),
            base_loop_noise,
        )

        # self.graph = gtsam.NonlinearFactorGraph()

        self.isam = gtsam.ISAM2()
        self.current_estimate = gtsam.Values()
        self.tf_broadcast = TransformBroadcaster(self)
        self.latest_map_to_odom: dict[str, np.ndarray] = {}
        self.tf_broadcast_timer = self.create_timer(0.1, self.broadcast_latest_corrections)

        # self.path_publisher = self.create_publisher(Path, '/map/drone1/path', 10)
        self.cloud_publisher = self.create_publisher(PointCloud2, '/map/cloud', 10)
        self.global_map_points = np.empty((0, 3), dtype=np.float64)
        self.map_dirty = False
        self.map_publish_timer = self.create_timer(2.0, self.publish_global_map)
        self.subscription = self.create_subscription(
            KeyframeMsg,
            "keyframe_result",
            self.keyframe_callback,
            KEYFRAME_QUEUE_DEPTH,
        )
        self.map_scan_subscription = self.create_subscription(
            KeyframeMsg, '/map_scan', self.map_scan_callback, 10)
        self.path_publishers = {
            'drone1': self.create_publisher(Path, '/map/drone1/path', 10),
            'drone2': self.create_publisher(Path, '/map/drone2/path', 10),
            'drone3': self.create_publisher(Path, '/map/drone3/path', 10),
        }
        self.paths: dict[str, Path] = {robot_id: Path() for robot_id in self.keyframes}
      
    def keyframe_callback(self, message):
        """Add one keyframe; a bad or out-of-order keyframe is dropped instead of killing SLAM."""
        robot_id, keyframe_id = message.robot_id, message.keyframe_id
        self.get_logger().debug(f'Received keyframe {keyframe_id} from {robot_id}')
        if robot_id not in self.keyframes:
            self.get_logger().warn(f'Ignoring keyframe from unknown robot {robot_id!r}.')
            return
        if keyframe_id in self.keyframes[robot_id]:
            self.get_logger().warn(f'Ignoring duplicate keyframe {keyframe_id} from {robot_id}.')
            return
        stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
        if self.diverged(robot_id, ros_pose_to_matrix(message.pose), stamp):
            return
        try:
            self._add_keyframe(message)
        except Exception as exc:  # noqa: BLE001 - one keyframe must never stop the backend
            key = gtsam.symbol(self.robot_ids[robot_id], keyframe_id)
            if not self.current_estimate.exists(key):
                self.keyframes[robot_id].pop(keyframe_id, None)
            self.get_logger().error(
                f'Dropped keyframe {keyframe_id} from {robot_id}: {type(exc).__name__}: {exc}')

    def _px4_attitude(self, robot, message):
        now = self.get_clock().now().nanoseconds * 1e-9
        self.px4_attitude[robot] = (now, px4_roll_pitch(message.q))
        self.px4_rotations[robot] = px4_rotation(message.q)

    def _px4_position(self, robot, message):
        if not (message.xy_valid and message.z_valid) or robot not in self.spawn_transforms:
            self.px4_position.pop(robot, None)
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        origin = self.spawn_transforms[robot][:3, 3]
        self.px4_position[robot] = (now, px4_map_position(origin, message.x, message.y, message.z))
        self.px4_poses.setdefault(robot, deque(maxlen=100)).append(
            (now, self.px4_position[robot][1], self.px4_rotations.get(robot)))

    def px4_xyz(self, robot_id):
        """PX4's latest map position for the robot, or None if there is none fresh."""
        latest = getattr(self, 'px4_position', {}).get(robot_id)
        if latest is None or self.get_clock().now().nanoseconds * 1e-9 - latest[0] > PX4_ATTITUDE_MAX_AGE_S:
            return None
        return latest[1]

    def yaw_offset(self, robot_id):
        """The robot's learned PX4 heading offset, else the fleet's median (radians), else None."""
        offsets = self.__dict__.setdefault('heading_offsets', {})
        own = offsets.get(robot_id)
        if own is not None and own.value() is not None:
            return own.value()
        known = [o.value() for o in offsets.values() if o.value() is not None]
        return float(np.median(known)) if known else None

    def place_scan(self, robot_id, pose, points, px4_xyz, stamp, floor_robot=None):
        """
        Return the scan's map pose with its height set by the floor it sees, or None if misplaced.

        A scan that shows no floor takes the robot's latest floor correction. Misplaced: the floor
        is more than FLOOR_MAX_CORRECTION_M off, or the pose is grossly off PX4's position; that
        lasting DISAGREE_QUARANTINE_S quarantines the robot.
        """
        if not hasattr(self, 'floor_offsets'):
            self.floor_offsets = {}       # robot -> (stamp, metres) of its latest floor correction
        offset = floor_offset(pose, points, getattr(self, 'floor_z', {}).get(floor_robot or robot_id))
        yaw_offset = self.yaw_offset(robot_id) if hasattr(self, 'yaw_offset') else None
        reason = off_px4(pose, px4_xyz, yaw_offset)
        if offset is not None and abs(offset) > FLOOR_MAX_CORRECTION_M:
            reason = reason or f'its floor is {-offset:+.2f} m off'
        if reason is None:
            self.disagree_since.pop(robot_id, None)
            if px4_xyz is not None and np.asarray(px4_xyz).shape == (4, 4):     # learn PX4's heading offset
                self.__dict__.setdefault('heading_offsets', {}).setdefault(robot_id, HeadingOffset()).add(
                    yaw_of(pose) - yaw_of(px4_xyz))
            if offset is not None:
                self.floor_offsets[robot_id] = (stamp, offset)
            else:
                latest = self.floor_offsets.get(robot_id)
                offset = latest[1] if latest and stamp - latest[0] <= FLOOR_OFFSET_MAX_AGE_S else 0.0
            return raised(pose, offset)
        since = self.disagree_since.setdefault(robot_id, stamp)
        if stamp - since >= DISAGREE_QUARANTINE_S and robot_id not in self.gate.quarantined:
            self.gate.quarantine(robot_id, since)
            self.get_logger().error(
                f'{robot_id}: SLAM pose misplaced ({reason}) for {stamp - since:.0f} s: drifted. '
                'Kept out of the map for the rest of the mission.')
        return None

    def roll_pitch(self, robot_id):
        """PX4's latest roll and pitch for the robot, or None if there is none fresh."""
        latest = getattr(self, 'px4_attitude', {}).get(robot_id)
        if latest is None:
            return None
        if self.get_clock().now().nanoseconds * 1e-9 - latest[0] > PX4_ATTITUDE_MAX_AGE_S:
            return None
        return latest[1]

    def diverged(self, robot_id, T_odom, stamp) -> bool:
        """True if this robot is quarantined, or its odometry (attitude or motion) is implausible now."""
        if not hasattr(self, 'gate'):   # nodes built without __init__ (unit tests)
            self.gate, self.last_pose = MapGate(), {}
        if robot_id in self.gate.quarantined:
            return True
        tilt = implausible_attitude(T_odom)
        reason = f'tilt {tilt:.0f} deg' if tilt is not None else None
        level = self.roll_pitch(robot_id) if hasattr(self, 'px4_attitude') else None
        if reason is None and level is not None:
            px4_tilt = tilt_between(np.eye(3), level)
            if px4_tilt > MAX_TILT_DEG:     # PX4 itself says the drone is tipping over: a real crash
                reason = f'PX4 attitude tilt {px4_tilt:.0f} deg'
        if reason is None and level is not None:
            map_to_odom = getattr(self, 'latest_map_to_odom', {}).get(robot_id)
            rotation = np.asarray(T_odom)[:3, :3]
            if map_to_odom is not None:
                rotation = np.asarray(map_to_odom)[:3, :3] @ rotation
            off = tilt_between(rotation, level)
            if off > PX4_ATTITUDE_MAX_ERROR_DEG:
                reason = f'{off:.0f} deg off the PX4 attitude'
        if reason is None and robot_id in self.last_pose:
            reason = implausible_motion(self.last_pose[robot_id], (stamp, T_odom))
        if reason is None:
            self.last_pose[robot_id] = (stamp, T_odom)
            return False
        self.gate.quarantine(robot_id, stamp)
        self.get_logger().error(
            f'{robot_id}: SLAM odometry implausible ({reason}): diverged or crashed. Its keyframes and scans '
            f'from {MAP_DELAY_S:.0f} s before now on are kept out of the map for the rest of the mission.')
        return True

    def map_scan_callback(self, message):
        """Send a scan taken between keyframes to OctoMap, placed with the latest correction."""
        stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
        robot = message.robot_id
        self._publish_floor_height(message)
        if robot in self.keyframes and self.diverged(robot, ros_pose_to_matrix(message.pose), stamp):
            # Its SLAM has diverged, but the drone flies on PX4 (Gazebo deploys 2026-11-24: within 0.05 m of
            # the truth). Without its scans the map froze once all three had diverged, and 3D-VFH flew the
            # drones into a kitchen it had never mapped. Place them with PX4's pose instead.
            self._map_scan_from_px4(message, stamp)
            return
        pose = map_scan_pose(self.latest_map_to_odom.get(message.robot_id), ros_pose_to_matrix(message.pose))
        if (pose is None or self._octomap_replay_timer is not None or self._octomap_reset_pending
                or self.octomap_cloud_pub.get_subscription_count() == 0):
            return
        points = point_cloud2.read_points_numpy(
            message.downsampled_cloud, field_names=('x', 'y', 'z'), skip_nans=True)
        pose = level_pose(pose, self.roll_pitch(message.robot_id))
        # PX4's pose nearest the scan (position and heading), else its latest position.
        px4 = nearest_pose(getattr(self, 'px4_poses', {}).get(message.robot_id), stamp)
        pose = self.place_scan(message.robot_id, pose, points,
                               px4 if px4 is not None else self.px4_xyz(message.robot_id), stamp)
        if pose is None:
            return
        self.gate.hold(message.robot_id, stamp, ('scan', pose, points))

    def _publish_floor_height(self, message):
        """
        Publish base_link's height above the floor seen in this scan (levelled with PX4's roll and pitch).

        PX4's barometric height drifted 0.1-0.2 m in flight (Gazebo deploys 2026-11-24): drones held at a
        1.20 m ceiling by it were truly at 1.27-1.38 m, and struck lamps hanging to 1.55 m. The pose adapter
        corrects PX4's height with this (independent of SLAM, so it holds after a divergence too).
        """
        level = self.roll_pitch(message.robot_id)
        if level is None:
            return
        points = point_cloud2.read_points_numpy(
            message.downsampled_cloud, field_names=('x', 'y', 'z'), skip_nans=True)
        height = floor_height(points, R.from_euler('ZYX', [0.0, level[1], level[0]]).as_matrix())
        if height is None:
            return
        pubs = self.__dict__.setdefault('floor_height_pubs', {})
        if message.robot_id not in pubs:
            pubs[message.robot_id] = self.create_publisher(PointStamped, f'/{message.robot_id}/floor_height', 10)
        out = PointStamped()
        out.header = message.header
        out.header.frame_id = f'{message.robot_id}/base_link'
        out.point.z = float(height)
        pubs[message.robot_id].publish(out)

    def _map_scan_from_px4(self, message, stamp):
        robot = message.robot_id
        pose = nearest_pose(getattr(self, 'px4_poses', {}).get(robot), stamp)
        if (pose is None or self._octomap_replay_timer is not None or self._octomap_reset_pending
                or self.octomap_cloud_pub.get_subscription_count() == 0):
            return
        points = point_cloud2.read_points_numpy(
            message.downsampled_cloud, field_names=('x', 'y', 'z'), skip_nans=True)
        offset = self.yaw_offset(robot)
        if offset is not None:          # PX4's heading is a steady few degrees off the map: turn it back
            pose = pose.copy()
            pose[:3, :3] = R.from_euler('z', offset).as_matrix() @ pose[:3, :3]
        key = f'{robot}/px4'   # its own key: the SLAM quarantine does not apply to these
        pose = self.place_scan(key, pose, points, None, stamp, floor_robot=robot)
        if pose is not None and key not in self.gate.quarantined:
            # Straight in, not held back: PX4's pose does not diverge, and 3D-VFH needs the map now.
            self.send_points_to_octomap(pose, points, self.next_octomap_stamp())

    def _add_keyframe(self, message):
        kf_message = Keyframe(
            kf_id=message.keyframe_id,
            gtsam_key= gtsam.symbol(self.robot_ids[message.robot_id], message.keyframe_id),
            T_odom=ros_pose_to_matrix(message.pose),
            points=point_cloud2.read_points_numpy(message.downsampled_cloud, field_names=("x", "y", "z"), skip_nans=True),
            ring_key=np.asarray(message.scan_key, dtype=np.float32),
            scan_context=np.asarray(message.scan_context, dtype=np.float32).reshape(
                (message.scan_context_rows, message.scan_context_cols)),
            stamp=message.header.stamp.sec + message.header.stamp.nanosec * 1e-9,
            roll_pitch=self.roll_pitch(message.robot_id),
            px4_xyz=self.px4_xyz(message.robot_id),
        )
        self.keyframes[message.robot_id][message.keyframe_id] = kf_message
        self.graph_update(message.robot_id, message.keyframe_id)
        
    def graph_update(self, robot_id: str, keyframe_id: int):
        """Process a specific keyframe for a given robot."""
        new_factor = gtsam.NonlinearFactorGraph()
        new_values = gtsam.Values()
        parent_id = odometry_parent(
            self.keyframes[robot_id], keyframe_id,
            lambda k: self.current_estimate.exists(self.keyframes[robot_id][k].gtsam_key))
        if parent_id is not None and parent_id != keyframe_id - 1:
            self.get_logger().warn(
                f'{robot_id}: keyframe {keyframe_id} linked to {parent_id} '
                f'({keyframe_id - parent_id - 1} missing)')
        if parent_id is None:
            # Add prior factor for the robot's first keyframe (normally 0)
            kf = self.keyframes[robot_id][keyframe_id]
            T_map_0 = self.spawn_transforms[robot_id] @ kf.T_odom
            pose_map_0 = matrix_to_gtsam(T_map_0)
            new_factor.add(gtsam.PriorFactorPose3(kf.gtsam_key, pose_map_0, self.prior_noise))
            new_values.insert(kf.gtsam_key, pose_map_0)
        else:
            # Add odometry factor from the newest earlier keyframe in the graph
            kf_prev = self.keyframes[robot_id][parent_id]
            kf_curr = self.keyframes[robot_id][keyframe_id]
            T_prev = matrix_to_gtsam(kf_prev.T_odom)
            T_curr = matrix_to_gtsam(kf_curr.T_odom)
            T_relative = T_prev.between(T_curr)
            new_factor.add(gtsam.BetweenFactorPose3(kf_prev.gtsam_key, kf_curr.gtsam_key, T_relative, self.odom_noise))
            # new_values.insert(kf_curr.gtsam_key, T_curr)
            T_map_prev = self.current_estimate.atPose3(kf_prev.gtsam_key)
            T_map_curr_guess = T_map_prev.compose(T_relative)
            new_values.insert(kf_curr.gtsam_key, T_map_curr_guess)
        kf = self.keyframes[robot_id][keyframe_id]
        self.add_floor_factor(robot_id, kf, new_factor, new_values.atPose3(kf.gtsam_key))
        position_before_update = np.asarray(
            new_values.atPose3(kf.gtsam_key).translation()
        )
        loop_detected = self.loop_closure(robot_id, keyframe_id, new_factor, new_values)
        self.isam.update(new_factor, new_values)
        self.current_estimate = self.isam.calculateEstimate()
        position_after_update = np.asarray(
            self.current_estimate.atPose3(kf.gtsam_key).translation()
        )
        loop_jump = np.linalg.norm(position_after_update - position_before_update)
        reset_octomap = (
            loop_detected
            and loop_jump >= 0.25
            and not self._octomap_reset_pending
            and time.monotonic() - self._last_octomap_reset_time >= 30.0
        )
        for active_robot, keyframes in self.keyframes.items():
            if keyframes:
                self.publish_correction(active_robot, max(keyframes))
        self.update_global_map(robot_id, keyframe_id, loop_detected)
        self.map_dirty = True
        if parent_id is None or loop_detected:
            self.publish_global_map()
        self.publish_optimized_map(robot_id, keyframe_id, loop_detected)
        if reset_octomap:
            self.reset_octomap_and_replay()
        else:
            self.gate.hold(robot_id, kf.stamp, ('keyframe', kf))

    def add_floor_factor(self, robot_id, kf, new_factor, guess):
        """Hold a keyframe's map height to the floor it sees (the first sighting sets the floor)."""
        height = floor_height(kf.points, guess.rotation().matrix())
        if height is None:
            return
        z = float(guess.translation()[2])
        if robot_id not in self.floor_z:
            self.floor_z[robot_id] = z - height
            self.get_logger().info(f'{robot_id}: floor at z = {self.floor_z[robot_id]:.2f} m in map')
            return
        target = floor_prior(z, self.floor_z[robot_id], height)
        if target is None:
            return
        translation = np.asarray(guess.translation(), dtype=float)
        translation[2] = target
        new_factor.add(gtsam.PriorFactorPose3(
            kf.gtsam_key, gtsam.Pose3(guess.rotation(), translation), self.floor_noise))

    @staticmethod
    def scan_context_distance(
        scan_context_a: np.ndarray,
        scan_context_b: np.ndarray,
    ) -> tuple[float, int]:
        """Return the minimum cosine distance and its circular column shift."""
        best_distance = float('inf')
        best_shift = 0
        for shift in range(scan_context_a.shape[1]):
            shifted = np.roll(scan_context_a, shift, axis=1)
            norm_a = np.linalg.norm(shifted, axis=0)
            norm_b = np.linalg.norm(scan_context_b, axis=0)
            valid = (norm_a > 0) & (norm_b > 0)
            if not np.any(valid):
                distance = 1.0
            else:
                dot = np.sum(shifted[:, valid] * scan_context_b[:, valid], axis=0)
                similarities = dot / (norm_a[valid] * norm_b[valid])
                distance = 1.0 - np.mean(np.clip(similarities, 0.0, 1.0))
            if distance < best_distance:
                best_distance = float(distance)
                best_shift = shift
        return best_distance, best_shift

    def loop_closure(self, robot_id: str, keyframe_id: int, new_factor: gtsam.NonlinearFactorGraph, new_values: gtsam.Values) -> bool:
        if self.count_since_last_loop_closure < 4:
            self.count_since_last_loop_closure += 1
            return False  # Skip loop closure for the first 4 keyframes
        candidates = [
            kf
            for other_robot, robot_keyframes in self.keyframes.items()
            for kf in robot_keyframes.values()
            if (other_robot != robot_id or kf.kf_id < (keyframe_id - 19))
            and not self.gate.tainted(other_robot, kf.stamp)   # never close a loop on a diverged robot's scans
        ]
        if not candidates:
            return False

        kd_tree = KDTree([kf.ring_key for kf in candidates])
        k = min(5, len(candidates))
        top_5_indices = np.atleast_1d(
            kd_tree.query(self.keyframes[robot_id][keyframe_id].ring_key, k=k)[1]
        )
        matches = []
        for idx in top_5_indices:
            candidate_kf = candidates[int(idx)]
            candidate_sc = candidate_kf.scan_context
            current_sc = self.keyframes[robot_id][keyframe_id].scan_context
            distance, shift = self.scan_context_distance(current_sc, candidate_sc)
            matches.append((distance, shift))
        index = int(np.argmin([distance for distance, _ in matches]))
        distance, best_shift = matches[index]
        if distance < 0.2:
            candidate_kf = candidates[int(top_5_indices[index])]
            candidate_points = candidate_kf.points
            current_points = self.keyframes[robot_id][keyframe_id].points
            if candidate_points.size == 0 or current_points.size == 0:
                self.get_logger().warn(f"Empty point cloud for loop closure between keyframe {keyframe_id} and candidate {candidate_kf.kf_id}.")
                return False
            source_pcd = o3d.geometry.PointCloud()
            source_pcd.points = o3d.utility.Vector3dVector(current_points)
            target_pcd = o3d.geometry.PointCloud()
            target_pcd.points = o3d.utility.Vector3dVector(candidate_points)
            yaw = best_shift * (2.0 * np.pi / current_sc.shape[1])
            trans_init = np.eye(4)
            trans_init[:3, :3] = R.from_euler('z', yaw).as_matrix()
            current_key = self.keyframes[robot_id][keyframe_id].gtsam_key
            current_pose = new_values.atPose3(current_key)
            candidate_pose = self.current_estimate.atPose3(candidate_kf.gtsam_key)
            trans_init[2, 3] = float(
                current_pose.translation()[2] - candidate_pose.translation()[2]
            )
            reg_coarse = o3d.pipelines.registration.registration_icp(
                source_pcd, target_pcd, 1.5, trans_init,
                o3d.pipelines.registration.TransformationEstimationPointToPoint()
            )
            reg_p2p = o3d.pipelines.registration.registration_icp(
                source_pcd, target_pcd, 0.4, reg_coarse.transformation,
                o3d.pipelines.registration.TransformationEstimationPointToPoint()
            )

            est_dist = np.linalg.norm(
                current_pose.translation() - candidate_pose.translation()
            )
            if reg_p2p.fitness > 0.75 and reg_p2p.inlier_rmse < 0.10 and est_dist < 5.0:
                T_relative = reg_p2p.transformation
                new_factor.add(gtsam.BetweenFactorPose3(
                    candidate_kf.gtsam_key,
                    self.keyframes[robot_id][keyframe_id].gtsam_key,
                    matrix_to_gtsam(T_relative),
                    self.loop_noise
                ))
                self.count_since_last_loop_closure = 0  # Reset the counter after a successful loop closure
                self.get_logger().info(f"Loop closure added between keyframe {keyframe_id} and candidate {candidate_kf.kf_id}.")
                return True  # Loop closure added successfully
                
        return False  # No valid loop closure found


    
    def next_octomap_stamp(self):
        """Return a timestamp strictly newer than the previous OctoMap update."""
        stamp = self.get_clock().now().to_msg()
        stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        stamp_ns = max(stamp_ns, self._last_octomap_stamp_ns + 1_000_000)
        stamp.sec = stamp_ns // 1_000_000_000
        stamp.nanosec = stamp_ns % 1_000_000_000
        self._last_octomap_stamp_ns = stamp_ns
        return stamp

    def reset_octomap_and_replay(self):
        """Reset OctoMap, then replay all optimized keyframes in timestamp order."""
        if self._octomap_replay_timer is not None:
            self._octomap_replay_timer.cancel()
            self._octomap_replay_timer = None

        self._octomap_reset_pending = True
        future = self.octomap_reset_client.call_async(Empty.Request())
        future.add_done_callback(self._on_octomap_reset)

    def _on_octomap_reset(self, future):
        exception = future.exception()
        if exception is not None:
            self._octomap_reset_pending = False
            self.get_logger().error(f"Failed to reset OctoMap: {exception}")
            return

        self._octomap_reset_pending = False
        self._last_octomap_reset_time = time.monotonic()
        self._octomap_replay_keyframes = sorted(
            (kf for robot, robot_keyframes in self.keyframes.items() for kf in robot_keyframes.values()
             if not self.gate.tainted(robot, kf.stamp)),
            key=lambda kf: kf.stamp,
        )
        self._octomap_replay_index = 0
        if not self._octomap_replay_keyframes:
            return
        self._octomap_replay_timer = self.create_timer(
            0.02,
            self._replay_next_octomap_keyframe,
        )

    def _replay_next_octomap_keyframe(self):
        replay_batch_size = 5
        replay_end = min(
            self._octomap_replay_index + replay_batch_size,
            len(self._octomap_replay_keyframes),
        )
        while self._octomap_replay_index < replay_end:
            kf = self._octomap_replay_keyframes[self._octomap_replay_index]
            self.send_keyframe_to_octomap(kf, self.next_octomap_stamp())
            self._octomap_replay_index += 1

        if self._octomap_replay_index >= len(self._octomap_replay_keyframes):
            self._octomap_replay_timer.cancel()
            self._octomap_replay_timer = None


    def publish_optimized_map(self, robot_id: str, keyframe_id: int, loop_detected: bool):
        """Publish the updated optimized drone paths."""
        stamp = self.get_clock().now().to_msg()
        if loop_detected:
            for path_robot_id, drone_keyframes in self.keyframes.items():
                pose_matrices = [
                    self.current_estimate.atPose3(kf.gtsam_key).matrix()
                    for _, kf in sorted(drone_keyframes.items())
                    if self.current_estimate.exists(kf.gtsam_key)
                ]
                path = Path()
                path.header.stamp = stamp
                path.header.frame_id = 'map'

                if pose_matrices:
                    pose_matrices = np.stack(pose_matrices)
                    rot_stack = pose_matrices[:, :3, :3]
                    quaternions = R.from_matrix(rot_stack).as_quat()
                    for pose_matrix, quaternion in zip(pose_matrices, quaternions):
                        pose = PoseStamped()
                        pose.header.stamp = stamp
                        pose.header.frame_id = 'map'
                        pose.pose.position.x = float(pose_matrix[0, 3])
                        pose.pose.position.y = float(pose_matrix[1, 3])
                        pose.pose.position.z = float(pose_matrix[2, 3])
                        pose.pose.orientation.x = float(quaternion[0])
                        pose.pose.orientation.y = float(quaternion[1])
                        pose.pose.orientation.z = float(quaternion[2])
                        pose.pose.orientation.w = float(quaternion[3])
                        path.poses.append(pose)

                self.paths[path_robot_id] = path
                self.path_publishers[path_robot_id].publish(path)
        else:
            kf = self.keyframes[robot_id][keyframe_id]
            pose_matrix = self.current_estimate.atPose3(kf.gtsam_key).matrix()
            quaternion = R.from_matrix(pose_matrix[:3, :3]).as_quat()
            pose = PoseStamped()
            pose.header.stamp = stamp
            pose.header.frame_id = 'map'
            pose.pose.position.x = float(pose_matrix[0, 3])
            pose.pose.position.y = float(pose_matrix[1, 3])
            pose.pose.position.z = float(pose_matrix[2, 3])
            pose.pose.orientation.x = float(quaternion[0])
            pose.pose.orientation.y = float(quaternion[1])
            pose.pose.orientation.z = float(quaternion[2])
            pose.pose.orientation.w = float(quaternion[3])

            path = self.paths[robot_id]
            path.header.stamp = stamp
            path.header.frame_id = 'map'
            path.poses.append(pose)
            self.path_publishers[robot_id].publish(path)

    def update_global_map(self, robot_id: str, keyframe_id: int, loop_detected: bool):
        """Incrementally update the map, rebuilding cached poses after loop closure."""
        if loop_detected:
            transformed_clouds = []
            translation_threshold = 0.01
            rotation_threshold = np.deg2rad(0.5)

            for robot_keyframes in self.keyframes.values():
                for kf in robot_keyframes.values():
                    if not self.current_estimate.exists(kf.gtsam_key):
                        continue

                    pose_matrix = self.current_estimate.atPose3(kf.gtsam_key).matrix()
                    pose_moved = kf.last_T_map is None
                    if kf.last_T_map is not None:
                        translation_delta = np.linalg.norm(
                            pose_matrix[:3, 3] - kf.last_T_map[:3, 3]
                        )
                        rotation_delta = R.from_matrix(
                            kf.last_T_map[:3, :3].T @ pose_matrix[:3, :3]
                        ).magnitude()
                        pose_moved = (
                            translation_delta > translation_threshold
                            or rotation_delta > rotation_threshold
                        )

                    if pose_moved:
                        points = np.asarray(kf.points).reshape((-1, 3))
                        kf.cached_points_map = (
                            points @ pose_matrix[:3, :3].T + pose_matrix[:3, 3]
                        )
                        kf.last_T_map = pose_matrix.copy()
                    if kf.cached_points_map is not None and kf.cached_points_map.size:
                        transformed_clouds.append(kf.cached_points_map)

            points_map = (
                np.vstack(transformed_clouds)
                if transformed_clouds else np.empty((0, 3), dtype=np.float64)
            )
        else:
            kf = self.keyframes[robot_id][keyframe_id]
            pose_matrix = self.current_estimate.atPose3(kf.gtsam_key).matrix()
            points = np.asarray(kf.points).reshape((-1, 3))
            kf.cached_points_map = points @ pose_matrix[:3, :3].T + pose_matrix[:3, 3]
            kf.last_T_map = pose_matrix.copy()
            if kf.cached_points_map.size:
                points_map = np.vstack((self.global_map_points, kf.cached_points_map))
            else:
                points_map = self.global_map_points

        self.global_map_points = self.voxel_downsample(points_map)

    @staticmethod
    def voxel_downsample(points: np.ndarray) -> np.ndarray:
        if not points.size:
            return np.empty((0, 3), dtype=np.float64)
        cloud = o3d.geometry.PointCloud()
        cloud.points = o3d.utility.Vector3dVector(points)
        return np.asarray(cloud.voxel_down_sample(voxel_size=0.2).points)

    def publish_global_map(self):
        """Publish the cached global cloud when it has changed."""
        if not self.map_dirty:
            return

        cloud_header = Header()
        cloud_header.stamp = self.get_clock().now().to_msg()
        cloud_header.frame_id = 'map'
        self.cloud_publisher.publish(
            point_cloud2.create_cloud_xyz32(cloud_header, self.global_map_points)
        )
        self.map_dirty = False

    def _release_map(self):
        """Insert held keyframes and scans that are old enough and not from a quarantined robot."""
        now = self.get_clock().now().nanoseconds * 1e-9
        for item in self.gate.release(now):
            if item[0] == 'keyframe':
                if self._octomap_replay_timer is not None:
                    self._octomap_replay_keyframes.append(item[1])
                else:
                    self.send_or_hold_keyframe(item[1])
            elif (self._octomap_replay_timer is None and not self._octomap_reset_pending
                  and self.octomap_cloud_pub.get_subscription_count() > 0):
                _, pose, points = item
                self.send_points_to_octomap(pose, points, self.next_octomap_stamp())

    def send_or_hold_keyframe(self, kf: Keyframe):
        """
        Send a keyframe to OctoMap, or hold it until octomap_server subscribes.

        /octomap_cloud_in is volatile: a keyframe published before octomap_server (started by the
        same launch) has subscribed is lost. A hovering drone makes no further keyframes, so the
        occupancy map stayed empty and drone_flight rejected every goal ("no occupied-cell map
        snapshot"), seen on the lab VM 2026-11-22.
        """
        if self.octomap_cloud_pub.get_subscription_count() == 0:
            self._octomap_waiting.append(kf)
            return
        self.send_keyframe_to_octomap(kf, self.next_octomap_stamp())

    def _flush_waiting_octomap(self):
        """Send held keyframes, oldest first, once octomap_server is subscribed."""
        if not self._octomap_waiting or self.octomap_cloud_pub.get_subscription_count() == 0:
            return
        waiting, self._octomap_waiting = self._octomap_waiting, []
        for kf in waiting:
            self.send_keyframe_to_octomap(kf, self.next_octomap_stamp())

    def send_keyframe_to_octomap(self, kf: Keyframe, stamp_msg):
        """Publish a keyframe cloud with its optimized pose for octomap."""
        pose = self.current_estimate.atPose3(kf.gtsam_key).matrix()
        pose = level_pose(pose, kf.roll_pitch)
        offset = floor_offset(pose, kf.points, self.floor_z.get(kf_robot(self, kf)))
        if off_px4(pose, kf.px4_xyz) or (offset is not None and abs(offset) > FLOOR_MAX_CORRECTION_M):
            return                        # the optimised keyframe is still misplaced
        pose = raised(pose, offset or 0.0)
        self.send_points_to_octomap(pose, kf.points, stamp_msg)

    def send_points_to_octomap(self, pose_matrix, points, stamp_msg):
        """Publish a base_link cloud for octomap, with map -> octomap_sensor set to its pose."""
        transform_message = TransformStamped()
        transform_message.header.stamp = stamp_msg
        transform_message.header.frame_id = 'map'
        transform_message.child_frame_id = 'octomap_sensor'
        transform_message.transform.translation.x = float(pose_matrix[0, 3])
        transform_message.transform.translation.y = float(pose_matrix[1, 3])
        transform_message.transform.translation.z = float(pose_matrix[2, 3])
        quaternion = R.from_matrix(pose_matrix[:3, :3]).as_quat()
        transform_message.transform.rotation.x = float(quaternion[0])
        transform_message.transform.rotation.y = float(quaternion[1])
        transform_message.transform.rotation.z = float(quaternion[2])
        transform_message.transform.rotation.w = float(quaternion[3])
        self.tf_broadcast.sendTransform(transform_message)

        cloud_header = Header()
        cloud_header.stamp = stamp_msg
        cloud_header.frame_id = 'octomap_sensor'
        cloud = point_cloud2.create_cloud_xyz32(
            cloud_header,
            np.asarray(points).reshape((-1, 3)),
        )
        self.octomap_cloud_pub.publish(cloud)

    def publish_correction(self, robot_id, keyframe_id):
        """Cache the corrected map-to-odom transform for a specific robot."""
        if robot_id not in self.keyframes or keyframe_id not in self.keyframes[robot_id]:
            self.get_logger().warn(f"Keyframe {keyframe_id} for robot {robot_id} not found.")
            return
        kf = self.keyframes[robot_id][keyframe_id]
        optimized_pose = self.current_estimate.atPose3(kf.gtsam_key).matrix()
        raw_odom = self.keyframes[robot_id][keyframe_id].T_odom 
        updated_odom = optimized_pose @ np.linalg.inv(raw_odom)
        self.latest_map_to_odom[robot_id] = updated_odom
        # debug, not info: this printed a 4x4 matrix for every robot on every keyframe.
        self.get_logger().debug(
            f"Corrected pose for robot {robot_id}, keyframe {keyframe_id}: {optimized_pose}"
        )

    def broadcast_latest_corrections(self):
        """Periodically broadcast the latest map-to-odom transform for each robot."""
        stamp = self.get_clock().now().to_msg()
        for robot_id, updated_odom in self.latest_map_to_odom.items():
            transform_message = TransformStamped()
            transform_message.header.stamp = stamp
            transform_message.header.frame_id = "map"
            transform_message.child_frame_id = f"{robot_id}/odom"
            transform_message.transform.translation.x = float(updated_odom[0, 3])
            transform_message.transform.translation.y = float(updated_odom[1, 3])
            transform_message.transform.translation.z = float(updated_odom[2, 3])
            rotation_quat = R.from_matrix(updated_odom[:3, :3]).as_quat()
            transform_message.transform.rotation.x = float(rotation_quat[0])
            transform_message.transform.rotation.y = float(rotation_quat[1])
            transform_message.transform.rotation.z = float(rotation_quat[2])
            transform_message.transform.rotation.w = float(rotation_quat[3])
            self.tf_broadcast.sendTransform(transform_message)



def main(args=None):
    rclpy.init(args=args)
    node = SlamBackendNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()