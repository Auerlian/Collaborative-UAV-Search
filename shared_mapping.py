"""Shared mapping: turn fleet poses, map layers and room activity into one shared view.

Python 3.9+. Units: metres, seconds, radians. Quaternions are (x, y, z, w).
Inputs are plain Python values shaped like the ROS messages; this module has no ROS imports.
It does not do SLAM, map fusion, room segmentation or task selection. See SHARED_MAPPING.md.
"""
from __future__ import annotations

from dataclasses import dataclass
from math import sqrt

from mission_models import (
    EvidenceOrigin, MapSnapshot, Point3, PoseEstimate, Provenance, Stamp, _require_finite,
    _require_positive_int, _require_positive_int_or_none, _require_text,
)

SHARED_FRAME = "map"
MAX_TRANSFORM_GAP_S = 0.1  # A transform must be this close (seconds) to the pose acquisition time.

# One explicit name table per simulator. Unknown names are rejected, never guessed from digits.
FLEET_PROFILES = {
    "ros_slam": {"drone1": "uav-1", "drone2": "uav-2", "drone3": "uav-3"},
    "root_sim": {"drone_0": "uav-1", "drone_1": "uav-2", "drone_2": "uav-3"},
}


class MappingError(ValueError):
    """An input cannot be used: unknown UAV or profile, bad message shape or bad value."""


def normalise_uav_id(profile: str, namespace: str) -> str:
    """Translate an external namespace such as drone2 into the shared UAV ID."""
    names = FLEET_PROFILES.get(profile)
    if names is None:
        raise MappingError(f"Unknown simulator profile {profile!r}")
    if namespace not in names:
        raise MappingError(f"Unknown UAV namespace {namespace!r} for profile {profile!r}")
    return names[namespace]


def _check_quaternion(value: object, name: str) -> None:
    if not isinstance(value, tuple) or len(value) != 4:
        raise MappingError(f"{name} must be a tuple of 4 values (x, y, z, w)")
    # PoseEstimate holds the finite and nonzero checks; reuse them on a throwaway pose.
    PoseEstimate(Point3(0, 0, 0), value, "check", Provenance("check", Stamp(0, "check"), 1))


@dataclass(frozen=True)
class PoseReading:
    """One estimated pose as received, e.g. from /drone2/kiss/odometry. Never simulator truth."""
    namespace: str
    producer: str
    sequence: int  # Position of this reading in the producer's stream, from 1.
    acquired_at: Stamp  # Measurement time from the message header, not the receipt time.
    frame_id: str  # Frame the pose is expressed in, e.g. drone2/odom.
    position: Point3
    quaternion_xyzw: tuple[float, float, float, float]
    covariance: tuple[float, ...] | None = None  # None means not reported.
    origin: EvidenceOrigin = EvidenceOrigin.OPERATIONAL

    def __post_init__(self) -> None:
        _require_text(self.namespace, "PoseReading.namespace")
        _require_text(self.producer, "PoseReading.producer")
        _require_positive_int(self.sequence, "PoseReading.sequence")
        if not isinstance(self.acquired_at, Stamp):
            raise MappingError("PoseReading.acquired_at must be a Stamp")
        if not isinstance(self.origin, EvidenceOrigin):
            raise MappingError("PoseReading.origin must be an EvidenceOrigin")
        # Builds the local pose once so PoseEstimate checks position, quaternion and covariance.
        self.local_pose()

    def local_pose(self) -> PoseEstimate:
        provenance = Provenance(self.producer, self.acquired_at, self.sequence, self.origin)
        return PoseEstimate(self.position, self.quaternion_xyzw, self.frame_id, provenance,
                            self.covariance)


@dataclass(frozen=True)
class FrameTransform:
    """An already resolved transform parent <- child at one time, e.g. TF map -> drone2/odom."""
    parent_frame: str
    child_frame: str
    translation: Point3
    quaternion_xyzw: tuple[float, float, float, float]
    stamp: Stamp
    producer: str

    def __post_init__(self) -> None:
        _require_text(self.parent_frame, "FrameTransform.parent_frame")
        _require_text(self.child_frame, "FrameTransform.child_frame")
        _require_text(self.producer, "FrameTransform.producer")
        if not isinstance(self.translation, Point3):
            raise MappingError("FrameTransform.translation must be a Point3")
        if not isinstance(self.stamp, Stamp):
            raise MappingError("FrameTransform.stamp must be a Stamp")
        _check_quaternion(self.quaternion_xyzw, "FrameTransform.quaternion_xyzw")


@dataclass(frozen=True)
class PoseResult:
    uav_id: str
    reading: PoseReading
    shared_pose: PoseEstimate | None  # None means unavailable in the shared frame.
    reason: str


# Small rotation helpers.
def _normalised(q: tuple[float, ...]) -> tuple[float, ...]:
    length = sqrt(sum(value * value for value in q))
    return tuple(value / length for value in q)


def _quaternion_multiply(a: tuple[float, ...], b: tuple[float, ...]) -> tuple[float, ...]:
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
            aw * bw - ax * bx - ay * by - az * bz)


def _rotation_matrix(q: tuple[float, ...]) -> list[list[float]]:
    x, y, z, w = _normalised(q)
    return [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]


def _matrix_multiply(a: list[list[float]], b: list[list[float]]) -> list[list[float]]:
    return [[sum(a[r][k] * b[k][c] for k in range(len(b))) for c in range(len(b[0]))]
            for r in range(len(a))]


def _rotate_covariance(covariance: tuple[float, ...] | None,
                       rotation: list[list[float]]) -> tuple[float, ...] | None:
    """Rotate a 6x6 pose covariance into the new frame. The transform's own uncertainty is unknown."""
    if covariance is None:
        return None
    jacobian = [[0.0] * 6 for _ in range(6)]
    for row in range(3):
        for column in range(3):
            jacobian[row][column] = rotation[row][column]
            jacobian[row + 3][column + 3] = rotation[row][column]
    matrix = [list(covariance[row * 6:(row + 1) * 6]) for row in range(6)]
    transposed = [list(column) for column in zip(*jacobian)]
    rotated = _matrix_multiply(_matrix_multiply(jacobian, matrix), transposed)
    return tuple(value for row in rotated for value in row)


def _transform_problem(reading: PoseReading, transform: FrameTransform | None,
                       shared_frame: str, max_gap_s: float) -> str | None:
    if transform is None:
        return f"No transform {shared_frame} <- {reading.frame_id}: shared pose unavailable"
    if transform.parent_frame != shared_frame or transform.child_frame != reading.frame_id:
        return (f"Transform is {transform.parent_frame} <- {transform.child_frame}, "
                f"need {shared_frame} <- {reading.frame_id}: shared pose unavailable")
    if transform.stamp.clock_id != reading.acquired_at.clock_id:
        return (f"Transform clock {transform.stamp.clock_id!r} differs from pose clock "
                f"{reading.acquired_at.clock_id!r}: shared pose unavailable")
    gap = abs(transform.stamp.seconds - reading.acquired_at.seconds)
    if gap > max_gap_s:
        return f"Transform is {gap:.3f} s from the pose time: shared pose unavailable"
    return None


def _apply_transform(reading: PoseReading, transform: FrameTransform) -> PoseEstimate:
    rotation = _rotation_matrix(transform.quaternion_xyzw)
    p = (reading.position.x, reading.position.y, reading.position.z)
    t = transform.translation
    moved = [sum(rotation[row][k] * p[k] for k in range(3)) for row in range(3)]
    position = Point3(moved[0] + t.x, moved[1] + t.y, moved[2] + t.z)
    quaternion = _normalised(_quaternion_multiply(_normalised(transform.quaternion_xyzw),
                                                  _normalised(reading.quaternion_xyzw)))
    local = reading.local_pose()
    return PoseEstimate(position, quaternion, transform.parent_frame, local.provenance,
                        _rotate_covariance(reading.covariance, rotation))


def accept_pose(profile: str, reading: PoseReading, transform: FrameTransform | None = None,
                shared_frame: str = SHARED_FRAME,
                max_transform_gap_s: float = MAX_TRANSFORM_GAP_S) -> PoseResult:
    """Convert an estimated pose into the shared frame, or say why it is unavailable.

    The caller looks up the transform at the pose acquisition time; this does not run a TF service.
    The shared pose keeps the reading's producer, acquisition time and sequence.
    """
    uav_id = normalise_uav_id(profile, reading.namespace)
    if reading.origin != EvidenceOrigin.OPERATIONAL:
        raise MappingError("An evaluation-only pose (simulator truth) is not an estimate")
    if reading.frame_id == shared_frame:
        return PoseResult(uav_id, reading, reading.local_pose(), f"Already in {shared_frame}")
    problem = _transform_problem(reading, transform, shared_frame, max_transform_gap_s)
    if problem is not None:
        return PoseResult(uav_id, reading, None, problem)
    return PoseResult(uav_id, reading, _apply_transform(reading, transform),
                      f"Placed in {shared_frame} using a transform from {transform.producer}")


# Readers for recorded-shaped ROS messages (plain dictionaries).
def _field(data: object, key: str, where: str):
    if not isinstance(data, dict) or key not in data:
        raise MappingError(f"{where} needs field {key!r}")
    return data[key]


def _check_type(message: object, expected: str) -> None:
    found = _field(message, "type", "Message")
    if found != expected:
        raise MappingError(f"Expected a {expected} message, got {found!r}")


def stamp_from_header(header: object, clock_id: str) -> Stamp:
    stamp = _field(header, "stamp", "header")
    return Stamp(_field(stamp, "sec", "stamp") + _field(stamp, "nanosec", "stamp") * 1e-9, clock_id)


def _point(data: object, where: str) -> Point3:
    return Point3(_field(data, "x", where), _field(data, "y", where), _field(data, "z", where))


def _quaternion(data: object, where: str) -> tuple[float, float, float, float]:
    return tuple(_field(data, key, where) for key in ("x", "y", "z", "w"))


def pose_reading_from_odometry(message: dict, namespace: str, producer: str, clock_id: str,
                               sequence: int) -> PoseReading:
    """Read a nav_msgs/msg/Odometry dictionary. An all-zero covariance is kept as unknown (None)."""
    _check_type(message, "nav_msgs/msg/Odometry")
    header = _field(message, "header", "Odometry")
    pose = _field(_field(message, "pose", "Odometry"), "pose", "Odometry.pose")
    covariance = tuple(_field(message["pose"], "covariance", "Odometry.pose"))
    if all(value == 0 for value in covariance):
        covariance = None
    return PoseReading(
        namespace=namespace,
        producer=producer,
        sequence=sequence,
        acquired_at=stamp_from_header(header, clock_id),
        frame_id=_field(header, "frame_id", "header"),
        position=_point(_field(pose, "position", "pose"), "position"),
        quaternion_xyzw=_quaternion(_field(pose, "orientation", "pose"), "orientation"),
        covariance=covariance,
    )


# Map layers. A 3D cloud and a 2D grid are different inputs and are never converted into each other.
@dataclass(frozen=True)
class MapSource:
    """Where one map update came from. The payload itself stays with mapping."""
    producer: str
    topic: str
    frame_id: str
    acquired_at: Stamp  # Header stamp. The backend stamps /map/cloud at publication time.
    sequence: int  # Position of this update in the producer's stream, from 1.
    payload_ref: str  # Topic/cache reference to the retained payload.
    upstream_revision: int | None = None  # Only if mapping supplied one. Never a local count.

    def __post_init__(self) -> None:
        _require_text(self.producer, "MapSource.producer")
        _require_text(self.topic, "MapSource.topic")
        _require_text(self.frame_id, "MapSource.frame_id")
        _require_text(self.payload_ref, "MapSource.payload_ref")
        _require_positive_int(self.sequence, "MapSource.sequence")
        _require_positive_int_or_none(self.upstream_revision, "MapSource.upstream_revision")
        if not isinstance(self.acquired_at, Stamp):
            raise MappingError("MapSource.acquired_at must be a Stamp")


@dataclass(frozen=True)
class CloudUpdate:
    """A 3D point cloud reference, e.g. /map/cloud. It has no grid size or resolution."""
    source: MapSource
    point_count: int | None = None  # None means not reported.

    def __post_init__(self) -> None:
        if not isinstance(self.source, MapSource):
            raise MappingError("CloudUpdate.source must be a MapSource")
        if self.point_count is not None:
            if isinstance(self.point_count, bool) or not isinstance(self.point_count, int) \
                    or self.point_count < 0:
                raise MappingError("CloudUpdate.point_count must be a nonnegative integer or None")


@dataclass(frozen=True)
class GridUpdate:
    """A 2D occupancy grid reference, e.g. /projected_map from OctoMap."""
    source: MapSource
    resolution_m: float
    width_cells: int
    height_cells: int
    origin: PoseEstimate  # Pose of cell (0, 0) in the grid frame.

    def __post_init__(self) -> None:
        if not isinstance(self.source, MapSource):
            raise MappingError("GridUpdate.source must be a MapSource")
        _require_finite(self.resolution_m, "GridUpdate.resolution_m")
        if self.resolution_m <= 0:
            raise MappingError("GridUpdate.resolution_m must be positive")
        _require_positive_int(self.width_cells, "GridUpdate.width_cells")
        _require_positive_int(self.height_cells, "GridUpdate.height_cells")
        if not isinstance(self.origin, PoseEstimate):
            raise MappingError("GridUpdate.origin must be a PoseEstimate")
        if self.origin.frame_id != self.source.frame_id:
            raise MappingError("GridUpdate.origin must use the grid frame")


def cloud_from_message(message: dict, producer: str, clock_id: str, sequence: int,
                       payload_ref: str, upstream_revision: int | None = None) -> CloudUpdate:
    """Read a sensor_msgs/msg/PointCloud2 dictionary (the points stay outside)."""
    _check_type(message, "sensor_msgs/msg/PointCloud2")
    header = _field(message, "header", "PointCloud2")
    source = MapSource(producer, _field(message, "topic", "PointCloud2"),
                       _field(header, "frame_id", "header"), stamp_from_header(header, clock_id),
                       sequence, payload_ref, upstream_revision)
    count = _field(message, "width", "PointCloud2") * _field(message, "height", "PointCloud2")
    return CloudUpdate(source, count)


def grid_from_message(message: dict, producer: str, clock_id: str, sequence: int,
                      payload_ref: str, upstream_revision: int | None = None) -> GridUpdate:
    """Read a nav_msgs/msg/OccupancyGrid dictionary (the cells stay outside)."""
    _check_type(message, "nav_msgs/msg/OccupancyGrid")
    header = _field(message, "header", "OccupancyGrid")
    info = _field(message, "info", "OccupancyGrid")
    source = MapSource(producer, _field(message, "topic", "OccupancyGrid"),
                       _field(header, "frame_id", "header"), stamp_from_header(header, clock_id),
                       sequence, payload_ref, upstream_revision)
    origin_data = _field(info, "origin", "info")
    origin = PoseEstimate(
        _point(_field(origin_data, "position", "origin"), "origin.position"),
        _quaternion(_field(origin_data, "orientation", "origin"), "origin.orientation"),
        source.frame_id,
        Provenance(producer, source.acquired_at, sequence),
    )
    return GridUpdate(source, _field(info, "resolution", "info"), _field(info, "width", "info"),
                      _field(info, "height", "info"), origin)


def grid_snapshot(update: GridUpdate) -> MapSnapshot | None:
    """The shared MapSnapshot record, only when mapping supplied a real map revision.

    MapSnapshot.provenance.revision means the producer's revision, so a local count cannot fill it.
    """
    source = update.source
    if source.upstream_revision is None:
        return None
    provenance = Provenance(source.producer, source.acquired_at, source.upstream_revision)
    return MapSnapshot(f"grid:{source.topic}", provenance, source.frame_id, update.resolution_m,
                       update.width_cells, update.height_cells, update.origin, source.payload_ref)
