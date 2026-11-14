"""Shared mapping: turn fleet poses, map layers and room activity into one shared view.

Python 3.9+. Units: metres, seconds, radians. Quaternions are (x, y, z, w).
Inputs are plain Python values shaped like the ROS messages; this module has no ROS imports.
It does not do SLAM, map fusion, room segmentation or task selection. See SHARED_MAPPING.md.
"""
from __future__ import annotations

from dataclasses import dataclass, field, replace
from math import hypot

from coordination_kernel import age
from mission_models import (
    CoverageEstimate, EvidenceOrigin, MapSnapshot, Point3, PoseEstimate, Provenance, Region, Room,
    Stamp,
    _require_finite, _require_fraction_or_none, _require_positive_int,
    _require_positive_int_or_none, _require_text,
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
    # Scaling first keeps the norm finite even for very large or small inputs.
    scale = max(abs(value) for value in q)
    if scale == 0:
        raise MappingError("Cannot normalise a zero quaternion")
    scaled = tuple(value / scale for value in q)
    length = hypot(*scaled)
    return tuple(value / length for value in scaled)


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
    child_frame = _field(message, "child_frame_id", "Odometry")
    expected_frame = f"{namespace}/base_link"
    if child_frame != expected_frame:
        raise MappingError(f"Odometry child frame {child_frame!r} must match {expected_frame!r}")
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


# The shared view: one dictionary entry per UAV, map layer and room.
INPUT_KINDS = ("pose", "cloud", "grid", "survey", "inspection", "target_search")
# Each activity kind has its own Room coverage field, so one kind never stands in for another.
COVERAGE_FIELDS = {"survey": "mapping_coverage", "inspection": "visual_coverage",
                   "target_search": "target_search_coverage"}


@dataclass(frozen=True)
class MapLayer:
    update: CloudUpdate | GridUpdate
    local_update: int  # How many updates of this kind the view accepted. Not an upstream revision.


@dataclass(frozen=True)
class SharedMapView:
    profile: str  # A key of FLEET_PROFILES.
    owners: dict  # Input kind -> the one producer allowed to write it.
    shared_frame: str = SHARED_FRAME
    poses: dict = field(default_factory=dict)  # UAV ID -> latest accepted PoseResult.
    layers: dict = field(default_factory=dict)  # "cloud" or "grid" -> MapLayer.
    rooms: dict = field(default_factory=dict)  # Room ID -> Room. Empty without a room source.
    geometry_changes: dict = field(default_factory=dict)  # Frame -> time of the last map change.

    def __post_init__(self) -> None:
        if self.profile not in FLEET_PROFILES:
            raise MappingError(f"Unknown simulator profile {self.profile!r}")
        if not isinstance(self.owners, dict):
            raise MappingError("SharedMapView.owners must be a dictionary")
        for kind, producer in self.owners.items():
            if kind not in INPUT_KINDS:
                raise MappingError(f"Unknown input kind {kind!r}")
            _require_text(producer, f"Owner of {kind}")
        _require_text(self.shared_frame, "SharedMapView.shared_frame")


@dataclass(frozen=True)
class UpdateResult:
    view: SharedMapView  # The unchanged view when applied is False.
    applied: bool
    reason: str


def _owner_problem(view: SharedMapView, kind: str, producer: str) -> str | None:
    owner = view.owners.get(kind)
    if owner is None:
        return f"no producer is configured for {kind} updates: ignored"
    if producer != owner:
        return f"{producer} does not own {kind} updates ({owner} does): ignored"
    return None


def _order_problem(new: tuple[int, Stamp], old: tuple[int, Stamp] | None,
                   same_content: bool) -> str | None:
    """new and old are (sequence, acquisition time). Old or repeated updates never replace newer ones."""
    if old is None:
        return None
    sequence, acquired = new
    old_sequence, old_acquired = old
    if sequence == old_sequence:
        if same_content:
            return "duplicate update: ignored"
        return f"sequence {sequence} reused with different content: ignored"
    if sequence < old_sequence:
        return f"older update (sequence {sequence} after {old_sequence}): ignored"
    if acquired.clock_id != old_acquired.clock_id:
        return (f"clock changed from {old_acquired.clock_id!r} to {acquired.clock_id!r}: "
                f"ignored until reconciled")
    if age(acquired, old_acquired) is None:
        return "acquisition time went backwards: ignored"
    return None


def update_pose(view: SharedMapView, reading: PoseReading,
                transform: FrameTransform | None = None) -> UpdateResult:
    """Accept a newer pose for one UAV. Raises MappingError for an unknown UAV."""
    result = accept_pose(view.profile, reading, transform, view.shared_frame)
    old = view.poses.get(result.uav_id)
    old_order = None if old is None else (old.reading.sequence, old.reading.acquired_at)
    problem = (_owner_problem(view, "pose", reading.producer)
               or _order_problem((reading.sequence, reading.acquired_at), old_order,
                                 old is not None and old.reading == reading))
    if problem is not None:
        return UpdateResult(view, False, f"pose {result.uav_id}: {problem}")
    poses = {**view.poses, result.uav_id: result}
    return UpdateResult(replace(view, poses=poses), True, f"pose {result.uav_id}: {result.reason}")


def _layer_kind(update: object) -> str:
    if isinstance(update, CloudUpdate):
        return "cloud"
    if isinstance(update, GridUpdate):
        return "grid"
    raise MappingError("A map update must be a CloudUpdate or a GridUpdate")


def apply_map_update(view: SharedMapView, update: CloudUpdate | GridUpdate) -> UpdateResult:
    """Replace the cloud or grid layer with a newer update. The other layer is not touched."""
    kind = _layer_kind(update)
    source = update.source
    old = view.layers.get(kind)
    old_order = None if old is None else (old.update.source.sequence, old.update.source.acquired_at)
    problem = (_owner_problem(view, kind, source.producer)
               or _order_problem((source.sequence, source.acquired_at), old_order,
                                 old is not None and old.update == update))
    if problem is not None:
        return UpdateResult(view, False, f"{kind}: {problem}")
    local_update = 1 if old is None else old.local_update + 1
    layers = {**view.layers, kind: MapLayer(update, local_update)}
    reason = f"{kind}: update {local_update} from {source.topic} in {source.frame_id}"
    change = _geometry_change(old, update)
    if change is None:
        return UpdateResult(replace(view, layers=layers), True, reason)
    frames = {old.update.source.frame_id, source.frame_id}
    changes = dict(view.geometry_changes)
    for frame in sorted(frames):
        previous = changes.get(frame)
        if previous is not None and previous.clock_id != source.acquired_at.clock_id:
            return UpdateResult(view, False, f"{kind}: map clock changed for {frame}, needs reconciliation")
        if previous is None or source.acquired_at.seconds > previous.seconds:
            changes[frame] = source.acquired_at
    rooms, marked = _mark_for_review(view.rooms, frames)
    reason += f"; {change}; rooms needing review: {', '.join(marked) or 'none'}"
    return UpdateResult(replace(view, layers=layers, rooms=rooms, geometry_changes=changes),
                        True, reason)


def _geometry_change(old: MapLayer | None, update: CloudUpdate | GridUpdate) -> str | None:
    """Compare the geometry metadata available from the map producer."""
    if old is None:
        return None
    before, after = old.update.source, update.source
    if after.frame_id != before.frame_id:
        return f"frame changed from {before.frame_id} to {after.frame_id}"
    if before.upstream_revision != after.upstream_revision:
        return (f"upstream revision changed from {before.upstream_revision} "
                f"to {after.upstream_revision}")
    previous = old.update
    if isinstance(previous, GridUpdate) and isinstance(update, GridUpdate):
        if (previous.resolution_m != update.resolution_m
                or previous.width_cells != update.width_cells
                or previous.height_cells != update.height_cells
                or previous.origin.position != update.origin.position
                or previous.origin.quaternion_xyzw != update.origin.quaternion_xyzw):
            return "grid geometry changed"
    return None


def _mark_for_review(rooms: dict, frames: set) -> tuple[dict, list]:
    """Keep each room's coverage but list its region as unresolved. Nothing moves to another room."""
    updated, marked = dict(rooms), []
    for room_id, room in rooms.items():
        if room.region.frame_id not in frames:
            continue
        changes = {}
        for field_name in COVERAGE_FIELDS.values():
            coverage = getattr(room, field_name)
            if coverage is not None and room.region.id not in coverage.unresolved_region_ids:
                unresolved = coverage.unresolved_region_ids + (room.region.id,)
                changes[field_name] = replace(coverage, unresolved_region_ids=unresolved)
        if changes:
            updated[room_id] = replace(room, **changes)
            marked.append(room_id)
    return updated, sorted(marked)


def add_rooms(view: SharedMapView, rooms: tuple[Room, ...]) -> SharedMapView:
    """Add rooms from a room source. There is no runtime room segmentation yet."""
    added = dict(view.rooms)
    for room in rooms:
        if not isinstance(room, Room):
            raise MappingError("add_rooms needs Room records")
        if room.id in added:
            raise MappingError(f"Room {room.id!r} is already in the view")
        added[room.id] = room
    return replace(view, rooms=added)


@dataclass(frozen=True)
class ActivityReport:
    """Survey, inspection or target-search evidence for one room, from the producer that owns it."""
    kind: str  # A key of COVERAGE_FIELDS.
    room_id: str
    producer: str
    sequence: int
    observed_at: Stamp
    geometry_revision: int  # Room geometry revision the evidence was measured against.
    method: str
    fraction: float | None = None  # None means not measured. Reaching a room is not a fraction.
    viewpoint_ids: tuple[str, ...] = ()  # The producer's full list so far, not a delta.

    def __post_init__(self) -> None:
        if self.kind not in COVERAGE_FIELDS:
            raise MappingError(f"Unknown activity kind {self.kind!r}")
        _require_text(self.room_id, "ActivityReport.room_id")
        _require_text(self.producer, "ActivityReport.producer")
        _require_text(self.method, "ActivityReport.method")
        _require_positive_int(self.sequence, "ActivityReport.sequence")
        _require_positive_int(self.geometry_revision, "ActivityReport.geometry_revision")
        if not isinstance(self.observed_at, Stamp):
            raise MappingError("ActivityReport.observed_at must be a Stamp")
        _require_fraction_or_none(self.fraction, "ActivityReport.fraction")
        if not isinstance(self.viewpoint_ids, tuple):
            raise MappingError("ActivityReport.viewpoint_ids must be a tuple")
        for viewpoint_id in self.viewpoint_ids:
            _require_text(viewpoint_id, "ActivityReport viewpoint id")


def _review_reason(view: SharedMapView, room: Room, report: ActivityReport) -> str | None:
    if report.geometry_revision != room.region.geometry_revision:
        return (f"measured against geometry revision {report.geometry_revision}, "
                f"room is at {room.region.geometry_revision}")
    changed_at = view.geometry_changes.get(room.region.frame_id)
    if changed_at is not None and age(report.observed_at, changed_at) is None:
        return f"observed before the map changed at {changed_at.seconds} s"
    return None


def record_activity(view: SharedMapView, report: ActivityReport) -> UpdateResult:
    """Record one kind of evidence in its own coverage field. Other kinds are not touched."""
    label = f"{report.kind} {report.room_id}"
    room = view.rooms.get(report.room_id)
    if room is None:
        return UpdateResult(view, False, f"{label}: unknown room (no supported room source): ignored")
    field_name = COVERAGE_FIELDS[report.kind]
    review = _review_reason(view, room, report)
    unresolved = () if review is None else (room.region.id,)
    coverage = CoverageEstimate(report.fraction, report.method,
                                Provenance(report.producer, report.observed_at, report.sequence),
                                report.viewpoint_ids, unresolved)
    old = getattr(room, field_name)
    old_order = None if old is None else (old.provenance.revision, old.provenance.observed_at)
    problem = (_owner_problem(view, report.kind, report.producer)
               or _order_problem((report.sequence, report.observed_at), old_order,
                                 old == coverage))
    if problem is not None:
        return UpdateResult(view, False, f"{label}: {problem}")
    rooms = {**view.rooms, room.id: replace(room, **{field_name: coverage})}
    reason = "recorded" if review is None else f"recorded, needs review: {review}"
    return UpdateResult(replace(view, rooms=rooms), True, f"{label}: {reason}")


def rooms_from_layout(rectangles, layout_id: str, provenance: Provenance, frame_id: str,
                      height_m: float = 2.5) -> tuple[Room, ...]:
    """Rooms from a generate_world.py layout (items with x, y, w, h in metres).

    Generated rooms are fixture truth, so the provenance must be evaluation-only. The caller
    states the frame; generator coordinates are only in map if the start pads line up.
    """
    if not isinstance(provenance, Provenance) or provenance.origin != EvidenceOrigin.EVALUATION_ONLY:
        raise MappingError("Generated layout rooms must keep an evaluation-only provenance")
    _require_text(layout_id, "layout_id")
    rooms = []
    for index, rect in enumerate(rectangles):
        room_id = f"{layout_id}:room-{index}"
        boundary = ((rect.x, rect.y), (rect.x + rect.w, rect.y),
                    (rect.x + rect.w, rect.y + rect.h), (rect.x, rect.y + rect.h))
        region = Region(f"{room_id}:region", frame_id, boundary, 0.0, height_m, 1)
        rooms.append(Room(room_id, region, provenance))
    return tuple(rooms)


def apply_input(view: SharedMapView, item) -> UpdateResult:
    """Apply one item: (PoseReading, FrameTransform or None), a map update or an ActivityReport."""
    if isinstance(item, tuple) and len(item) == 2 and isinstance(item[0], PoseReading):
        return update_pose(view, item[0], item[1])
    if isinstance(item, (CloudUpdate, GridUpdate)):
        return apply_map_update(view, item)
    if isinstance(item, ActivityReport):
        return record_activity(view, item)
    raise MappingError(f"Unsupported input {type(item).__name__}")


def replay(view: SharedMapView, items) -> tuple[SharedMapView, tuple[str, ...]]:
    """Apply items in order. Returns the final view and one log line per item."""
    log = []
    for item in items:
        try:
            result = apply_input(view, item)
        except MappingError as error:
            log.append(f"rejected: {error}")
            continue
        view = result.view
        log.append(("applied: " if result.applied else "ignored: ") + result.reason)
    return view, tuple(log)
