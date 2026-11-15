"""Review draft: ROS-independent domain records, not an operational UAV controller.

Python 3.9+ (uses postponed annotations). Units: metres, seconds, radians. Records use immutable tuples;
updates create replacements. See MISSION_MODELS.md for field and state meanings.
"""
from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
from math import isfinite


class Capability(str, Enum):
    WAYPOINT_FLIGHT = "waypoint_flight"
    LIDAR_MAPPING = "lidar_mapping"
    RGB_INSPECTION = "rgb_inspection"
    TARGET_DETECTION = "target_detection"
    RELATIVE_UAV_OBSERVATION = "relative_uav_observation"


class RoleKind(str, Enum):
    EXPLORER = "explorer"
    IDENTIFIER = "identifier"
    FINDER = "finder"
    INVESTIGATOR = "investigator"
    LOCALISER = "localiser"


class TaskKind(str, Enum):
    EXPLORE_FRONTIER = "explore_frontier"
    IDENTIFY_ROOM = "identify_room"
    INSPECT_OBJECT = "inspect_object"
    SEARCH_ROOM = "search_room"
    VERIFY_TARGET = "verify_target"
    INVESTIGATE_UAV = "investigate_uav"
    ASSIST_LOCALISATION = "assist_localisation"


class TaskStatus(str, Enum):
    PENDING = "pending"
    ASSIGNED = "assigned"
    RUNNING = "running"
    COMPLETED = "completed"
    BLOCKED = "blocked"
    FAILED = "failed"
    CANCELLED = "cancelled"


class AssignmentStatus(str, Enum):
    PROPOSED = "proposed"
    ACCEPTED = "accepted"
    RUNNING = "running"
    CANCEL_REQUESTED = "cancel_requested"
    CANCELLED = "cancelled"
    SUCCEEDED = "succeeded"
    FAILED = "failed"
    REJECTED = "rejected"
    RECONCILIATION_REQUIRED = "reconciliation_required"


class HealthStatus(str, Enum):
    UNKNOWN = "unknown"
    OPERATIONAL = "operational"
    DEGRADED = "degraded"
    COMMUNICATION_LOST = "communication_lost"
    CONFIRMED_FAILED = "confirmed_failed"


class ExecutionState(str, Enum):
    UNKNOWN = "unknown"
    IDLE = "idle"
    TRAVELLING = "travelling"
    OBSERVING = "observing"
    SAFE_TRANSITION = "safe_transition"
    LANDING = "landing"


class CheckKind(str, Enum):
    ROOM_ACCESSIBLE = "room_accessible"
    HAS_CAPABILITY = "has_capability"
    POSE_FRESH = "pose_fresh"
    POSITION_UNCERTAINTY_BELOW = "position_uncertainty_below"
    ENTRY_PERMITTED = "entry_permitted"
    VIEWPOINTS_INSPECTED = "viewpoints_inspected"
    FRONTIER_DONE = "frontier_done"
    INCIDENT_OBSERVED = "incident_observed"
    TARGET_VERIFIED = "target_verified"
    TASK_COMPLETED = "task_completed"
    HEARTBEAT_FRESH = "heartbeat_fresh"


class TruthValue(str, Enum):
    SATISFIED = "satisfied"
    UNSATISFIED = "unsatisfied"
    UNKNOWN = "unknown"


class GuardResponse(str, Enum):
    REQUEST_SAFE_TRANSITION = "request_safe_transition"
    FAIL_TASK = "fail_task"
    REQUEST_REPLAN = "request_replan"


class RiskStatus(str, Enum):
    SUSPECTED = "suspected"
    CONFIRMED = "confirmed"
    MITIGATED = "mitigated"
    CLEARED = "cleared"


class RiskSeverity(str, Enum):
    LOW = "low"
    MODERATE = "moderate"
    HIGH = "high"
    CRITICAL = "critical"


class ConstraintKind(str, Enum):
    MAX_SPEED = "max_speed"
    ALTITUDE_BAND = "altitude_band"
    KEEP_OUT = "keep_out"
    REQUIRE_RESERVATION = "require_reservation"


class EvidenceOrigin(str, Enum):
    OPERATIONAL = "operational"
    EVALUATION_ONLY = "evaluation_only"


class MissionStatus(str, Enum):
    RUNNING = "running"
    COMPLETED = "completed"
    ABORTED = "aborted"
    TIMED_OUT = "timed_out"
    EXHAUSTED = "exhausted"  # Nothing left to try, target not verified.


# Small input checks used by the records below. Each raises ValueError naming the field.
def _require_text(value: object, name: str) -> None:
    if not isinstance(value, str) or not value.strip():
        raise ValueError(f"{name} must be a nonempty string")


def _require_finite(value: object, name: str) -> None:
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not isfinite(value):
        raise ValueError(f"{name} must be a finite number")


def _require_fraction_or_none(value: object, name: str) -> None:
    if value is None:
        return
    _require_finite(value, name)
    if not 0 <= value <= 1:
        raise ValueError(f"{name} must be within [0, 1] or None")


def _require_positive_int(value: object, name: str) -> None:
    if isinstance(value, bool) or not isinstance(value, int) or value < 1:
        raise ValueError(f"{name} must be an integer of at least 1")


def _require_int(value: object, name: str) -> None:
    if isinstance(value, bool) or not isinstance(value, int):
        raise ValueError(f"{name} must be an integer")


def _require_positive_int_or_none(value: object, name: str) -> None:
    if value is not None:
        _require_positive_int(value, name)


def _require_positive_or_none(value: object, name: str) -> None:
    if value is None:
        return
    _require_finite(value, name)
    if value <= 0:
        raise ValueError(f"{name} must be positive or None")


def _require_str_or_none(value: object, name: str) -> None:
    if value is not None and not isinstance(value, str):
        raise ValueError(f"{name} must be a string or None")


def _require_pose_origin_matches(pose: PoseEstimate | None, owner: Provenance, name: str) -> None:
    """An operational record cannot carry an evaluation-only (labelled) pose."""
    if pose is None:
        return
    if (owner.origin == EvidenceOrigin.OPERATIONAL
            and pose.provenance.origin != EvidenceOrigin.OPERATIONAL):
        raise ValueError(f"{name} is evaluation-only and cannot be used as operational evidence")


# Supporting value records. Their producers own their interpretation.
@dataclass(frozen=True)
class Stamp:
    seconds: float
    clock_id: str  # e.g. simulation:run-7 or coordinator-monotonic:boot-2

    def __post_init__(self) -> None:
        _require_finite(self.seconds, "Stamp.seconds")
        if not self.clock_id or not isinstance(self.clock_id, str) or self.seconds < 0:
            raise ValueError("A stamp needs a clock/epoch and finite nonnegative time")


@dataclass(frozen=True)
class Provenance:
    producer: str
    observed_at: Stamp
    revision: int
    origin: EvidenceOrigin = EvidenceOrigin.OPERATIONAL

    def __post_init__(self) -> None:
        _require_text(self.producer, "Provenance.producer")
        if not isinstance(self.observed_at, Stamp):
            raise ValueError("Provenance.observed_at must be a Stamp")
        _require_positive_int(self.revision, "Provenance.revision")
        if not isinstance(self.origin, EvidenceOrigin):
            raise ValueError("Provenance.origin must be an EvidenceOrigin")


@dataclass(frozen=True)
class Point3:
    x: float
    y: float
    z: float

    def __post_init__(self) -> None:
        _require_finite(self.x, "Point3.x")
        _require_finite(self.y, "Point3.y")
        _require_finite(self.z, "Point3.z")


@dataclass(frozen=True)
class PoseEstimate:
    position: Point3
    quaternion_xyzw: tuple[float, float, float, float]
    frame_id: str
    provenance: Provenance
    # 6x6 row-major covariance for x,y,z,rotation-x,rotation-y,rotation-z.
    # None means unavailable, not zero uncertainty.
    covariance: tuple[float, ...] | None = None

    def __post_init__(self) -> None:
        if not isinstance(self.position, Point3):
            raise ValueError("Pose position must be a Point3")
        _require_text(self.frame_id, "Pose frame_id")
        if not isinstance(self.provenance, Provenance):
            raise ValueError("Pose provenance must be a Provenance")
        if not isinstance(self.quaternion_xyzw, tuple) or len(self.quaternion_xyzw) != 4:
            raise ValueError("Pose quaternion must be a tuple of 4 values (x, y, z, w)")
        for value in self.quaternion_xyzw:
            _require_finite(value, "Pose quaternion value")
        if all(value == 0 for value in self.quaternion_xyzw):
            raise ValueError("Pose quaternion cannot be all zeros")
        if self.covariance is not None:
            if not isinstance(self.covariance, tuple) or len(self.covariance) != 36:
                raise ValueError("Pose covariance must be a tuple of 36 entries")
            for value in self.covariance:
                _require_finite(value, "Pose covariance value")


@dataclass(frozen=True)
class Region:
    id: str
    frame_id: str
    boundary_xy: tuple[tuple[float, float], ...]
    z_min_m: float
    z_max_m: float
    geometry_revision: int


@dataclass(frozen=True)
class LabelHypothesis:
    label: str
    score: float
    model_id: str
    calibrated_probability: bool = False

    def __post_init__(self) -> None:
        _require_text(self.label, "LabelHypothesis.label")
        _require_text(self.model_id, "LabelHypothesis.model_id")
        _require_finite(self.score, "LabelHypothesis.score")
        if not 0 <= self.score <= 1:
            raise ValueError("Normalised label score must be within [0, 1]")


@dataclass(frozen=True)
class CoverageEstimate:
    fraction: float | None  # None means not measured
    method: str
    provenance: Provenance
    inspected_viewpoint_ids: tuple[str, ...] = ()
    unresolved_region_ids: tuple[str, ...] = ()

    def __post_init__(self) -> None:
        if self.fraction is not None and not 0 <= self.fraction <= 1:
            raise ValueError("Coverage must be within [0, 1]")


@dataclass(frozen=True)
class Goal:
    region_id: str | None = None
    target_id: str | None = None
    waypoint: PoseEstimate | None = None
    viewpoint_ids: tuple[str, ...] = ()

    def __post_init__(self) -> None:
        if self.region_id is not None:
            _require_text(self.region_id, "Goal.region_id")
        if self.target_id is not None:
            _require_text(self.target_id, "Goal.target_id")
        for viewpoint_id in self.viewpoint_ids:
            _require_text(viewpoint_id, "Goal viewpoint id")


@dataclass(frozen=True)
class AltitudeBand:
    minimum_m: float
    maximum_m: float
    frame_id: str  # Absolute z in this frame, not unspecified height above ground.

    def __post_init__(self) -> None:
        if (not self.frame_id or not isfinite(self.minimum_m)
                or not isfinite(self.maximum_m) or self.minimum_m > self.maximum_m):
            raise ValueError("Altitude band must be finite, ordered and framed")


# 1. UAV: James aggregates; Abdal supplies health/capabilities, Ahmad supplies pose.
@dataclass(frozen=True)
class UAV:
    id: str
    capabilities: frozenset[Capability]
    health: HealthStatus
    execution_state: ExecutionState
    last_status: Provenance
    last_heartbeat_received: Stamp | None = None  # Local receipt clock, not remote clock.
    pose_estimate: PoseEstimate | None = None
    active_assignment_id: str | None = None
    applied_policy_version: int | None = None
    battery_fraction: float | None = None  # None means not reported.

    def __post_init__(self) -> None:
        _require_text(self.id, "UAV.id")
        if not isinstance(self.last_status, Provenance):
            raise ValueError("UAV.last_status must be a Provenance")
        _require_fraction_or_none(self.battery_fraction, "UAV.battery_fraction")
        _require_positive_int_or_none(self.applied_policy_version, "UAV.applied_policy_version")
        _require_pose_origin_matches(self.pose_estimate, self.last_status, "UAV.pose_estimate")


# 2. RoleProfile: James; agree behaviour boundaries with the relevant owners.
@dataclass(frozen=True)
class RoleProfile:
    id: str
    kind: RoleKind
    purpose: str
    required_capabilities: frozenset[Capability]
    allowed_task_types: frozenset[TaskKind]
    default_behaviour_profile_id: str
    minimum_dwell_s: float = 0.0  # Scheduler preference; urgent safety overrides it.


# 3. Condition: James owns format; named checks belong to their evidence owners.
@dataclass(frozen=True)
class Condition:
    id: str
    kind: CheckKind
    subject_id: str  # Concrete UAV/task/room/object ID; no arbitrary code or field paths.
    threshold: float | None = None
    capability: Capability | None = None
    required_ids: tuple[str, ...] = ()

    def __post_init__(self) -> None:
        threshold_checks = {
            CheckKind.POSE_FRESH, CheckKind.HEARTBEAT_FRESH,
            CheckKind.POSITION_UNCERTAINTY_BELOW,
        }
        if self.threshold is not None:
            _require_finite(self.threshold, "Condition.threshold")
        if self.kind in threshold_checks:
            if self.threshold is None or self.threshold <= 0:
                raise ValueError("Freshness/uncertainty checks need a positive threshold")
        elif self.threshold is not None:
            raise ValueError("This check does not take a threshold")
        if (self.kind == CheckKind.HAS_CAPABILITY) != (self.capability is not None):
            raise ValueError("Only capability checks require a capability")
        if self.kind == CheckKind.VIEWPOINTS_INSPECTED and not self.required_ids:
            raise ValueError("Viewpoint completion must name at least one viewpoint")
        if self.kind != CheckKind.VIEWPOINTS_INSPECTED and self.required_ids:
            raise ValueError("Only viewpoint checks take required_ids")


@dataclass(frozen=True)
class ConditionResult:
    condition_id: str
    value: TruthValue
    reason: str
    evaluated_at: Stamp
    world_revision: int
    evidence_ids: tuple[str, ...] = ()


@dataclass(frozen=True)
class Guard:
    condition: Condition
    on_unsatisfied: GuardResponse
    on_unknown: GuardResponse = GuardResponse.REQUEST_SAFE_TRANSITION


@dataclass(frozen=True)
class TaskResult:
    summary: str
    provenance: Provenance
    evidence_ids: tuple[str, ...]
    completed_viewpoint_ids: tuple[str, ...] = ()
    unresolved_region_ids: tuple[str, ...] = ()


# 4. Task: James owns lifecycle; Jiahe and subsystem owners create task proposals.
@dataclass(frozen=True)
class Task:
    id: str
    kind: TaskKind
    goal: Goal
    priority: int
    required_capabilities: frozenset[Capability]
    preconditions: tuple[Condition, ...]  # ALL must be satisfied.
    ongoing_guards: tuple[Guard, ...]
    completion_criteria: tuple[Condition, ...]  # ALL; never vacuously complete.
    created: Provenance
    status: TaskStatus = TaskStatus.PENDING
    dependency_task_ids: tuple[str, ...] = ()
    failure_conditions: tuple[Condition, ...] = ()  # ANY satisfied triggers failure.
    progress_timeout_s: float | None = None
    max_attempts: int = 1
    progress_fraction: float | None = None
    result: TaskResult | None = None

    def __post_init__(self) -> None:
        _require_text(self.id, "Task.id")
        if not self.completion_criteria:
            raise ValueError("Every task needs explicit completion criteria")
        _require_int(self.priority, "Task.priority")
        _require_positive_int(self.max_attempts, "Task.max_attempts")
        _require_positive_or_none(self.progress_timeout_s, "Task.progress_timeout_s")
        _require_fraction_or_none(self.progress_fraction, "Task.progress_fraction")
        _require_pose_origin_matches(self.goal.waypoint, self.created, "Task.goal.waypoint")


# 5. Assignment: James; reviewed with Abdal and Jiahe.
@dataclass(frozen=True)
class Assignment:
    id: str
    task_id: str
    uav_id: str
    role_profile_id: str
    behaviour_profile_id: str
    attempt: int
    version: int
    issued_at: Stamp
    status: AssignmentStatus = AssignmentStatus.PROPOSED
    accepted_at: Stamp | None = None
    last_progress_received: Stamp | None = None
    requested_policy_version: int | None = None
    applied_policy_version: int | None = None
    failure_reason: str | None = None

    def __post_init__(self) -> None:
        _require_text(self.id, "Assignment.id")
        _require_text(self.task_id, "Assignment.task_id")
        _require_text(self.uav_id, "Assignment.uav_id")
        _require_text(self.role_profile_id, "Assignment.role_profile_id")
        _require_text(self.behaviour_profile_id, "Assignment.behaviour_profile_id")
        _require_positive_int(self.attempt, "Assignment.attempt")
        _require_positive_int(self.version, "Assignment.version")
        _require_positive_int_or_none(self.requested_policy_version,
                                      "Assignment.requested_policy_version")
        _require_positive_int_or_none(self.applied_policy_version,
                                      "Assignment.applied_policy_version")
        _require_str_or_none(self.failure_reason, "Assignment.failure_reason")


# 6. BehaviourProfile: shared settings; Abdal/Jiahe/Ruixin implement execution.
@dataclass(frozen=True)
class BehaviourProfile:
    id: str
    routine_id: str  # Registered, implemented routine; not dynamically generated code.
    max_speed_mps: float
    altitude_band: AltitudeBand
    obstacle_clearance_m: float
    observation_dwell_s: float
    pose_max_age_s: float
    max_position_stddev_m: float

    def __post_init__(self) -> None:
        positive = (self.max_speed_mps, self.obstacle_clearance_m,
                    self.pose_max_age_s, self.max_position_stddev_m)
        if any(not isfinite(v) or v <= 0 for v in positive):
            raise ValueError("Motion/freshness/uncertainty limits must be positive")
        if not isfinite(self.observation_dwell_s) or self.observation_dwell_s < 0:
            raise ValueError("Observation dwell must be nonnegative")


# 7. Risk: James maintains assessments; evidence supplied by subsystem owners.
@dataclass(frozen=True)
class Risk:
    id: str
    category: str
    description: str
    severity: RiskSeverity
    evidence_confidence: float | None  # An assessment score; not an assumed probability.
    status: RiskStatus
    provenance: Provenance
    affected_region_ids: tuple[str, ...] = ()
    affected_entity_ids: tuple[str, ...] = ()
    evidence_ids: tuple[str, ...] = ()
    review_at: Stamp | None = None


# 8. OperatingConstraint: James issues; Abdal enforces, Jiahe plans around it.
@dataclass(frozen=True)
class OperatingConstraint:
    id: str
    kind: ConstraintKind
    provenance: Provenance
    valid_from: Stamp
    valid_until: Stamp | None = None
    source_risk_id: str | None = None
    applies_to_uav_ids: tuple[str, ...] = ()  # Empty means all UAVs.
    region_id: str | None = None  # None means global scope.
    max_speed_mps: float | None = None
    altitude_band: AltitudeBand | None = None

    def __post_init__(self) -> None:
        if self.kind == ConstraintKind.MAX_SPEED:
            if (self.max_speed_mps is None or not isfinite(self.max_speed_mps)
                    or self.max_speed_mps <= 0):
                raise ValueError("Speed constraint requires a positive limit")
        elif self.max_speed_mps is not None:
            raise ValueError("Only speed constraints take max_speed_mps")
        if (self.kind == ConstraintKind.ALTITUDE_BAND) != (self.altitude_band is not None):
            raise ValueError("Only altitude constraints require an altitude band")
        if self.kind in (ConstraintKind.KEEP_OUT, ConstraintKind.REQUIRE_RESERVATION):
            if self.region_id is None:
                raise ValueError("Keep-out/reservation constraint requires a region")
        if self.valid_until is not None:
            if (self.valid_from.clock_id != self.valid_until.clock_id
                    or self.valid_until.seconds <= self.valid_from.seconds):
                raise ValueError("Constraint interval must share a clock and be ordered")


# 9. ExecutionPolicy: James proposes; Abdal's executor must validate and ACK.
@dataclass(frozen=True)
class ExecutionPolicy:
    id: str
    version: int
    assignment_id: str
    assignment_version: int
    task_id: str
    uav_id: str
    role_profile_id: str
    routine_id: str
    goal: Goal
    resolved_behaviour: BehaviourProfile
    ongoing_guards: tuple[Guard, ...]
    completion_criteria: tuple[Condition, ...]
    failure_conditions: tuple[Condition, ...]
    source_world_revision: int
    source_map_id: str
    source_map_revision: int
    active_constraint_ids: tuple[str, ...]
    excluded_region_ids: tuple[str, ...]
    reservation_ids: tuple[str, ...]
    issued_at: Stamp
    valid_until: Stamp


# 10. Room: Ahmad owns geometry/identity; Ruixin labels; Jiahe coverage estimates.
@dataclass(frozen=True)
class Room:
    id: str
    region: Region
    geometry_provenance: Provenance
    neighbour_room_ids: tuple[str, ...] = ()
    doorway_region_ids: tuple[str, ...] = ()
    label_hypotheses: tuple[LabelHypothesis, ...] = ()
    label_observation_ids: tuple[str, ...] = ()
    object_ids: tuple[str, ...] = ()
    mapping_coverage: CoverageEstimate | None = None
    visual_coverage: CoverageEstimate | None = None
    target_search_coverage: CoverageEstimate | None = None
    supersedes_room_ids: tuple[str, ...] = ()


# 11. MapSnapshot: Ahmad publishes maps, frames and map revisions.
@dataclass(frozen=True)
class MapSnapshot:
    id: str
    provenance: Provenance
    frame_id: str
    resolution_m: float
    width_cells: int
    height_cells: int
    origin: PoseEstimate
    data_ref: str  # Topic/cache reference; occupancy payload remains with mapping.

    def __post_init__(self) -> None:
        _require_pose_origin_matches(self.origin, self.provenance, "MapSnapshot.origin")


# 12. Observation: common envelope; producer owns the typed payload contract.
@dataclass(frozen=True)
class Observation:
    id: str
    kind: str
    source_uav_id: str
    provenance: Provenance
    sensor_frame_id: str
    payload_schema: str
    payload_ref: str  # Versioned external payload: detection, relative pose, etc.
    label_hypotheses: tuple[LabelHypothesis, ...] = ()
    world_pose: PoseEstimate | None = None  # Absent until projection is supported.

    def __post_init__(self) -> None:
        _require_text(self.id, "Observation.id")
        _require_text(self.kind, "Observation.kind")
        _require_text(self.source_uav_id, "Observation.source_uav_id")
        if not isinstance(self.provenance, Provenance):
            raise ValueError("Observation.provenance must be a Provenance")
        _require_text(self.sensor_frame_id, "Observation.sensor_frame_id")
        _require_text(self.payload_schema, "Observation.payload_schema")
        _require_text(self.payload_ref, "Observation.payload_ref")
        _require_pose_origin_matches(self.world_pose, self.provenance, "Observation.world_pose")


# 13. TrackedObject: Ruixin tracking; world positioning agreed with Ahmad.
@dataclass(frozen=True)
class TrackedObject:
    id: str
    provenance: Provenance
    label_hypotheses: tuple[LabelHypothesis, ...]
    observation_ids: tuple[str, ...]
    world_pose: PoseEstimate | None = None
    room_id: str | None = None
    verified_target: bool = False
    verification_evidence_ids: tuple[str, ...] = ()
    supersedes_object_ids: tuple[str, ...] = ()

    def __post_init__(self) -> None:
        _require_pose_origin_matches(self.world_pose, self.provenance, "TrackedObject.world_pose")


# 14. Mission: James; team agrees success metrics and termination rules.
@dataclass(frozen=True)
class Mission:
    id: str
    objective: str
    status: MissionStatus
    started_at: Stamp
    completion_criteria: tuple[Condition, ...]
    time_budget_s: float | None = None
    active_task_ids: tuple[str, ...] = ()
    abort_reason: str | None = None

    def __post_init__(self) -> None:
        _require_text(self.id, "Mission.id")
        if not isinstance(self.status, MissionStatus):
            raise ValueError("Mission.status must be a MissionStatus, not a plain string")


# 15. RegionReservation: James allocates; executor must obey entry/release rules.
@dataclass(frozen=True)
class RegionReservation:
    id: str
    region_id: str
    uav_id: str
    assignment_id: str
    valid_from: Stamp
    review_at: Stamp
    released_at: Stamp | None = None
    # A missing heartbeat or elapsed timer does NOT prove physical vacancy.
    occupancy_state: str = "unknown"
    occupancy_evidence_ids: tuple[str, ...] = ()


# 16. WorldState: James assembles snapshots, without taking over map fusion.
@dataclass(frozen=True)
class WorldState:
    revision: int
    assembled_at: Stamp
    mission: Mission
    map_snapshot: MapSnapshot | None = None
    uavs: tuple[UAV, ...] = ()
    rooms: tuple[Room, ...] = ()
    additional_regions: tuple[Region, ...] = ()  # Doorways, hazards, other regions.
    observations: tuple[Observation, ...] = ()
    objects: tuple[TrackedObject, ...] = ()
    tasks: tuple[Task, ...] = ()
    assignments: tuple[Assignment, ...] = ()
    risks: tuple[Risk, ...] = ()
    constraints: tuple[OperatingConstraint, ...] = ()
    reservations: tuple[RegionReservation, ...] = ()
    policies: tuple[ExecutionPolicy, ...] = ()
    # Accepted producer revisions make mixed-age inputs visible to reviewers.
    producer_revisions: tuple[tuple[str, int], ...] = ()

    def __post_init__(self) -> None:
        collections = (self.uavs, self.rooms, self.additional_regions, self.observations,
                       self.objects, self.tasks, self.assignments, self.risks,
                       self.constraints, self.reservations, self.policies)
        for records in collections:
            identifiers = [record.id for record in records]
            if len(set(identifiers)) != len(identifiers):
                raise ValueError("Duplicate IDs within a WorldState collection")
        records_with_provenance = list(self.observations) + list(self.objects) + list(self.risks)
        if self.map_snapshot:
            records_with_provenance.append(self.map_snapshot)
        sources = [record.provenance for record in records_with_provenance]
        # Nested poses carry their own origin, so check them too.
        if self.map_snapshot:
            sources.append(self.map_snapshot.origin.provenance)
        for uav in self.uavs:
            sources.append(uav.last_status)
            if uav.pose_estimate is not None:
                sources.append(uav.pose_estimate.provenance)
        for record in list(self.observations) + list(self.objects):
            if record.world_pose is not None:
                sources.append(record.world_pose.provenance)
        for task in self.tasks:
            if task.goal.waypoint is not None:
                sources.append(task.goal.waypoint.provenance)
        for room in self.rooms:
            sources.append(room.geometry_provenance)
            for coverage in (room.mapping_coverage, room.visual_coverage, room.target_search_coverage):
                if coverage is not None:
                    sources.append(coverage.provenance)
        if any(source.origin != EvidenceOrigin.OPERATIONAL for source in sources):
            raise ValueError("Evaluation-only evidence cannot populate operational state")
