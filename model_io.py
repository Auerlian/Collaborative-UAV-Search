"""Explicit JSON conversion for the shared mission records.

Only the records listed here are supported. Each record has a pair of functions:
``<record>_to_dict`` writes a plain dictionary and ``<record>_from_dict`` reads it
back and checks that exactly the expected keys are present. Enums are written as
their string value, ``None`` as JSON null, tuples and frozensets as lists.

A saved bundle looks like ``{"format": "uav-mission-records", "version": 1,
"uavs": [...], "tasks": [...], "assignments": [...], "observations": [...]}``.

The two legacy readers at the bottom read the lab's old trace and race files
as plain dictionaries. They never rewrite those files.
"""
from __future__ import annotations

import json
from pathlib import Path

from mission_models import (
    Assignment, AssignmentStatus, Capability, CheckKind, Condition, EvidenceOrigin,
    ExecutionState, Goal, Guard, GuardResponse, HealthStatus, LabelHypothesis, Observation,
    Point3, PoseEstimate, Provenance, Stamp, Task, TaskKind, TaskResult, TaskStatus, UAV,
)

SUPPORTED_FORMAT = "uav-mission-records"
SUPPORTED_VERSION = 1
RECORD_LISTS = ("uavs", "tasks", "assignments", "observations")
LEGACY_RACE_FORMAT = "uav-clearance-race-v1"


class RecordError(ValueError):
    """A saved record has the wrong format, version, keys or values."""


# Small shared helpers.
def _check_keys(data: object, expected: tuple[str, ...], record_name: str) -> dict:
    if not isinstance(data, dict):
        raise RecordError(f"{record_name} must be a JSON object")
    missing = sorted(set(expected) - set(data))
    extra = sorted(set(data) - set(expected))
    if missing:
        raise RecordError(f"{record_name} is missing field(s): {', '.join(missing)}")
    if extra:
        raise RecordError(f"{record_name} has unsupported field(s): {', '.join(extra)}")
    return data


def _enum(enum_type, value: object, field: str):
    if not isinstance(value, str):
        raise RecordError(f"{field} must be a string enum value")
    try:
        return enum_type(value)
    except ValueError:
        raise RecordError(f"{field} has unknown value {value!r}") from None


def _list(value: object, field: str) -> list:
    if not isinstance(value, list):
        raise RecordError(f"{field} must be a list")
    return value


def _strings(value: object, field: str) -> tuple[str, ...]:
    items = _list(value, field)
    if any(not isinstance(item, str) for item in items):
        raise RecordError(f"{field} must be a list of strings")
    return tuple(items)


def _enum_set(enum_type, value: object, field: str) -> frozenset:
    return frozenset(_enum(enum_type, item, field) for item in _list(value, field))


def _enum_values(items) -> list[str]:
    return sorted(item.value for item in items)


def _bool(value: object, field: str) -> bool:
    if type(value) is not bool:
        raise RecordError(f"{field} must be true or false")
    return value


def _optional(convert, value):
    return None if value is None else convert(value)


def _reject_constant(token: str):
    raise RecordError(f"JSON constant {token} is not allowed (values must be finite)")


# Supporting value records.
def stamp_to_dict(stamp: Stamp) -> dict:
    return {"seconds": stamp.seconds, "clock_id": stamp.clock_id}


def stamp_from_dict(data: object) -> Stamp:
    data = _check_keys(data, ("seconds", "clock_id"), "Stamp")
    return Stamp(data["seconds"], data["clock_id"])


def provenance_to_dict(provenance: Provenance) -> dict:
    return {
        "producer": provenance.producer,
        "observed_at": stamp_to_dict(provenance.observed_at),
        "revision": provenance.revision,
        "origin": provenance.origin.value,
    }


def provenance_from_dict(data: object) -> Provenance:
    data = _check_keys(data, ("producer", "observed_at", "revision", "origin"), "Provenance")
    return Provenance(
        data["producer"],
        stamp_from_dict(data["observed_at"]),
        data["revision"],
        _enum(EvidenceOrigin, data["origin"], "Provenance.origin"),
    )


def point3_to_dict(point: Point3) -> dict:
    return {"x": point.x, "y": point.y, "z": point.z}


def point3_from_dict(data: object) -> Point3:
    data = _check_keys(data, ("x", "y", "z"), "Point3")
    return Point3(data["x"], data["y"], data["z"])


def pose_to_dict(pose: PoseEstimate) -> dict:
    return {
        "position": point3_to_dict(pose.position),
        "quaternion_xyzw": list(pose.quaternion_xyzw),
        "frame_id": pose.frame_id,
        "provenance": provenance_to_dict(pose.provenance),
        "covariance": _optional(list, pose.covariance),
    }


def pose_from_dict(data: object) -> PoseEstimate:
    keys = ("position", "quaternion_xyzw", "frame_id", "provenance", "covariance")
    data = _check_keys(data, keys, "PoseEstimate")
    covariance = data["covariance"]
    if covariance is not None:
        covariance = tuple(_list(covariance, "PoseEstimate.covariance"))
    return PoseEstimate(
        point3_from_dict(data["position"]),
        tuple(_list(data["quaternion_xyzw"], "PoseEstimate.quaternion_xyzw")),
        data["frame_id"],
        provenance_from_dict(data["provenance"]),
        covariance,
    )


def label_to_dict(label: LabelHypothesis) -> dict:
    return {
        "label": label.label,
        "score": label.score,
        "model_id": label.model_id,
        "calibrated_probability": label.calibrated_probability,
    }


def label_from_dict(data: object) -> LabelHypothesis:
    keys = ("label", "score", "model_id", "calibrated_probability")
    data = _check_keys(data, keys, "LabelHypothesis")
    return LabelHypothesis(
        data["label"], data["score"], data["model_id"],
        _bool(data["calibrated_probability"], "LabelHypothesis.calibrated_probability"),
    )


def goal_to_dict(goal: Goal) -> dict:
    return {
        "region_id": goal.region_id,
        "target_id": goal.target_id,
        "waypoint": _optional(pose_to_dict, goal.waypoint),
        "viewpoint_ids": list(goal.viewpoint_ids),
    }


def goal_from_dict(data: object) -> Goal:
    data = _check_keys(data, ("region_id", "target_id", "waypoint", "viewpoint_ids"), "Goal")
    return Goal(
        data["region_id"],
        data["target_id"],
        _optional(pose_from_dict, data["waypoint"]),
        _strings(data["viewpoint_ids"], "Goal.viewpoint_ids"),
    )


def condition_to_dict(condition: Condition) -> dict:
    return {
        "id": condition.id,
        "kind": condition.kind.value,
        "subject_id": condition.subject_id,
        "threshold": condition.threshold,
        "capability": _optional(lambda capability: capability.value, condition.capability),
        "required_ids": list(condition.required_ids),
    }


def condition_from_dict(data: object) -> Condition:
    keys = ("id", "kind", "subject_id", "threshold", "capability", "required_ids")
    data = _check_keys(data, keys, "Condition")
    capability = data["capability"]
    if capability is not None:
        capability = _enum(Capability, capability, "Condition.capability")
    return Condition(
        data["id"],
        _enum(CheckKind, data["kind"], "Condition.kind"),
        data["subject_id"],
        data["threshold"],
        capability,
        _strings(data["required_ids"], "Condition.required_ids"),
    )


def guard_to_dict(guard: Guard) -> dict:
    return {
        "condition": condition_to_dict(guard.condition),
        "on_unsatisfied": guard.on_unsatisfied.value,
        "on_unknown": guard.on_unknown.value,
    }


def guard_from_dict(data: object) -> Guard:
    data = _check_keys(data, ("condition", "on_unsatisfied", "on_unknown"), "Guard")
    return Guard(
        condition_from_dict(data["condition"]),
        _enum(GuardResponse, data["on_unsatisfied"], "Guard.on_unsatisfied"),
        _enum(GuardResponse, data["on_unknown"], "Guard.on_unknown"),
    )


def task_result_to_dict(result: TaskResult) -> dict:
    return {
        "summary": result.summary,
        "provenance": provenance_to_dict(result.provenance),
        "evidence_ids": list(result.evidence_ids),
        "completed_viewpoint_ids": list(result.completed_viewpoint_ids),
        "unresolved_region_ids": list(result.unresolved_region_ids),
    }


def task_result_from_dict(data: object) -> TaskResult:
    keys = ("summary", "provenance", "evidence_ids", "completed_viewpoint_ids",
            "unresolved_region_ids")
    data = _check_keys(data, keys, "TaskResult")
    return TaskResult(
        data["summary"],
        provenance_from_dict(data["provenance"]),
        _strings(data["evidence_ids"], "TaskResult.evidence_ids"),
        _strings(data["completed_viewpoint_ids"], "TaskResult.completed_viewpoint_ids"),
        _strings(data["unresolved_region_ids"], "TaskResult.unresolved_region_ids"),
    )


# Main records.
UAV_KEYS = ("id", "capabilities", "health", "execution_state", "last_status",
            "last_heartbeat_received", "pose_estimate", "active_assignment_id",
            "applied_policy_version", "battery_fraction")


def uav_to_dict(uav: UAV) -> dict:
    return {
        "id": uav.id,
        "capabilities": _enum_values(uav.capabilities),
        "health": uav.health.value,
        "execution_state": uav.execution_state.value,
        "last_status": provenance_to_dict(uav.last_status),
        "last_heartbeat_received": _optional(stamp_to_dict, uav.last_heartbeat_received),
        "pose_estimate": _optional(pose_to_dict, uav.pose_estimate),
        "active_assignment_id": uav.active_assignment_id,
        "applied_policy_version": uav.applied_policy_version,
        "battery_fraction": uav.battery_fraction,
    }


def uav_from_dict(data: object) -> UAV:
    data = _check_keys(data, UAV_KEYS, "UAV")
    return UAV(
        id=data["id"],
        capabilities=_enum_set(Capability, data["capabilities"], "UAV.capabilities"),
        health=_enum(HealthStatus, data["health"], "UAV.health"),
        execution_state=_enum(ExecutionState, data["execution_state"], "UAV.execution_state"),
        last_status=provenance_from_dict(data["last_status"]),
        last_heartbeat_received=_optional(stamp_from_dict, data["last_heartbeat_received"]),
        pose_estimate=_optional(pose_from_dict, data["pose_estimate"]),
        active_assignment_id=data["active_assignment_id"],
        applied_policy_version=data["applied_policy_version"],
        battery_fraction=data["battery_fraction"],
    )


TASK_KEYS = ("id", "kind", "goal", "priority", "required_capabilities", "preconditions",
             "ongoing_guards", "completion_criteria", "created", "status",
             "dependency_task_ids", "failure_conditions", "progress_timeout_s",
             "max_attempts", "progress_fraction", "result")


def task_to_dict(task: Task) -> dict:
    return {
        "id": task.id,
        "kind": task.kind.value,
        "goal": goal_to_dict(task.goal),
        "priority": task.priority,
        "required_capabilities": _enum_values(task.required_capabilities),
        "preconditions": [condition_to_dict(item) for item in task.preconditions],
        "ongoing_guards": [guard_to_dict(item) for item in task.ongoing_guards],
        "completion_criteria": [condition_to_dict(item) for item in task.completion_criteria],
        "created": provenance_to_dict(task.created),
        "status": task.status.value,
        "dependency_task_ids": list(task.dependency_task_ids),
        "failure_conditions": [condition_to_dict(item) for item in task.failure_conditions],
        "progress_timeout_s": task.progress_timeout_s,
        "max_attempts": task.max_attempts,
        "progress_fraction": task.progress_fraction,
        "result": _optional(task_result_to_dict, task.result),
    }


def _conditions(value: object, field: str) -> tuple[Condition, ...]:
    return tuple(condition_from_dict(item) for item in _list(value, field))


def task_from_dict(data: object) -> Task:
    data = _check_keys(data, TASK_KEYS, "Task")
    guards = tuple(guard_from_dict(item)
                   for item in _list(data["ongoing_guards"], "Task.ongoing_guards"))
    return Task(
        id=data["id"],
        kind=_enum(TaskKind, data["kind"], "Task.kind"),
        goal=goal_from_dict(data["goal"]),
        priority=data["priority"],
        required_capabilities=_enum_set(Capability, data["required_capabilities"],
                                        "Task.required_capabilities"),
        preconditions=_conditions(data["preconditions"], "Task.preconditions"),
        ongoing_guards=guards,
        completion_criteria=_conditions(data["completion_criteria"], "Task.completion_criteria"),
        created=provenance_from_dict(data["created"]),
        status=_enum(TaskStatus, data["status"], "Task.status"),
        dependency_task_ids=_strings(data["dependency_task_ids"], "Task.dependency_task_ids"),
        failure_conditions=_conditions(data["failure_conditions"], "Task.failure_conditions"),
        progress_timeout_s=data["progress_timeout_s"],
        max_attempts=data["max_attempts"],
        progress_fraction=data["progress_fraction"],
        result=_optional(task_result_from_dict, data["result"]),
    )


ASSIGNMENT_KEYS = ("id", "task_id", "uav_id", "role_profile_id", "behaviour_profile_id",
                   "attempt", "version", "issued_at", "status", "accepted_at",
                   "last_progress_received", "requested_policy_version",
                   "applied_policy_version", "failure_reason")


def assignment_to_dict(assignment: Assignment) -> dict:
    return {
        "id": assignment.id,
        "task_id": assignment.task_id,
        "uav_id": assignment.uav_id,
        "role_profile_id": assignment.role_profile_id,
        "behaviour_profile_id": assignment.behaviour_profile_id,
        "attempt": assignment.attempt,
        "version": assignment.version,
        "issued_at": stamp_to_dict(assignment.issued_at),
        "status": assignment.status.value,
        "accepted_at": _optional(stamp_to_dict, assignment.accepted_at),
        "last_progress_received": _optional(stamp_to_dict, assignment.last_progress_received),
        "requested_policy_version": assignment.requested_policy_version,
        "applied_policy_version": assignment.applied_policy_version,
        "failure_reason": assignment.failure_reason,
    }


def assignment_from_dict(data: object) -> Assignment:
    data = _check_keys(data, ASSIGNMENT_KEYS, "Assignment")
    return Assignment(
        id=data["id"],
        task_id=data["task_id"],
        uav_id=data["uav_id"],
        role_profile_id=data["role_profile_id"],
        behaviour_profile_id=data["behaviour_profile_id"],
        attempt=data["attempt"],
        version=data["version"],
        issued_at=stamp_from_dict(data["issued_at"]),
        status=_enum(AssignmentStatus, data["status"], "Assignment.status"),
        accepted_at=_optional(stamp_from_dict, data["accepted_at"]),
        last_progress_received=_optional(stamp_from_dict, data["last_progress_received"]),
        requested_policy_version=data["requested_policy_version"],
        applied_policy_version=data["applied_policy_version"],
        failure_reason=data["failure_reason"],
    )


OBSERVATION_KEYS = ("id", "kind", "source_uav_id", "provenance", "sensor_frame_id",
                    "payload_schema", "payload_ref", "label_hypotheses", "world_pose")


def observation_to_dict(observation: Observation) -> dict:
    return {
        "id": observation.id,
        "kind": observation.kind,
        "source_uav_id": observation.source_uav_id,
        "provenance": provenance_to_dict(observation.provenance),
        "sensor_frame_id": observation.sensor_frame_id,
        "payload_schema": observation.payload_schema,
        "payload_ref": observation.payload_ref,
        "label_hypotheses": [label_to_dict(item) for item in observation.label_hypotheses],
        "world_pose": _optional(pose_to_dict, observation.world_pose),
    }


def observation_from_dict(data: object) -> Observation:
    data = _check_keys(data, OBSERVATION_KEYS, "Observation")
    labels = tuple(label_from_dict(item)
                   for item in _list(data["label_hypotheses"], "Observation.label_hypotheses"))
    return Observation(
        id=data["id"],
        kind=data["kind"],
        source_uav_id=data["source_uav_id"],
        provenance=provenance_from_dict(data["provenance"]),
        sensor_frame_id=data["sensor_frame_id"],
        payload_schema=data["payload_schema"],
        payload_ref=data["payload_ref"],
        label_hypotheses=labels,
        world_pose=_optional(pose_from_dict, data["world_pose"]),
    )


# Versioned bundle of records.
WRITERS = {"uavs": uav_to_dict, "tasks": task_to_dict,
           "assignments": assignment_to_dict, "observations": observation_to_dict}
READERS = {"uavs": uav_from_dict, "tasks": task_from_dict,
           "assignments": assignment_from_dict, "observations": observation_from_dict}


def records_to_dict(records: dict) -> dict:
    """records has the keys uavs, tasks, assignments and observations (tuples)."""
    _check_keys(records, RECORD_LISTS, "records")
    data = {"format": SUPPORTED_FORMAT, "version": SUPPORTED_VERSION}
    for name in RECORD_LISTS:
        data[name] = [WRITERS[name](record) for record in records[name]]
    return data


def records_from_dict(data: object) -> dict:
    if not isinstance(data, dict):
        raise RecordError("Saved records must be a JSON object")
    if data.get("format") != SUPPORTED_FORMAT:
        raise RecordError(f"Unsupported format {data.get('format')!r}; "
                          f"expected {SUPPORTED_FORMAT!r}")
    version = data.get("version")
    if type(version) is not int or version != SUPPORTED_VERSION:
        raise RecordError(f"Unsupported version {data.get('version')!r}; "
                          f"this code reads version {SUPPORTED_VERSION}")
    data = _check_keys(data, ("format", "version") + RECORD_LISTS, "records")
    records = {}
    for name in RECORD_LISTS:
        records[name] = tuple(READERS[name](item) for item in _list(data[name], name))
    return records


def dump_records(records: dict) -> str:
    return json.dumps(records_to_dict(records), indent=2, sort_keys=True, allow_nan=False)


def load_records(text: str) -> dict:
    try:
        data = json.loads(text, parse_constant=_reject_constant)
    except json.JSONDecodeError as error:
        raise RecordError(f"Saved records are not valid JSON: {error}") from None
    return records_from_dict(data)


def save_records(path, records: dict) -> None:
    Path(path).write_text(dump_records(records) + "\n", encoding="utf-8")


def read_records(path) -> dict:
    return load_records(Path(path).read_text(encoding="utf-8"))


# Legacy lab files: read as plain dictionaries, never converted or rewritten.
def _check_legacy_event(event: object, line_number: int) -> dict:
    if not isinstance(event, dict):
        raise RecordError(f"Trace line {line_number} is not a JSON object")
    time_s = event.get("time_s")
    if isinstance(time_s, bool) or not isinstance(time_s, (int, float)):
        raise RecordError(f"Trace line {line_number} needs a numeric time_s")
    if not isinstance(event.get("event"), str) or not isinstance(event.get("run"), str):
        raise RecordError(f"Trace line {line_number} needs string event and run fields")
    return event


def read_legacy_trace(path) -> list[dict]:
    """Read an old mission trace (.jsonl, one event object per line)."""
    events = []
    lines = Path(path).read_text(encoding="utf-8").splitlines()
    for line_number, line in enumerate(lines, start=1):
        if not line.strip():
            continue
        try:
            event = json.loads(line, parse_constant=_reject_constant)
        except json.JSONDecodeError as error:
            raise RecordError(f"Trace line {line_number} is not valid JSON: {error}") from None
        events.append(_check_legacy_event(event, line_number))
    return events


def read_race_summary(path) -> dict:
    """Read an old clearance-race summary (.json) and check its format marker."""
    try:
        race = json.loads(Path(path).read_text(encoding="utf-8"),
                          parse_constant=_reject_constant)
    except json.JSONDecodeError as error:
        raise RecordError(f"Race summary is not valid JSON: {error}") from None
    if not isinstance(race, dict) or race.get("format") != LEGACY_RACE_FORMAT:
        raise RecordError(f"Race summary format must be {LEGACY_RACE_FORMAT!r}")
    if not isinstance(race.get("winner"), dict):
        raise RecordError("Race summary needs a winner object")
    return race
