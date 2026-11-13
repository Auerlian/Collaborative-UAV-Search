"""Small shared-record example built from MOCK data only.

No ROS, Gazebo, flight or perception runs here. Every value below is a
hand-written fixture that shows what each record field means.

Run from the repository root:
    python3 mission_example.py [--output mission-records.json]
"""
from __future__ import annotations

import argparse
import tempfile
from pathlib import Path

from mission_models import (
    Assignment, AssignmentStatus, Capability, CheckKind, Condition, EvidenceOrigin,
    ExecutionState, Goal, HealthStatus, LabelHypothesis, Observation, Point3, PoseEstimate,
    Provenance, Stamp, Task, TaskKind, TaskStatus, UAV,
)
from model_io import read_records, save_records

# Simulation time of one mock run. Stamps on another clock are not comparable.
MOCK_CLOCK = "simulation:mock-run-1"
# The coordinator's own receipt clock, kept separate from the simulation clock.
RECEIVER_CLOCK = "receiver:mock-boot-1"


def sim_time(seconds: float) -> Stamp:
    return Stamp(seconds, MOCK_CLOCK)


def build_uav() -> UAV:
    """uav-1 with an estimated pose in the map frame; covariance is unknown."""
    pose = PoseEstimate(
        position=Point3(1.0, 2.0, 1.0),
        quaternion_xyzw=(0.0, 0.0, 0.0, 1.0),
        frame_id="map",
        provenance=Provenance("mock-localiser", sim_time(11.8), 5),
        covariance=None,
    )
    return UAV(
        id="uav-1",
        capabilities=frozenset({Capability.WAYPOINT_FLIGHT, Capability.RGB_INSPECTION}),
        health=HealthStatus.OPERATIONAL,
        execution_state=ExecutionState.IDLE,
        last_status=Provenance("mock-uav-1-status", sim_time(12.0), 3),
        last_heartbeat_received=Stamp(4.2, RECEIVER_CLOCK),
        pose_estimate=pose,
        battery_fraction=None,
    )


def build_task() -> Task:
    """One pending search task that is complete only when view-a is inspected."""
    views_done = Condition("task-1-views", CheckKind.VIEWPOINTS_INSPECTED, "task-1",
                           required_ids=("view-a",))
    return Task(
        id="task-1",
        kind=TaskKind.SEARCH_ROOM,
        goal=Goal(region_id="room-a", viewpoint_ids=("view-a",)),
        priority=1,
        required_capabilities=frozenset({Capability.RGB_INSPECTION}),
        preconditions=(),
        ongoing_guards=(),
        completion_criteria=(views_done,),
        created=Provenance("mock-coordinator", sim_time(10.0), 1),
        status=TaskStatus.PENDING,
    )


def build_assignment() -> Assignment:
    """First attempt of task-1 on uav-1. It is proposed, not yet accepted."""
    return Assignment(
        id="assignment-1",
        task_id="task-1",
        uav_id="uav-1",
        role_profile_id="finder-default",
        behaviour_profile_id="inspect-slow",
        attempt=1,
        version=1,
        issued_at=sim_time(12.5),
        status=AssignmentStatus.PROPOSED,
    )


def build_operational_observation() -> Observation:
    """A live (mock) camera detection. Its world position is not known yet."""
    return Observation(
        id="obs-1",
        kind="rgb_detection",
        source_uav_id="uav-1",
        provenance=Provenance("mock-detector", sim_time(12.2), 1),
        sensor_frame_id="drone_0/rgbcam",
        payload_schema="mock-detection-v1",
        payload_ref="mock://detections/obs-1",
        label_hypotheses=(LabelHypothesis("pink_block", 0.7, "mock-detector-v0"),),
        world_pose=None,
    )


def build_evaluation_observation() -> Observation:
    """An offline dataset label. It is marked evaluation-only and must stay that way.

    The position comes from the first line of dataset/train/metadata.jsonl
    (the labelled subject box), in the Gazebo world frame.
    """
    dataset_source = Provenance("dataset-capture", Stamp(0.0, "dataset:train-seed-9"), 1,
                                EvidenceOrigin.EVALUATION_ONLY)
    labelled_pose = PoseEstimate(
        position=Point3(-9.41, -4.949, 0.47),
        quaternion_xyzw=(0.0, 0.0, 0.0, 1.0),
        frame_id="world",
        provenance=dataset_source,
    )
    return Observation(
        id="eval-obs-1",
        kind="dataset_label",
        source_uav_id="dataset-camera",
        provenance=dataset_source,
        sensor_frame_id="dataset_camera",
        payload_schema="capture-dataset-metadata",
        payload_ref="dataset/train/metadata.jsonl#line-1",
        label_hypotheses=(LabelHypothesis("Sofa", 1.0, "dataset-label"),),
        world_pose=labelled_pose,
    )


def build_example_records() -> dict:
    return {
        "uavs": (build_uav(),),
        "tasks": (build_task(),),
        "assignments": (build_assignment(),),
        "observations": (build_operational_observation(), build_evaluation_observation()),
    }


def describe(records: dict) -> list[str]:
    lines = []
    for uav in records["uavs"]:
        lines.append(f"UAV {uav.id}: health={uav.health.value}, "
                     f"pose frame={uav.pose_estimate.frame_id}, battery={uav.battery_fraction}")
    for task in records["tasks"]:
        lines.append(f"Task {task.id}: status={task.status.value}")
    for assignment in records["assignments"]:
        lines.append(f"Assignment {assignment.id} (attempt {assignment.attempt} of "
                     f"{assignment.task_id} on {assignment.uav_id}): "
                     f"status={assignment.status.value}")
    for observation in records["observations"]:
        if observation.world_pose is None:
            where = "world pose unknown"
        else:
            where = f"labelled pose in {observation.world_pose.frame_id}"
        lines.append(f"Observation {observation.id}: origin={observation.provenance.origin.value}, "
                     f"{where}")
    return lines


def save_and_read_back(records: dict, path: Path) -> dict:
    save_records(path, records)
    loaded = read_records(path)
    if loaded != records:
        raise AssertionError("Records changed during the save/read round trip")
    return loaded


def main(argv: list[str] | None = None) -> None:
    parser = argparse.ArgumentParser(description="Save and read back mock shared records.")
    parser.add_argument("--output", type=Path,
                        help="where to write the JSON (default: a temporary file)")
    args = parser.parse_args(argv)
    print("Shared record example (mock data, no ROS or flight).")
    records = build_example_records()
    if args.output is not None:
        loaded = save_and_read_back(records, args.output)
        print(f"Saved and read back {args.output}")
    else:
        with tempfile.TemporaryDirectory() as folder:
            loaded = save_and_read_back(records, Path(folder) / "mission-records.json")
        print("Saved and read back a temporary file (use --output PATH to keep it)")
    for line in describe(loaded):
        print(line)


if __name__ == "__main__":
    main()
