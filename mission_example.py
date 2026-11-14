"""Save and reload one mock UAV, its search task and its proposed assignment."""
from __future__ import annotations

import argparse
from pathlib import Path
from tempfile import TemporaryDirectory

from mission_models import (
    Assignment, AssignmentStatus, Capability, CheckKind, Condition, EvidenceOrigin,
    ExecutionState, Goal, HealthStatus, LabelHypothesis, Observation, Point3, PoseEstimate,
    Provenance, Stamp, Task, TaskKind, UAV,
)
from model_io import read_records, save_records


def sim_time(seconds: float) -> Stamp:
    return Stamp(seconds, "simulation:mock-run-1")


def build_example_records() -> dict:
    pose = PoseEstimate(Point3(1.0, 2.0, 1.0), (0.0, 0.0, 0.0, 1.0), "map",
                        Provenance("mock-localiser", sim_time(11.8), 5))
    inspection = frozenset({Capability.RGB_INSPECTION})
    uav = UAV(
        id="uav-1",
        capabilities=inspection | {Capability.WAYPOINT_FLIGHT},
        health=HealthStatus.OPERATIONAL,
        execution_state=ExecutionState.IDLE,
        last_status=Provenance("mock-uav-1-status", sim_time(12.0), 3),
        last_heartbeat_received=Stamp(4.2, "receiver:mock-boot-1"),
        pose_estimate=pose,
    )
    task = Task(
        id="task-1",
        kind=TaskKind.SEARCH_ROOM,
        goal=Goal(region_id="room-a", viewpoint_ids=("view-a",)),
        priority=1,
        required_capabilities=inspection,
        preconditions=(),
        ongoing_guards=(),
        completion_criteria=(
            Condition("task-1-views", CheckKind.VIEWPOINTS_INSPECTED, "task-1",
                      required_ids=("view-a",)),
        ),
        created=Provenance("mock-coordinator", sim_time(10.0), 1),
    )
    assignment = Assignment(
        id="assignment-1", task_id=task.id, uav_id=uav.id,
        role_profile_id="finder-default", behaviour_profile_id="inspect-slow",
        attempt=1, version=1, issued_at=sim_time(12.5), status=AssignmentStatus.PROPOSED,
    )
    detection = Observation(
        id="obs-1", kind="rgb_detection", source_uav_id=uav.id,
        provenance=Provenance("mock-detector", sim_time(12.2), 1),
        sensor_frame_id="drone_0/rgbcam", payload_schema="mock-detection-v1",
        payload_ref="mock://detections/obs-1",
        label_hypotheses=(LabelHypothesis("pink_block", 0.7, "mock-detector-v0"),),
    )

    # The dataset has a world position, but the mission must treat it as evaluation data.
    dataset = Provenance("dataset-capture", Stamp(0.0, "dataset:train-seed-9"), 1,
                         EvidenceOrigin.EVALUATION_ONLY)
    label = Observation(
        id="eval-obs-1", kind="dataset_label", source_uav_id="dataset-camera",
        provenance=dataset, sensor_frame_id="dataset_camera",
        payload_schema="capture-dataset-metadata", payload_ref="dataset/train/metadata.jsonl#line-1",
        label_hypotheses=(LabelHypothesis("Sofa", 1.0, "dataset-label"),),
        world_pose=PoseEstimate(Point3(-9.41, -4.949, 0.47), (0.0, 0.0, 0.0, 1.0),
                                "world", dataset),
    )
    return {"uavs": (uav,), "tasks": (task,), "assignments": (assignment,),
            "observations": (detection, label)}


def main(argv: list[str] | None = None) -> None:
    parser = argparse.ArgumentParser(description="Save and read back mock shared records.")
    parser.add_argument("--output", type=Path, help="keep a copy of the JSON at this path")
    output = parser.parse_args(argv).output
    records = build_example_records()
    with TemporaryDirectory() as folder:
        path = output if output is not None else Path(folder) / "mission-records.json"
        save_records(path, records)
        loaded = read_records(path)
    if loaded != records:
        raise ValueError("Records changed during the save and reload")

    task, = loaded["tasks"]
    assignment, = loaded["assignments"]
    detection, label = loaded["observations"]
    print("Saved and reloaded mock mission records.")
    print(f"{task.id} is {task.status.value}. Attempt {assignment.attempt} for "
          f"{assignment.uav_id} is {assignment.status.value}.")
    print(f"{detection.id} has no world pose. {label.id} has origin={label.provenance.origin.value}.")


if __name__ == "__main__":
    main()
