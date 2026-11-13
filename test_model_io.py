"""Checks for explicit record conversion and the legacy lab file readers."""
from __future__ import annotations

import hashlib
import io
import json
import os
import tempfile
import unittest
from contextlib import redirect_stdout
from dataclasses import replace
from pathlib import Path

import mission_example
from mission_example import build_example_records
from mission_models import (
    AssignmentStatus, Capability, CheckKind, Condition, EvidenceOrigin, ExecutionState, Guard,
    GuardResponse, HealthStatus, Provenance, Stamp, TaskResult, TaskStatus, UAV,
)
from model_io import (
    RecordError, condition_from_dict, condition_to_dict, dump_records, load_records, read_legacy_trace, read_race_summary, read_records,
    records_to_dict, save_records,
)

# Three lines copied unchanged from the lab's recovery-demo.jsonl.
TRACE_EXCERPT = "\n".join([
    '{"command": "start-1", "event": "mission_start_acknowledged", "room": "base", '
    '"run": "phase-1-search", "time_s": 0, "uav": "uav-1"}',
    '{"attempt": "attempt-1", "behaviour": "frontier-survey", "cautious": false, '
    '"destination": "gallery", "event": "assignment_requested", "path": ["base", "gallery"], '
    '"role": "explorer", "run": "phase-1-search", "speed_cap": 0.6, '
    '"task": "frontier-gallery", "time_s": 0, "travel_cost": 1, "uav": "uav-1"}',
    '{"command": "start-1", "event": "mission_start_acknowledged", "room": "base", '
    '"run": "phase-1-search", "time_s": 0, "uav": "uav-3"}',
]) + "\n"

# A trimmed copy of the lab's clearance-race-demo.json (only a few fields kept).
RACE_EXCERPT = {
    "format": "uav-clearance-race-v1",
    "seed": 7,
    "winner": {"name": "mock-winner", "cluster_size": 2, "nearest_task_first": True},
    "lanes": [],
}


def example_json() -> dict:
    return json.loads(dump_records(build_example_records()))


class RoundTripTests(unittest.TestCase):
    def test_example_round_trip_is_equal(self):
        records = build_example_records()
        self.assertEqual(load_records(dump_records(records)), records)

    def test_round_trip_through_a_file(self):
        records = build_example_records()
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "records.json"
            save_records(path, records)
            self.assertEqual(read_records(path), records)

    def test_evaluation_observation_keeps_its_origin(self):
        loaded = load_records(dump_records(build_example_records()))
        labelled = loaded["observations"][1]
        self.assertIs(labelled.provenance.origin, EvidenceOrigin.EVALUATION_ONLY)
        self.assertIs(labelled.world_pose.provenance.origin, EvidenceOrigin.EVALUATION_ONLY)
        self.assertIs(loaded["observations"][0].provenance.origin, EvidenceOrigin.OPERATIONAL)

    def test_enums_and_unknown_values_come_back(self):
        loaded = load_records(dump_records(build_example_records()))
        self.assertIs(loaded["tasks"][0].status, TaskStatus.PENDING)
        self.assertIsNone(loaded["uavs"][0].battery_fraction)
        self.assertIsNone(loaded["uavs"][0].pose_estimate.covariance)
        self.assertIsNone(loaded["observations"][0].world_pose)


def every_state_records() -> dict:
    """Mock records using every task/attempt state, unknown health and optional fields."""
    base = build_example_records()
    task, assignment, uav = base["tasks"][0], base["assignments"][0], base["uavs"][0]
    when = Stamp(13.0, "simulation:mock-run-1")
    source = Provenance("mock-coordinator", when, 2)
    fresh_pose = Condition("pose-fresh", CheckKind.POSE_FRESH, "uav-1", threshold=2.0)
    capable = Condition("can-inspect", CheckKind.HAS_CAPABILITY, "uav-1",
                        capability=Capability.RGB_INSPECTION)
    full_task = replace(
        task, id="task-full", goal=replace(task.goal, waypoint=uav.pose_estimate),
        preconditions=(capable,),
        ongoing_guards=(Guard(fresh_pose, GuardResponse.REQUEST_REPLAN),),
        dependency_task_ids=("task-1",),
        failure_conditions=(Condition("blocked", CheckKind.ROOM_ACCESSIBLE, "room-a"),),
        progress_timeout_s=30.0, max_attempts=3, progress_fraction=0.5,
        result=TaskResult("mock summary", source, ("obs-1",), ("view-a",), ("region-b",)),
    )
    tasks = tuple(replace(task, id=f"task-{status.value}", status=status)
                  for status in TaskStatus) + (full_task,)
    assignments = tuple(replace(assignment, id=f"assignment-{status.value}", status=status)
                        for status in AssignmentStatus)
    assignments += (replace(assignment, id="assignment-full", version=2, accepted_at=when,
                            last_progress_received=when, requested_policy_version=4,
                            applied_policy_version=3, failure_reason="mock reason"),)
    unknown_uav = UAV("uav-2", frozenset(), HealthStatus.UNKNOWN, ExecutionState.UNKNOWN,
                      Provenance("mock-uav-2-status", when, 1))
    covariance_pose = replace(uav.pose_estimate, covariance=tuple(0.01 * i for i in range(36)))
    return {
        "uavs": (uav, unknown_uav, replace(uav, id="uav-3", pose_estimate=covariance_pose,
                                           battery_fraction=0.8, active_assignment_id="a-9",
                                           applied_policy_version=2)),
        "tasks": tasks,
        "assignments": assignments,
        "observations": base["observations"],
    }


class FullRoundTripTests(unittest.TestCase):
    def test_every_state_and_optional_field_round_trips(self):
        records = every_state_records()
        loaded = load_records(dump_records(records))
        self.assertEqual(loaded, records)
        self.assertEqual({task.status for task in loaded["tasks"]}, set(TaskStatus))
        self.assertEqual({item.status for item in loaded["assignments"]}, set(AssignmentStatus))
        self.assertIs(loaded["uavs"][1].health, HealthStatus.UNKNOWN)
        self.assertIs(loaded["uavs"][1].execution_state, ExecutionState.UNKNOWN)
        self.assertIsNone(loaded["uavs"][1].pose_estimate)
        self.assertIsNone(loaded["uavs"][1].last_heartbeat_received)

    def test_json_is_deterministic_and_finite(self):
        records = every_state_records()
        text = dump_records(records)
        self.assertEqual(text, dump_records(load_records(text)))
        self.assertNotIn("NaN", text)
        self.assertNotIn("Infinity", text)

    def test_writer_refuses_non_finite_value(self):
        records = build_example_records()
        uav = records["uavs"][0]
        object.__setattr__(uav, "battery_fraction", float("nan"))  # Bypass the record check.
        with self.assertRaises(ValueError):
            dump_records(records)

    def test_records_to_dict_writes_format_and_version(self):
        data = records_to_dict(build_example_records())
        self.assertEqual((data["format"], data["version"]), ("uav-mission-records", 1))


class ExampleScriptTests(unittest.TestCase):
    def test_example_main_writes_readable_records(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "out.json"
            with redirect_stdout(io.StringIO()) as output:
                mission_example.main(["--output", str(path)])
            self.assertEqual(read_records(path), build_example_records())
        self.assertIn("origin=evaluation_only", output.getvalue())


def sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


LAB_DIR = os.environ.get("MISSION_LAB_DIR")


@unittest.skipUnless(LAB_DIR, "set MISSION_LAB_DIR to the lab folder to read its saved files")
class LabArtifactTests(unittest.TestCase):
    def test_recovery_trace_is_read_without_changes(self):
        path = Path(LAB_DIR) / "recovery-demo.jsonl"
        before = sha256(path)
        events = read_legacy_trace(path)
        self.assertEqual(len(events), 62)
        self.assertEqual(events[0]["event"], "mission_started")
        self.assertEqual(sha256(path), before)

    def test_race_summary_is_read_without_changes(self):
        path = Path(LAB_DIR) / "clearance-race-demo.json"
        before = sha256(path)
        race = read_race_summary(path)
        self.assertEqual(race["format"], "uav-clearance-race-v1")
        self.assertIn("name", race["winner"])
        self.assertEqual(sha256(path), before)


class RejectionTests(unittest.TestCase):
    def test_unsupported_version(self):
        data = example_json()
        data["version"] = 2
        with self.assertRaisesRegex(RecordError, "version 2"):
            load_records(json.dumps(data))
        for odd in (True, 1.0, "1"):
            with self.subTest(version=odd):
                data["version"] = odd
                with self.assertRaisesRegex(RecordError, "Unsupported version"):
                    load_records(json.dumps(data))

    def test_wrong_format(self):
        data = example_json()
        data["format"] = "something-else"
        with self.assertRaisesRegex(RecordError, "format"):
            load_records(json.dumps(data))

    def test_unknown_enum_value(self):
        data = example_json()
        data["tasks"][0]["status"] = "half_done"
        with self.assertRaisesRegex(RecordError, "Task.status"):
            load_records(json.dumps(data))

    def test_missing_and_extra_keys(self):
        data = example_json()
        del data["uavs"][0]["health"]
        with self.assertRaisesRegex(RecordError, "UAV is missing field.*health"):
            load_records(json.dumps(data))
        data = example_json()
        data["assignments"][0]["role"] = "finder"
        with self.assertRaisesRegex(RecordError, "Assignment has unsupported field.*role"):
            load_records(json.dumps(data))

    def test_nan_token_rejected(self):
        text = dump_records(build_example_records()).replace('"x": 1.0', '"x": NaN', 1)
        self.assertIn("NaN", text)
        with self.assertRaisesRegex(RecordError, "NaN"):
            load_records(text)

    def test_invalid_value_rejected_by_record_check(self):
        data = example_json()
        data["observations"][0]["label_hypotheses"][0]["score"] = 1.5
        with self.assertRaises(ValueError):
            load_records(json.dumps(data))

    def test_copied_label_pose_rejected_on_load(self):
        data = example_json()
        data["observations"][0]["world_pose"] = data["observations"][1]["world_pose"]
        with self.assertRaisesRegex(ValueError, "evaluation-only"):
            load_records(json.dumps(data))

    def test_wrong_typed_fields_rejected_on_load(self):
        cases = (
            ("tasks", "priority", "high", "Task.priority"),
            ("tasks", "priority", True, "Task.priority"),
            ("tasks", "max_attempts", "x", "Task.max_attempts"),
            ("tasks", "progress_timeout_s", "soon", "Task.progress_timeout_s"),
            ("uavs", "applied_policy_version", "v", "UAV.applied_policy_version"),
            ("assignments", "requested_policy_version", 0,
             "Assignment.requested_policy_version"),
            ("assignments", "failure_reason", 5, "Assignment.failure_reason"),
        )
        for collection, field, value, message in cases:
            with self.subTest(field=field, value=value):
                data = example_json()
                data[collection][0][field] = value
                with self.assertRaisesRegex(ValueError, message):
                    load_records(json.dumps(data))

    def test_string_threshold_rejected_on_load(self):
        saved = condition_to_dict(Condition("fresh", CheckKind.POSE_FRESH, "uav-1", 2.0))
        self.assertEqual(condition_from_dict(saved).threshold, 2.0)
        saved["threshold"] = "2.0"
        with self.assertRaisesRegex(ValueError, "Condition.threshold"):
            condition_from_dict(saved)

    def test_label_pose_as_task_waypoint_rejected_on_load(self):
        data = example_json()
        data["tasks"][0]["goal"]["waypoint"] = data["observations"][1]["world_pose"]
        with self.assertRaisesRegex(ValueError, "Task.goal.waypoint"):
            load_records(json.dumps(data))


class LegacyReaderTests(unittest.TestCase):
    def test_trace_excerpt_is_read_as_plain_events(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "trace.jsonl"
            path.write_text(TRACE_EXCERPT, encoding="utf-8")
            events = read_legacy_trace(path)
            self.assertEqual(path.read_text(encoding="utf-8"), TRACE_EXCERPT)
        self.assertEqual(len(events), 3)
        self.assertEqual(events[1]["event"], "assignment_requested")
        self.assertEqual(events[1]["path"], ["base", "gallery"])

    def test_trace_line_without_run_is_rejected(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "trace.jsonl"
            path.write_text('{"event": "x", "time_s": 0}\n', encoding="utf-8")
            with self.assertRaisesRegex(RecordError, "line 1"):
                read_legacy_trace(path)

    def test_race_summary_excerpt(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "race.json"
            path.write_text(json.dumps(RACE_EXCERPT), encoding="utf-8")
            self.assertEqual(read_race_summary(path), RACE_EXCERPT)

    def test_wrong_race_format(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "race.json"
            path.write_text(json.dumps(dict(RACE_EXCERPT, format="uav-clearance-race-v2")),
                            encoding="utf-8")
            with self.assertRaisesRegex(RecordError, "format"):
                read_race_summary(path)


if __name__ == "__main__":
    unittest.main()
