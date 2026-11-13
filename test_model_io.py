"""Checks for explicit record conversion and the legacy lab file readers."""
from __future__ import annotations

import json
import tempfile
import unittest
from pathlib import Path

from mission_example import build_example_records
from mission_models import EvidenceOrigin, TaskStatus
from model_io import (
    RecordError, dump_records, load_records, read_legacy_trace, read_race_summary, read_records,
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


class RejectionTests(unittest.TestCase):
    def test_unsupported_version(self):
        data = example_json()
        data["version"] = 2
        with self.assertRaisesRegex(RecordError, "version 2"):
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
