"""Regression checks for mission records and saved files."""
import json
import unittest
from dataclasses import replace
from pathlib import Path
from tempfile import TemporaryDirectory

from coordination_kernel import age
from mission_example import build_example_records, sim_time
from mission_models import LabelHypothesis, MapSnapshot, Point3, Stamp
from model_io import (
    RecordError, load_records, read_legacy_trace, read_race_summary, read_records,
    records_to_dict, save_records,
)


class MissionRecordTests(unittest.TestCase):
    def test_save_and_reload(self):
        records = build_example_records()
        with TemporaryDirectory() as folder:
            path = Path(folder) / "records.json"
            save_records(path, records)
            self.assertEqual(read_records(path), records)

    def test_invalid_record_values_are_rejected(self):
        records = build_example_records()
        uav = records["uavs"][0]
        with self.assertRaises(ValueError):
            replace(uav, id="")
        with self.assertRaises(ValueError):
            Point3(float("nan"), 0, 0)
        with self.assertRaises(ValueError):
            replace(uav.pose_estimate, quaternion_xyzw=(0.0, 0.0, 0.0, 0.0))
        with self.assertRaises(ValueError):
            replace(uav.pose_estimate, covariance=(0.0,) * 35)
        with self.assertRaises(ValueError):
            LabelHypothesis("target", 1.5, "detector")

    def test_clock_age_requires_same_clock_and_forward_time(self):
        self.assertEqual(age(sim_time(5), sim_time(4)), 1)
        self.assertIsNone(age(sim_time(5), Stamp(4, "simulation:another-run")))
        self.assertIsNone(age(sim_time(4), sim_time(5)))

    def test_labelled_pose_cannot_be_used_by_operational_records(self):
        records = build_example_records()
        uav = records["uavs"][0]
        task = records["tasks"][0]
        live, label = records["observations"]
        pose = label.world_pose
        with self.assertRaisesRegex(ValueError, "UAV.pose_estimate"):
            replace(uav, pose_estimate=pose)
        with self.assertRaisesRegex(ValueError, "Task.goal.waypoint"):
            replace(task, goal=replace(task.goal, waypoint=pose))
        with self.assertRaisesRegex(ValueError, "Observation.world_pose"):
            replace(live, world_pose=pose)
        with self.assertRaisesRegex(ValueError, "MapSnapshot.origin"):
            MapSnapshot("grid", live.provenance, "map", 0.1, 10, 10, pose, "grid-ref")

    def test_saved_pose_origin_is_checked_on_load(self):
        data = records_to_dict(build_example_records())
        data["tasks"][0]["goal"]["waypoint"] = data["observations"][1]["world_pose"]
        with self.assertRaisesRegex(ValueError, "Task.goal.waypoint"):
            load_records(json.dumps(data))

    def test_saved_format_requires_an_integer_version(self):
        data = records_to_dict(build_example_records())
        for version in (2, True, 1.0):
            with self.subTest(version=version):
                data["version"] = version
                with self.assertRaisesRegex(RecordError, "Unsupported version"):
                    load_records(json.dumps(data))

    def test_legacy_trace_and_race_can_still_be_read(self):
        event = {"event": "mission_started", "run": "demo", "time_s": 0}
        race = {"format": "uav-clearance-race-v1", "winner": {"name": "demo"}}
        with TemporaryDirectory() as folder:
            trace_path = Path(folder) / "mission.jsonl"
            race_path = Path(folder) / "race.json"
            trace_path.write_text(json.dumps(event) + "\n", encoding="utf-8")
            race_path.write_text(json.dumps(race), encoding="utf-8")
            self.assertEqual(read_legacy_trace(trace_path), [event])
            self.assertEqual(read_race_summary(race_path), race)


if __name__ == "__main__":
    unittest.main()
