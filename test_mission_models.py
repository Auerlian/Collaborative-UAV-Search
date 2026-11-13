"""Checks for the shared mission records (plain Python, mock data only)."""
from __future__ import annotations

import unittest
from dataclasses import replace

from coordination_kernel import ASSIGNMENT_STATUS_FOR_PHASE, Phase, age
from mission_example import build_example_records
from mission_models import (
    AssignmentStatus, EvidenceOrigin, LabelHypothesis, Mission, MissionStatus, Point3,
    PoseEstimate, Provenance, Stamp, TaskStatus, TrackedObject, WorldState,
)


class StateMeaningTests(unittest.TestCase):
    def test_every_kernel_phase_has_one_assignment_status(self):
        self.assertEqual(set(ASSIGNMENT_STATUS_FOR_PHASE), set(Phase))
        for status in ASSIGNMENT_STATUS_FOR_PHASE.values():
            self.assertIsInstance(status, AssignmentStatus)

    def test_renamed_phases(self):
        self.assertEqual(ASSIGNMENT_STATUS_FOR_PHASE[Phase.APPLIED], AssignmentStatus.RUNNING)
        self.assertEqual(ASSIGNMENT_STATUS_FOR_PHASE[Phase.RECONCILE],
                         AssignmentStatus.RECONCILIATION_REQUIRED)

    def test_task_state_is_separate_from_attempt_state(self):
        records = build_example_records()
        task = records["tasks"][0]
        assignment = records["assignments"][0]
        self.assertEqual(assignment.task_id, task.id)
        self.assertEqual(task.status, TaskStatus.PENDING)
        self.assertEqual(assignment.status, AssignmentStatus.PROPOSED)

    def test_example_observation_world_pose_is_unknown(self):
        observation = build_example_records()["observations"][0]
        self.assertIsNone(observation.world_pose)
        self.assertIsNone(build_example_records()["uavs"][0].pose_estimate.covariance)


def example_pose() -> PoseEstimate:
    return build_example_records()["uavs"][0].pose_estimate


class InputValidationTests(unittest.TestCase):
    def test_point_rejects_nan_and_infinity(self):
        for bad in (float("nan"), float("inf"), -float("inf")):
            with self.assertRaises(ValueError):
                Point3(bad, 0.0, 0.0)
        with self.assertRaises(ValueError):
            Point3(True, 0.0, 0.0)

    def test_quaternion_shape_and_values(self):
        pose = example_pose()
        for bad in ((0.0, 0.0, 1.0), (0.0, 0.0, 0.0, float("nan")),
                    (0.0, 0.0, 0.0, float("inf")), (0.0, 0.0, 0.0, 0.0)):
            with self.assertRaises(ValueError):
                replace(pose, quaternion_xyzw=bad)

    def test_covariance_shape_and_values(self):
        pose = example_pose()
        with self.assertRaises(ValueError):
            replace(pose, covariance=(0.0,) * 35)
        with self.assertRaises(ValueError):
            replace(pose, covariance=(0.0,) * 35 + (float("nan"),))
        self.assertEqual(len(replace(pose, covariance=(0.1,) * 36).covariance), 36)

    def test_label_score_range(self):
        for bad in (1.5, -0.1, float("nan")):
            with self.assertRaises(ValueError):
                LabelHypothesis("pink_block", bad, "mock-detector-v0")
        with self.assertRaises(ValueError):
            LabelHypothesis("", 0.5, "mock-detector-v0")

    def test_required_identifiers(self):
        uav = build_example_records()["uavs"][0]
        with self.assertRaises(ValueError):
            replace(uav, id="")
        with self.assertRaises(ValueError):
            Provenance("", Stamp(1.0, "simulation:mock-run-1"), 1)
        with self.assertRaises(ValueError):
            Provenance("mock", Stamp(1.0, "simulation:mock-run-1"), 0)
        assignment = build_example_records()["assignments"][0]
        with self.assertRaises(ValueError):
            replace(assignment, task_id=" ")
        with self.assertRaises(ValueError):
            replace(assignment, attempt=0)

    def test_fractions(self):
        records = build_example_records()
        with self.assertRaises(ValueError):
            replace(records["uavs"][0], battery_fraction=1.2)
        with self.assertRaises(ValueError):
            replace(records["tasks"][0], progress_fraction=float("nan"))

    def test_unknown_values_stay_none(self):
        records = build_example_records()
        self.assertIsNone(records["uavs"][0].battery_fraction)
        self.assertIsNone(records["uavs"][0].pose_estimate.covariance)
        self.assertIsNone(records["observations"][0].world_pose)
        self.assertIsNone(records["tasks"][0].progress_fraction)

    def test_stamps_from_another_run_are_not_comparable(self):
        self.assertIsNone(age(Stamp(5.0, "simulation:run-a"), Stamp(4.0, "simulation:run-b")))
        self.assertIsNone(age(Stamp(4.0, "simulation:run-a"), Stamp(5.0, "simulation:run-a")))
        self.assertEqual(age(Stamp(5.0, "simulation:run-a"), Stamp(4.0, "simulation:run-a")), 1.0)

    def test_observation_from_another_run_is_not_fresh(self):
        observation = build_example_records()["observations"][0]
        now_other_run = Stamp(13.0, "simulation:mock-run-2")
        self.assertIsNone(age(now_other_run, observation.provenance.observed_at))

    def test_labelled_pose_cannot_become_operational(self):
        records = build_example_records()
        uav = records["uavs"][0]
        live, labelled = records["observations"]
        self.assertEqual(labelled.provenance.origin, EvidenceOrigin.EVALUATION_ONLY)
        with self.assertRaises(ValueError):
            replace(uav, pose_estimate=labelled.world_pose)
        with self.assertRaises(ValueError):
            replace(live, world_pose=labelled.world_pose)

    def test_world_state_rejects_nested_evaluation_pose(self):
        records = build_example_records()
        start = Stamp(0.0, "simulation:mock-run-1")
        mission = Mission("mission-1", "Find the target", MissionStatus.RUNNING, start, ())
        live, labelled = records["observations"]
        state = WorldState(1, start, mission, uavs=records["uavs"], observations=(live,))
        self.assertEqual(state.observations, (live,))
        with self.assertRaises(ValueError):
            WorldState(1, start, mission, observations=(labelled,))
        # Bypass the UAV check to prove WorldState checks nested poses itself.
        sneaky = replace(records["uavs"][0], pose_estimate=None)
        object.__setattr__(sneaky, "pose_estimate", labelled.world_pose)
        with self.assertRaises(ValueError):
            WorldState(1, start, mission, uavs=(sneaky,))

    def test_labelled_pose_cannot_become_task_waypoint(self):
        records = build_example_records()
        task = records["tasks"][0]
        labelled = records["observations"][1].world_pose
        with self.assertRaisesRegex(ValueError, "Task.goal.waypoint"):
            replace(task, goal=replace(task.goal, waypoint=labelled))
        start = Stamp(0.0, "simulation:mock-run-1")
        mission = Mission("mission-1", "Find the target", MissionStatus.RUNNING, start, ())
        # Bypass the Task check to prove WorldState checks task waypoints itself.
        sneaky = replace(task)
        object.__setattr__(sneaky, "goal", replace(task.goal, waypoint=labelled))
        with self.assertRaises(ValueError):
            WorldState(1, start, mission, tasks=(sneaky,))

    def test_labelled_pose_cannot_become_tracked_object_pose(self):
        records = build_example_records()
        live, labelled = records["observations"]
        with self.assertRaisesRegex(ValueError, "TrackedObject.world_pose"):
            TrackedObject("object-1", live.provenance, (), (live.id,),
                          world_pose=labelled.world_pose)
        unknown = TrackedObject("object-1", live.provenance, (), (live.id,))
        self.assertIsNone(unknown.world_pose)

    def test_mission_status_must_be_enum(self):
        start = Stamp(0.0, "simulation:mock-run-1")
        with self.assertRaises(ValueError):
            Mission("mission-1", "Find the target", "running", start, ())
        mission = Mission("mission-1", "Find the target", MissionStatus.RUNNING, start, ())
        self.assertEqual(mission.status, MissionStatus.RUNNING)


if __name__ == "__main__":
    unittest.main()
