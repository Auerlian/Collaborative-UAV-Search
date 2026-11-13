"""Checks for the shared mission records (plain Python, mock data only)."""
from __future__ import annotations

import unittest

from coordination_kernel import ASSIGNMENT_STATUS_FOR_PHASE, Phase
from mission_example import build_example_records
from mission_models import AssignmentStatus, TaskStatus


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


if __name__ == "__main__":
    unittest.main()
