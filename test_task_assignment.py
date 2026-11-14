"""Checks for task assignment, grouped by requirement. Every input is a mock."""
import itertools
import unittest
from dataclasses import replace

from mission_models import (
    Capability, CheckKind, Condition, Goal, Provenance, Stamp, Task, TaskKind, TaskStatus,
)
from task_assignment import (
    AssignmentError, Candidate, TaskScheduler, pick_pairs, rank_assignments,
)

RUN = "test-run"
CLOCK = f"simulation:{RUN}"
INSPECTION = frozenset({Capability.WAYPOINT_FLIGHT, Capability.RGB_INSPECTION,
                        Capability.TARGET_DETECTION})


def at(seconds):
    return Stamp(seconds, CLOCK)


def search_task(task_id="search-a", room="room-a", priority=1, revision=1, max_attempts=2):
    views = (f"{room}-view",)
    return Task(
        id=task_id, kind=TaskKind.SEARCH_ROOM, goal=Goal(region_id=room, viewpoint_ids=views),
        priority=priority, required_capabilities=INSPECTION, preconditions=(),
        ongoing_guards=(),
        completion_criteria=(Condition(f"{task_id}-views", CheckKind.VIEWPOINTS_INSPECTED,
                                       task_id, required_ids=views),),
        created=Provenance("mock-search-planner", at(0), revision), max_attempts=max_attempts,
    )


class TaskQueueTests(unittest.TestCase):
    """TASK-R1: one entry per stable task ID."""

    def test_repeated_candidate_does_not_duplicate_the_task(self):
        scheduler = TaskScheduler(RUN)
        task = search_task()
        self.assertEqual(scheduler.add_task(task, 0), "created")
        self.assertEqual(scheduler.add_task(task, 1), "ignored: duplicate")
        self.assertEqual(list(scheduler.tasks), ["search-a"])
        stored = scheduler.tasks["search-a"].task
        self.assertEqual(stored.goal, task.goal)
        self.assertEqual(stored.priority, 1)
        self.assertEqual(stored.completion_criteria, task.completion_criteria)
        self.assertEqual(stored.status, TaskStatus.PENDING)

    def test_newer_revision_updates_and_older_is_ignored(self):
        scheduler = TaskScheduler(RUN)
        scheduler.add_task(search_task(priority=3), 0)
        self.assertEqual(scheduler.add_task(search_task(priority=0, revision=2), 1), "updated")
        self.assertEqual(scheduler.tasks["search-a"].task.priority, 0)
        result = scheduler.add_task(search_task(priority=5, revision=1), 2)
        self.assertTrue(result.startswith("ignored: older revision"))
        self.assertEqual(scheduler.tasks["search-a"].task.priority, 0)

    def test_reused_revision_with_new_content_is_refused(self):
        scheduler = TaskScheduler(RUN)
        scheduler.add_task(search_task(priority=3), 0)
        with self.assertRaises(AssignmentError):
            scheduler.add_task(search_task(priority=1), 1)

    def test_finished_task_is_not_reopened(self):
        scheduler = TaskScheduler(RUN)
        scheduler.add_task(search_task(), 0)
        entry = scheduler.tasks["search-a"]
        entry.task = replace(entry.task, status=TaskStatus.COMPLETED)
        result = scheduler.add_task(search_task(revision=2), 1)
        self.assertEqual(result, "ignored: task is already completed")


class RankingTests(unittest.TestCase):
    """TASK-R3: priority, then supplied travel cost, then stable IDs."""

    def test_priority_then_cost_then_ids(self):
        pairs = [Candidate("b", "uav-2", 1, 4.0), Candidate("a", "uav-3", 1, 4.0),
                 Candidate("c", "uav-1", 0, 9.0), Candidate("a", "uav-1", 1, 2.0)]
        ranked = rank_assignments(pairs)
        self.assertEqual([(c.task_id, c.uav_id) for c in ranked],
                         [("c", "uav-1"), ("a", "uav-1"), ("a", "uav-3"), ("b", "uav-2")])

    def test_ties_give_the_same_result_for_every_input_order(self):
        pairs = [Candidate("a", "uav-1", 1, 3.0), Candidate("a", "uav-2", 1, 3.0),
                 Candidate("b", "uav-1", 1, 3.0), Candidate("b", "uav-2", 1, 3.0)]
        results = {tuple(pick_pairs(rank_assignments(order)))
                   for order in itertools.permutations(pairs)}
        self.assertEqual(len(results), 1)
        chosen = results.pop()
        self.assertEqual([(c.task_id, c.uav_id) for c in chosen],
                         [("a", "uav-1"), ("b", "uav-2")])

    def test_one_choice_cannot_claim_the_same_task_or_uav_twice(self):
        pairs = [Candidate("a", "uav-1", 0, 1.0), Candidate("a", "uav-2", 0, 2.0),
                 Candidate("b", "uav-1", 0, 1.5), Candidate("b", "uav-3", 0, 5.0)]
        chosen = pick_pairs(rank_assignments(pairs))
        self.assertEqual([(c.task_id, c.uav_id) for c in chosen],
                         [("a", "uav-1"), ("b", "uav-3")])


if __name__ == "__main__":
    unittest.main()
