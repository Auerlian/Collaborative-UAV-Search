"""Task queue and assignment for mission control, using the coordination kernel.

Local Python only. Routes, UAV status and completion evidence are supplied by
their owners (mocks in the example and tests). Times are seconds on one named
clock. See TASK_ASSIGNMENT.md for the rules and an example run.
"""
from __future__ import annotations

from dataclasses import dataclass, replace

from coordination_kernel import TERMINAL, Execution
from mission_models import Task, TaskStatus


class AssignmentError(ValueError):
    """Bad input given to the task scheduler."""


# A finished task is never reopened by a repeated candidate.
FINISHED = frozenset({TaskStatus.COMPLETED, TaskStatus.FAILED, TaskStatus.CANCELLED})


@dataclass
class TaskEntry:
    """The scheduler's copy of one task, its attempt count and the latest reason."""
    task: Task
    attempts: int = 0
    reason: str = "waiting for an eligible UAV"


@dataclass(frozen=True)
class Candidate:
    """One eligible task/UAV pair with the travel cost supplied by the planner."""
    task_id: str
    uav_id: str
    priority: int  # Smaller number goes first, as in the lab scheduler (0 = most urgent).
    travel_cost_s: float


def rank_assignments(candidates) -> list:
    """Sort by task priority, then travel cost, then task ID, then UAV ID.

    The two IDs make ties give the same answer whatever order the input had.
    """
    return sorted(candidates, key=lambda c: (c.priority, c.travel_cost_s, c.task_id, c.uav_id))


def pick_pairs(ranked) -> list:
    """Walk the ranked list and keep a pair only if its task and UAV are both still free."""
    used_tasks, used_uavs, chosen = set(), set(), []
    for candidate in ranked:
        if candidate.task_id in used_tasks or candidate.uav_id in used_uavs:
            continue
        chosen.append(candidate)
        used_tasks.add(candidate.task_id)
        used_uavs.add(candidate.uav_id)
    return chosen


class TaskScheduler:
    """Holds the task queue, the kernel ledger of attempts and an event log."""

    def __init__(self, run: str) -> None:
        if not isinstance(run, str) or not run:
            raise AssignmentError("The scheduler needs a run ID")
        self.run = run
        self.tasks: dict = {}  # Task ID -> TaskEntry.
        self.ledger: tuple = ()  # Kernel Execution records, one per attempt.
        self.events: list = []

    def log(self, now: float, event: str, **details) -> None:
        self.events.append({"time_s": now, "event": event, "run": self.run, **details})

    def active_attempt(self, task_id: str = None, uav_id: str = None) -> Execution | None:
        """The unresolved attempt that owns this task or UAV, if any."""
        for execution in self.ledger:
            key = execution.proposal.key
            if execution.phase in TERMINAL:
                continue
            if key.task == task_id or key.uav == uav_id:
                return execution
        return None

    def add_task(self, task: Task, now: float) -> str:
        """Create or update a task by its stable ID. Returns and logs what happened.

        A newer `created.revision` replaces the stored copy but keeps the status
        and attempt count. A repeat of the same revision is ignored. Finished
        tasks stay finished. A task that has an unresolved attempt is not changed;
        cancel that attempt first.
        """
        if not isinstance(task, Task):
            raise AssignmentError("add_task needs a Task record")
        outcome = self._store_task(task)
        self.log(now, "task_" + outcome.split(":")[0], task=task.id, detail=outcome)
        return outcome

    def _store_task(self, task: Task) -> str:
        entry = self.tasks.get(task.id)
        if entry is None:
            self.tasks[task.id] = TaskEntry(replace(task, status=TaskStatus.PENDING))
            return "created"
        old = entry.task
        if old.status in FINISHED:
            return f"ignored: task is already {old.status.value}"
        if task.created.revision < old.created.revision:
            return f"ignored: older revision {task.created.revision} after {old.created.revision}"
        if task.created.revision == old.created.revision:
            if _keep_status(task, old) == old:
                return "ignored: duplicate"
            raise AssignmentError(
                f"Task {task.id} revision {task.created.revision} reused with different content")
        owner = self.active_attempt(task_id=task.id)
        if owner is not None:
            return f"ignored: unresolved attempt {owner.proposal.key.assignment}; cancel it first"
        entry.task = _keep_status(task, old)
        return "updated"


def _keep_status(new: Task, old: Task) -> Task:
    """Copy the fields the scheduler maintains, so only supplied fields are compared."""
    return replace(new, status=old.status, result=old.result)
