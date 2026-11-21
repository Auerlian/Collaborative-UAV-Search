"""Operational composition point for the team's fleet coordination modules.

This layer owns the shared scheduler, role assignment, collaboration inbox and
risk register. ROS/Gazebo adapters remain responsible for converting validated
telemetry, routes and reports into the domain records consumed here.
"""
from __future__ import annotations

from risk_management import RiskRegister
from role_assignment import RoleAssigner, RoleRules
from collaboration import Collaboration, Inbox, Message


class FleetCoordinator:
    """Compose coordination modules around one run-scoped TaskScheduler.

    The coordinator deliberately accepts route results and UAV records from
    callers. It does not synthesize a route from Euclidean distance or turn
    pose data into flight authority.
    """

    def __init__(self, scheduler, fleet, role_rules: RoleRules, *,
                 inbox: Inbox | None = None, authorised_operators=(),
                 closeout_timeout_s: float = 5.0):
        fleet = tuple(sorted(fleet))
        if not fleet or len(set(fleet)) != len(fleet):
            raise ValueError("fleet must contain unique UAV IDs")
        self.scheduler = scheduler
        self.fleet = fleet
        self.roles = RoleAssigner(scheduler, role_rules)
        self.collaboration = Collaboration(
            scheduler, fleet, assigner=self.roles, inbox=inbox,
            closeout_timeout_s=closeout_timeout_s)
        self.risks = RiskRegister(
            scheduler, collaboration=self.collaboration,
            authorised_operators=authorised_operators)

    def add_task(self, task, now: float) -> str:
        return self.scheduler.add_task(task, now)

    def send(self, message: Message, now: float) -> str:
        """Queue a typed teammate message for collaboration's validated inbox."""
        return self.collaboration.send(message, now)

    def deliver(self, now: float, budget: int = 1) -> list:
        """Process control/evidence messages through Collaboration."""
        return self.collaboration.deliver(now, budget=budget)

    def start(self, now: float, reason: str = "") -> str:
        """Issue Start; assignment remains gated on each UAV's acknowledgment."""
        from collaboration import Signal
        return self.collaboration.send_signal(Signal.START, now, reason)

    def assign(self, uavs, routes, now: float, constraints=()) -> list:
        """Run one assignment round with all live risk keep-outs applied."""
        merged = {constraint.id: constraint for constraint in constraints}
        for constraint in self.risks.active_constraints():
            merged[constraint.id] = constraint
        return self.collaboration.schedule(uavs, routes, tuple(merged[k] for k in sorted(merged)), now)

    def close(self, now: float, *, complete: bool, reason: str = "") -> str:
        """Send mission closeout through the collaboration lifecycle."""
        from collaboration import Signal
        return self.collaboration.send_signal(Signal.COMPLETE if complete else Signal.ABORT,
                                               now, reason)

    def snapshot(self) -> dict:
        """Return a JSON-ready audit snapshot sharing the scheduler event log."""
        return {
            "run_id": self.scheduler.run,
            "fleet": list(self.fleet),
            "tasks": {task_id: entry.task.status.value
                      for task_id, entry in sorted(self.scheduler.tasks.items())},
            "assignments": [
                {"task_id": execution.proposal.key.task,
                 "uav_id": execution.proposal.key.uav,
                 "attempt_id": execution.proposal.key.assignment,
                 "phase": execution.phase.value}
                for execution in self.scheduler.ledger
            ],
            "roles": {uav_id: (self.roles.applied_role(uav_id).value
                               if self.roles.applied_role(uav_id) else None)
                      for uav_id in self.fleet},
            "active_risks": sorted(self.risks.risks[risk_id].id
                                    for risk_id in self.risks.constraints),
            "events": list(self.scheduler.events),
        }
