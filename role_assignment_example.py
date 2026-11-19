"""Run the same mock search with fixed roles and with the dynamic role rule.

Every UAV status, route, timing, report and piece of evidence here is a
hand-written mock. Nothing talks to ROS or a real UAV. The timings are
fixture values; the dynamic rule is not expected to win every time.
"""
from __future__ import annotations

from coordination_kernel import BooleanValue, FactKind, MapRef, MotionLimits, Report, ReportKind, ViewsValue
from mission_models import (
    AltitudeBand, Capability, CheckKind, Condition, ExecutionState, Goal, HealthStatus, Point3,
    PoseEstimate, Provenance, RoleKind, Stamp, Task, TaskKind, TaskStatus, UAV,
)
from role_assignment import RoleAssigner, RoleRules
from task_assignment import LAB_ROUTINES, RouteResult, TaskScheduler

MAP = MapRef("example-map", 1, "map")
HARD_LIMITS = MotionLimits(0.6, AltitudeBand(0.5, 1.5, "map"), 0.4)  # Mock executor limits from the lab.
PLANNER = "mock-route-planner"
EVIDENCE = {FactKind.VIEWS_DONE: "mock-search", FactKind.FRONTIER_DONE: "mock-mapping"}
INSPECTION = frozenset({Capability.WAYPOINT_FLIGHT, Capability.RGB_INSPECTION,
                        Capability.TARGET_DETECTION})
FLEET = ("uav-1", "uav-2", "uav-3")
ROOMS = ("hall", "gallery", "office", "store")
FIRST_FRONTIERS = ("hall", "gallery", "office")
REVEALS = {"hall": "store"}  # Surveying the hall reveals a frontier into the store.

# Mock timings in seconds.
STEP_S = 0.5
WORK_S = {TaskKind.EXPLORE_FRONTIER: 2.0, TaskKind.SEARCH_ROOM: 3.0}
ROLE_SWITCH_DELAY_S = 1.5  # Simulated time for the mock executor to change routine.
REJECT_ONCE = "search-hall/attempt-1"  # Mock fault: the executor refuses this one request.
END_S = 60.0

RULES = {
    "fixed": RoleRules("fixed", {"uav-1": RoleKind.EXPLORER, "uav-2": RoleKind.FINDER,
                                 "uav-3": RoleKind.EXPLORER}),
    "dynamic": RoleRules("dynamic", inspection_backlog=2, reserve_explorer=True,
                         switch_penalty_s=1.0),
}


def travel_s(uav_id: str, room: str) -> float:
    """Mock planner cost: a small fixed table, not a real route."""
    return 1.0 + (FLEET.index(uav_id) + ROOMS.index(room)) % 3


def make_task(kind: TaskKind, room: str, clock: str) -> Task:
    task_id = ("frontier-" if kind == TaskKind.EXPLORE_FRONTIER else "search-") + room
    if kind == TaskKind.EXPLORE_FRONTIER:
        goal, needs = Goal(region_id=room), frozenset({Capability.WAYPOINT_FLIGHT})
        done = Condition(f"{task_id}-done", CheckKind.FRONTIER_DONE, task_id)
        priority = 3
    else:
        goal, needs = Goal(region_id=room, viewpoint_ids=(f"{room}-view",)), INSPECTION
        done = Condition(f"{task_id}-views", CheckKind.VIEWPOINTS_INSPECTED, task_id,
                         required_ids=(f"{room}-view",))
        priority = 2
    return Task(id=task_id, kind=kind, goal=goal, priority=priority, required_capabilities=needs,
                preconditions=(), ongoing_guards=(), completion_criteria=(done,),
                created=Provenance("mock-search-planner", Stamp(0.0, clock), 1), max_attempts=2)


class MockMission:
    """Steps time forward, plays a mock executor and adds tasks as rooms are surveyed."""

    def __init__(self, mode: str) -> None:
        self.mode = mode
        scheduler = TaskScheduler(f"roles-{mode}", MAP, LAB_ROUTINES, HARD_LIMITS, PLANNER, EVIDENCE)
        self.assigner = RoleAssigner(scheduler, RULES[mode])
        self.scheduler = scheduler
        self.due = []  # (time, attempt ID, report kind) still to be sent.
        self.sent = {}
        self.finished_at = None
        for room in FIRST_FRONTIERS:
            scheduler.add_task(make_task(TaskKind.EXPLORE_FRONTIER, room, scheduler.clock_id), 0.0)

    def stamp(self, seconds: float) -> Stamp:
        return self.scheduler.stamp(seconds)

    def fleet(self, now: float) -> list:
        uavs = []
        for uav_id in FLEET:
            pose = PoseEstimate(Point3(0.0, 0.0, 1.0), (0.0, 0.0, 0.0, 1.0), "map",
                                Provenance("mock-localiser", self.stamp(now), 1))
            uavs.append(UAV(uav_id, INSPECTION, HealthStatus.OPERATIONAL, ExecutionState.IDLE,
                            Provenance(f"mock-{uav_id}-status", self.stamp(now), 1),
                            pose_estimate=pose))
        return uavs

    def routes(self, now: float) -> list:
        routes = []
        for task_id in sorted(self.scheduler.tasks):
            room = self.scheduler.tasks[task_id].task.goal.region_id
            for uav_id in FLEET:
                routes.append(RouteResult(task_id, uav_id, True, travel_s(uav_id, room), MAP,
                                          self.stamp(now), PLANNER))
        return routes

    def plan_reports(self, attempt_id: str, now: float) -> None:
        """Mock executor timing. A role change adds the simulated switch delay."""
        execution = self.scheduler.ledger[self.scheduler.find_attempt(attempt_id)]
        key, kind = execution.proposal.key, execution.proposal.task_kind
        if attempt_id == REJECT_ONCE:
            self.due.append((now + STEP_S, attempt_id, ReportKind.REJECTED))
            return
        applied = self.assigner.applied_role(key.uav)
        switching = applied is not None and applied != execution.proposal.role
        start = now + STEP_S + (ROLE_SWITCH_DELAY_S if switching else 0.0)
        room = self.scheduler.tasks[key.task].task.goal.region_id
        done = start + travel_s(key.uav, room) + WORK_S[kind]
        self.due += [(now + STEP_S, attempt_id, ReportKind.ACCEPTED),
                     (start, attempt_id, ReportKind.APPLIED),
                     (done, attempt_id, ReportKind.SUCCEEDED)]

    def send(self, attempt_id: str, kind: ReportKind, now: float) -> None:
        execution = self.scheduler.ledger[self.scheduler.find_attempt(attempt_id)]
        if kind == ReportKind.SUCCEEDED:
            self.record_evidence(execution, now)
        self.sent[attempt_id] = self.sent.get(attempt_id, 0) + 1
        quiescent = kind in (ReportKind.SUCCEEDED, ReportKind.REJECTED)
        report = Report(execution.proposal.key, self.sent[attempt_id], kind, self.stamp(now), quiescent)
        result = self.assigner.receive_report(report, now)
        if result == "succeeded":
            self.after_success(execution.proposal.key.task, now)

    def record_evidence(self, execution, now: float) -> None:
        task = self.scheduler.tasks[execution.proposal.key.task].task
        attempt = execution.proposal.key.assignment
        if task.kind == TaskKind.EXPLORE_FRONTIER:
            self.scheduler.record_evidence(attempt, FactKind.FRONTIER_DONE, BooleanValue(True),
                                           "mock-mapping", now, now)
        else:
            self.scheduler.record_evidence(attempt, FactKind.VIEWS_DONE,
                                           ViewsValue(frozenset(task.goal.viewpoint_ids)),
                                           "mock-search", now, now)

    def after_success(self, task_id: str, now: float) -> None:
        """Mock search producer: a surveyed room becomes an inspection task."""
        task = self.scheduler.tasks[task_id].task
        if task.kind != TaskKind.EXPLORE_FRONTIER:
            return
        room = task.goal.region_id
        self.scheduler.add_task(make_task(TaskKind.SEARCH_ROOM, room, self.scheduler.clock_id), now)
        if room in REVEALS:
            self.scheduler.add_task(make_task(TaskKind.EXPLORE_FRONTIER, REVEALS[room],
                                              self.scheduler.clock_id), now)

    def all_inspected(self) -> bool:
        searched = [e.task for e in self.scheduler.tasks.values() if e.task.kind == TaskKind.SEARCH_ROOM]
        return len(searched) == len(ROOMS) and all(t.status == TaskStatus.COMPLETED for t in searched)

    def run(self) -> "MockMission":
        now = 0.0
        while now <= END_S:
            for item in sorted(i for i in self.due if i[0] <= now):
                self.due.remove(item)
                self.send(item[1], item[2], now)
            if self.all_inspected():
                self.finished_at = now
                break
            for attempt_id in self.assigner.assign(self.fleet(now), self.routes(now), (), now):
                self.plan_reports(attempt_id, now)
            now += STEP_S
        return self


TRACE_EVENTS = ("role_requested", "role_applied", "role_request_closed", "role_refused")


def trace_line(event: dict) -> str:
    keys = ("uav", "task", "role", "previous", "applied", "requested", "change", "reason")
    details = " ".join(f"{k}={event[k]}" for k in keys if k in event)
    return f"{event['time_s']:5.1f} {event['event']} {details}"


def summary(mission: MockMission) -> dict:
    applied = [e for e in mission.scheduler.events if e["event"] == "role_applied"]
    return {
        "mode": mission.mode,
        "finished_at_s": mission.finished_at,
        "attempts": len(mission.scheduler.ledger),
        "role_changes_applied": sum(1 for e in applied if e["previous"] and e["change"]),
        "requests_not_applied": sum(1 for e in mission.scheduler.events
                                    if e["event"] == "role_request_closed"),
    }


def main() -> int:
    print("MOCK RUN: hand-written UAVs, routes, timings and reports. No ROS or real UAV.")
    print(f"Same fixture for both modes; role switch delay {ROLE_SWITCH_DELAY_S} s (mock executor),"
          f" {REJECT_ONCE} is rejected once (mock fault).")
    results = []
    for mode in ("fixed", "dynamic"):
        mission = MockMission(mode).run()
        print(f"\n== {mode} roles ==")
        for event in mission.scheduler.events:
            if event["event"] in TRACE_EVENTS:
                print(trace_line(event))
        results.append(summary(mission))
    print("\n== comparison (mock timings; the dynamic rule is not required to be faster) ==")
    for result in results:
        print(result)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
