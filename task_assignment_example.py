"""Offer two tasks to three mock UAVs, cancel one attempt and retry it.

Every UAV status, route, report and piece of evidence here is a hand-written
mock. Nothing talks to ROS or a real UAV.
"""
from __future__ import annotations

from dataclasses import replace

from coordination_kernel import (
    BooleanValue, FactKind, MapRef, MotionLimits, Report, ReportKind, ViewsValue,
)
from mission_models import (
    AltitudeBand, Capability, CheckKind, Condition, ExecutionState, Goal, HealthStatus, Point3,
    PoseEstimate, Provenance, Stamp, Task, TaskKind, UAV,
)
from task_assignment import LAB_ROUTINES, RouteResult, TaskScheduler

RUN = "task-example"
CLOCK = f"simulation:{RUN}"
MAP = MapRef("example-map", 1, "map")
LIMITS = MotionLimits(0.6, AltitudeBand(0.5, 1.5, "map"), 0.4)  # Mock limits from the lab.
PLANNER = "mock-route-planner"
EVIDENCE = {FactKind.VIEWS_DONE: "mock-search", FactKind.TARGET_VERIFIED: "mock-perception"}
INSPECTION = frozenset({Capability.WAYPOINT_FLIGHT, Capability.RGB_INSPECTION,
                        Capability.TARGET_DETECTION})


def at(seconds: float) -> Stamp:
    return Stamp(seconds, CLOCK)


def make_task(task_id: str, kind: TaskKind, room: str, view: str, priority: int) -> Task:
    return Task(
        id=task_id, kind=kind, goal=Goal(region_id=room, viewpoint_ids=(view,)),
        priority=priority, required_capabilities=INSPECTION, preconditions=(),
        ongoing_guards=(),
        completion_criteria=(Condition(f"{task_id}-views", CheckKind.VIEWPOINTS_INSPECTED,
                                       task_id, required_ids=(view,)),),
        created=Provenance("mock-search-planner", at(0), 1), max_attempts=2,
    )


def fleet(seen: float) -> list:
    """Three UAVs. uav-1 has no camera, so it cannot take either task."""
    uavs = []
    for uav_id, capabilities in (("uav-1", {Capability.WAYPOINT_FLIGHT}),
                                 ("uav-2", INSPECTION), ("uav-3", INSPECTION)):
        pose = PoseEstimate(Point3(0.0, 0.0, 1.0), (0.0, 0.0, 0.0, 1.0), "map",
                            Provenance("mock-localiser", at(seen), 1))
        uavs.append(UAV(uav_id, frozenset(capabilities), HealthStatus.OPERATIONAL,
                        ExecutionState.IDLE, Provenance(f"mock-{uav_id}-status", at(seen), 1),
                        pose_estimate=pose))
    return uavs


def route(task_id: str, uav_id: str, cost: float | None, computed: float,
          reason: str = "") -> RouteResult:
    return RouteResult(task_id, uav_id, cost is not None, cost, MAP, at(computed), PLANNER,
                       reason=reason)


class MockExecutor:
    """Stands in for the flight executor. It numbers its reports per attempt."""

    def __init__(self, scheduler: TaskScheduler) -> None:
        self.scheduler = scheduler
        self.sent: dict = {}

    def send(self, attempt_id: str, kind: ReportKind, seconds: float,
             quiescent: bool = False) -> str:
        execution = self.scheduler.ledger[self.scheduler.find_attempt(attempt_id)]
        self.sent[attempt_id] = self.sent.get(attempt_id, 0) + 1
        report = Report(execution.proposal.key, self.sent[attempt_id], kind, at(seconds), quiescent)
        return self.scheduler.receive_report(report, seconds)

    def start(self, attempt_id: str, seconds: float) -> None:
        self.send(attempt_id, ReportKind.ACCEPTED, seconds)
        self.send(attempt_id, ReportKind.APPLIED, seconds + 0.1)


def run_example() -> TaskScheduler:
    scheduler = TaskScheduler(RUN, MAP, LAB_ROUTINES, LIMITS, PLANNER, EVIDENCE)
    executor = MockExecutor(scheduler)
    verify = make_task("verify-target-1", TaskKind.VERIFY_TARGET, "alcove", "alcove-v2", 0)
    search = make_task("search-gallery", TaskKind.SEARCH_ROOM, "gallery", "gallery-v1", 1)
    for task in (verify, search, verify):  # The repeat is ignored.
        scheduler.add_task(task, 0.0)

    # t=10: one choice for each task. uav-1 lacks the camera.
    routes = [route(t, u, c, 10.0) for t, u, c in (
        ("verify-target-1", "uav-1", 1.0), ("verify-target-1", "uav-2", 2.0),
        ("verify-target-1", "uav-3", 4.0), ("search-gallery", "uav-1", 1.0),
        ("search-gallery", "uav-2", 2.0), ("search-gallery", "uav-3", 3.0))]
    scheduler.schedule(fleet(10.0), routes, (), 10.0)
    executor.start("verify-target-1/attempt-1", 10.2)
    executor.start("search-gallery/attempt-1", 10.4)

    # t=12: mission control cancels the search, then a late success arrives for it.
    scheduler.cancel("search-gallery/attempt-1", "planner reported the gallery doorway blocked", 12.0)
    executor.send("search-gallery/attempt-1", ReportKind.SUCCEEDED, 12.5, quiescent=True)
    no_retry_yet = [route("search-gallery", "uav-2", 2.0, 13.0)]
    scheduler.schedule(fleet(13.0), no_retry_yet, (), 13.0)  # Still owned: nothing new starts.
    executor.send("search-gallery/attempt-1", ReportKind.CANCELLED, 13.5, quiescent=True)

    # t=14: the verification finishes with both kinds of evidence.
    attempt = "verify-target-1/attempt-1"
    scheduler.record_evidence(attempt, FactKind.VIEWS_DONE, ViewsValue(frozenset({"alcove-v2"})),
                              "mock-search", 13.8, 14.0)
    scheduler.record_evidence(attempt, FactKind.TARGET_VERIFIED, BooleanValue(True),
                              "mock-perception", 13.9, 14.0)
    executor.send(attempt, ReportKind.SUCCEEDED, 14.0, quiescent=True)

    # t=15: only now is the search retried. uav-3's route is still blocked.
    retry_routes = [route("search-gallery", "uav-1", 1.0, 15.0),
                    route("search-gallery", "uav-2", 2.0, 15.0),
                    route("search-gallery", "uav-3", None, 15.0, "gallery doorway blocked")]
    scheduler.schedule(fleet(15.0), retry_routes, (), 15.0)
    retry = "search-gallery/attempt-2"
    executor.start(retry, 15.2)
    executor.send("search-gallery/attempt-1", ReportKind.SUCCEEDED, 16.0, quiescent=True)  # Old attempt.
    scheduler.record_evidence(retry, FactKind.VIEWS_DONE, ViewsValue(frozenset({"gallery-v1"})),
                              "mock-search", 17.0, 17.0)
    executor.send(retry, ReportKind.SUCCEEDED, 17.5, quiescent=True)
    return scheduler


SHOWN = ("task", "uav", "attempt", "kind", "reason", "detail", "travel_cost_s",
         "other_eligible", "not_eligible")


def describe(event: dict) -> str:
    parts = [f"{name}={event[name]}" for name in SHOWN if event.get(name) not in (None, "", {}, [])]
    return f"{event['time_s']:5.1f}  {event['event']:<24} " + " ".join(parts)


def main() -> int:
    scheduler = run_example()
    print("MOCK RUN: every input is a hand-written fixture, not a real UAV.")
    for event in scheduler.events:
        print(describe(event))
    print("Summary:")
    for line in scheduler.summary():
        print("  " + line)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
