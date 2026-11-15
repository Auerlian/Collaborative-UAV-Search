"""Two mock runs: a teammate handoff, then a contact gap followed by an abort.

Every UAV status, route, sighting, second view, report and acknowledgement
here is a hand-written mock. Nothing talks to ROS, a radio or a real UAV.
"""
from __future__ import annotations

from collaboration import (
    Ack, BufferedResult, Collaboration, CoverageSummary, Inbox, Message, MessageKind, SecondView,
    Sighting, Signal, Verdict,
)
from coordination_kernel import BooleanValue, FactKind, MapRef, MotionLimits, Report, ReportKind
from mission_models import (
    AltitudeBand, Capability, CheckKind, Condition, CoverageEstimate, ExecutionState, Goal,
    HealthStatus, Observation, Point3, PoseEstimate, Provenance, Stamp, Task, TaskKind, UAV,
)
from task_assignment import LAB_ROUTINES, RouteResult, TaskScheduler

MAP = MapRef("example-map", 1, "map")
LIMITS = MotionLimits(0.6, AltitudeBand(0.5, 1.5, "map"), 0.4)  # Mock limits from the lab.
PLANNER = "mock-route-planner"
PERCEPTION = "mock-perception"
EVIDENCE = {FactKind.VIEWS_DONE: PERCEPTION, FactKind.TARGET_VERIFIED: PERCEPTION,
            FactKind.FRONTIER_DONE: "mock-mapping"}
INSPECTION = frozenset({Capability.WAYPOINT_FLIGHT, Capability.RGB_INSPECTION,
                        Capability.TARGET_DETECTION})
FLEET = ("uav-1", "uav-2", "uav-3")


class MockRun:
    """One run: the collaboration layer plus a mock fleet that answers through the inbox."""

    def __init__(self, run: str, capacity: int = 4) -> None:
        scheduler = TaskScheduler(run, MAP, LAB_ROUTINES, LIMITS, PLANNER, EVIDENCE)
        self.collab = Collaboration(scheduler, FLEET, inbox=Inbox(capacity))
        self.scheduler = scheduler
        self.sequences: dict = {}  # (UAV, kind) -> last sequence number used.
        self.report_counts: dict = {}  # Attempt ID -> executor reports sent.

    def at(self, seconds: float) -> Stamp:
        return self.scheduler.stamp(seconds)

    def send(self, kind: MessageKind, uav_id: str, payload, seconds: float) -> str:
        number = self.sequences.get((uav_id, kind), 0) + 1
        self.sequences[(uav_id, kind)] = number
        return self.collab.send(Message(kind, uav_id, number, payload), seconds)

    def ack(self, signal: Signal, uav_ids, seconds: float) -> None:
        for uav_id in uav_ids:
            ack = Ack(self.scheduler.run, f"{self.scheduler.run}/{signal.value}", uav_id, self.at(seconds))
            self.send(MessageKind.CONTROL, uav_id, ack, seconds)

    def report(self, attempt_id: str, kind: ReportKind, seconds: float, quiescent: bool = False) -> None:
        execution = self.scheduler.ledger[self.scheduler.find_attempt(attempt_id)]
        self.report_counts[attempt_id] = self.report_counts.get(attempt_id, 0) + 1
        report = Report(execution.proposal.key, self.report_counts[attempt_id], kind,
                        self.at(seconds), quiescent)
        self.send(MessageKind.CONTROL, execution.proposal.key.uav, report, seconds)

    def start_attempt(self, attempt_id: str, seconds: float) -> None:
        self.report(attempt_id, ReportKind.ACCEPTED, seconds)
        self.report(attempt_id, ReportKind.APPLIED, seconds + 0.1)
        self.collab.deliver(seconds + 0.1, budget=0)

    def fleet(self, seen: float, lost=()) -> list:
        uavs = []
        for uav_id in FLEET:
            pose = PoseEstimate(Point3(0.0, 0.0, 1.0), (0.0, 0.0, 0.0, 1.0), "map",
                                Provenance("mock-localiser", self.at(seen), 1))
            health = HealthStatus.COMMUNICATION_LOST if uav_id in lost else HealthStatus.OPERATIONAL
            uavs.append(UAV(uav_id, INSPECTION, health, ExecutionState.IDLE,
                            Provenance(f"mock-{uav_id}-status", self.at(seen), 1), pose_estimate=pose))
        return uavs

    def routes(self, task_id: str, costs: dict, seconds: float) -> list:
        return [RouteResult(task_id, uav_id, True, cost, MAP, self.at(seconds), PLANNER)
                for uav_id, cost in costs.items()]

    def observation(self, obs_id: str, uav_id: str, seconds: float) -> Observation:
        return Observation(obs_id, "target_candidate", uav_id,
                           Provenance(PERCEPTION, self.at(seconds), 1), f"{uav_id}/camera",
                           "mock-detection-v1", f"mock-image:{obs_id}")

    def coverage(self, room: str, fraction: float, seconds: float) -> CoverageSummary:
        return CoverageSummary(room, CoverageEstimate(fraction, "mock-count",
                                                      Provenance("mock-search", self.at(seconds), 1)))

    def started(self) -> None:
        self.collab.send_signal(Signal.START, 0.0)
        self.ack(Signal.START, FLEET, 0.1)
        self.collab.deliver(0.2)


def frontier_task(room: str, clock_stamp: Stamp) -> Task:
    task_id = f"frontier-{room}"
    return Task(id=task_id, kind=TaskKind.EXPLORE_FRONTIER, goal=Goal(region_id=room), priority=3,
                required_capabilities=frozenset({Capability.WAYPOINT_FLIGHT}), preconditions=(),
                ongoing_guards=(),
                completion_criteria=(Condition(f"{task_id}-done", CheckKind.FRONTIER_DONE, task_id),),
                created=Provenance("mock-search-planner", clock_stamp, 1), max_attempts=2)


def handoff_run() -> MockRun:
    """uav-1 reports a candidate twice; uav-2 verifies it from the second viewpoint."""
    mock = MockRun("collab-handoff")
    collab = mock.collab
    mock.started()
    # t=2: uav-3 floods coverage summaries for three rooms; uav-1 sees a candidate.
    for number in range(30):
        room = ("hall", "office", "store")[number % 3]
        mock.send(MessageKind.COVERAGE, "uav-3", mock.coverage(room, number / 30, 2.0), 2.0)
    seen = Sighting("target-1", mock.observation("obs-1", "uav-1", 2.0), "alcove-door", "alcove-far-side")
    mock.send(MessageKind.FINDING, "uav-1", seen, 2.1)
    mock.send(MessageKind.FINDING, "uav-1", seen, 2.2)  # The radio delivers it twice.
    collab.deliver(3.0)  # One optional message per round: the sighting goes first.
    collab.deliver(3.5)  # The repeat has no effect.
    # t=4: uav-1 is nearest, but it cannot check its own sighting.
    routes = mock.routes("verify-target-1", {"uav-1": 1.0, "uav-2": 2.0, "uav-3": 4.0}, 4.0)
    attempt = collab.schedule(mock.fleet(4.0), routes, (), 4.0)[0]
    mock.start_attempt(attempt, 4.2)
    # t=6: uav-2 confirms from the second viewpoint, then its routine finishes.
    view = SecondView("target-1", "verify-target-1", attempt, "alcove-far-side", Verdict.CONFIRMED,
                      mock.observation("view-1", "uav-2", 5.8))
    mock.send(MessageKind.FINDING, "uav-2", view, 6.0)
    collab.deliver(6.0)
    mock.report(attempt, ReportKind.SUCCEEDED, 6.5, quiescent=True)
    collab.deliver(6.5, budget=3)  # The report first, then the coalesced coverage summaries.
    # t=7: the objective is met; Complete closes the fleet once every UAV acknowledges.
    collab.send_signal(Signal.COMPLETE, 7.0)
    collab.send_signal(Signal.COMPLETE, 7.1)  # A repeat has no effect.
    mock.ack(Signal.COMPLETE, FLEET, 7.4)
    collab.deliver(7.5)
    return mock


def offline_run() -> MockRun:
    """uav-1 loses contact while surveying, reconnects with buffered results, then the run aborts."""
    mock = MockRun("collab-offline")
    collab = mock.collab
    mock.started()
    mock.scheduler.add_task(frontier_task("workshop", mock.at(0.0)), 0.0)
    attempt = collab.schedule(mock.fleet(1.0), mock.routes("frontier-workshop", {"uav-1": 1.0}, 1.0),
                              (), 1.0)[0]
    mock.start_attempt(attempt, 1.0)
    # t=3: contact lost. At t=4 uav-2 is free and has a route, but the task stays with uav-1.
    collab.lose_contact("uav-1", 3.0)
    routes = mock.routes("frontier-workshop", {"uav-2": 1.0, "uav-3": 2.0}, 4.0)
    collab.schedule(mock.fleet(4.0, lost=("uav-1",)), routes, (), 4.0)
    # t=6: reconnect. uav-1 kept its survey results and one sighting, all with their original times.
    found = Sighting("target-7", mock.observation("obs-7", "uav-1", 4.5), "workshop-door", "workshop-bench")
    buffered = [
        BufferedResult(attempt, "mock-mapping", mock.at(4.0), FactKind.FRONTIER_DONE, BooleanValue(True)),
        BufferedResult(attempt, PERCEPTION, sighting=found),
        BufferedResult("frontier-hall/attempt-1", "mock-mapping", mock.at(2.0), FactKind.FRONTIER_DONE,
                       BooleanValue(True)),  # Stale: not an attempt uav-1 was running.
    ]
    collab.reconnect("uav-1", 6.0, attempt, buffered)
    mock.report(attempt, ReportKind.SUCCEEDED, 6.2, quiescent=True)
    collab.deliver(6.2, budget=0)
    # t=7: uav-3 takes the verification of uav-1's buffered sighting.
    routes = mock.routes("verify-target-7", {"uav-1": 1.0, "uav-2": 3.0, "uav-3": 2.0}, 7.0)
    verify = collab.schedule(mock.fleet(7.0), routes, (), 7.0)[0]
    mock.start_attempt(verify, 7.1)
    # t=8: the operator aborts. uav-3 confirms the stop but never acknowledges the abort.
    collab.send_signal(Signal.ABORT, 8.0, "operator abort")
    collab.send_signal(Signal.ABORT, 8.1)  # A repeat has no effect.
    mock.report(verify, ReportKind.CANCELLED, 8.4, quiescent=True)
    mock.ack(Signal.ABORT, ("uav-1", "uav-2"), 8.5)
    collab.deliver(8.5)
    routes = mock.routes("frontier-workshop", {"uav-2": 1.0}, 9.0)
    collab.schedule(mock.fleet(9.0), routes, (), 9.0)  # Blocked: no dispatch after abort.
    collab.check_closeout(12.0)
    collab.check_closeout(13.0)  # Timeout: 5 s after the abort.
    return mock


SHOWN = ("signal", "uav", "uavs", "attempts", "candidate", "source", "task", "attempt", "kind", "verdict",
         "captured_at", "received_at", "verifier", "status", "reason", "problem", "missing_acks",
         "unresolved_attempts", "contact_lost", "mock_executor", "note")
QUIET = ("task_created", "evidence_recorded", "role_choice", "task_deferred")


def describe(event: dict) -> str:
    parts = [f"{name}={event[name]}" for name in SHOWN if event.get(name) not in (None, "", [], {})]
    return f"{event['time_s']:5.1f}  {event['event']:<27} " + " ".join(parts)


def print_run(title: str, mock: MockRun) -> None:
    print(f"== {title} ({mock.scheduler.run}) ==")
    for event in mock.scheduler.events:
        if event["event"] in QUIET:
            continue
        print(describe(event))
    print(f"Inbox: {mock.collab.inbox.coalesced} coverage summaries coalesced, "
          f"{mock.collab.inbox.optional_count()} optional messages still queued")
    print("Summary:")
    for line in mock.collab.summary() + mock.scheduler.summary():
        print("  " + line)
    print()


def main() -> int:
    print("MOCK RUN: every input is a hand-written fixture, not a real UAV or radio.\n")
    print_run("Teammate handoff", handoff_run())
    print_run("Contact gap and abort", offline_run())
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
