"""Play two mock runs: a doorway with two blockers, and a lost UAV that is investigated and recovered.

Every UAV status, route, risk report, observation and operator confirmation
here is a hand-written mock. The range/bearing payload is a label, not a
localisation result. Nothing talks to ROS, Gazebo or a real UAV.
"""
from __future__ import annotations

from coordination_kernel import FactKind, MapRef, MotionLimits, Report, ReportKind, ViewsValue
from mission_models import (
    AltitudeBand, Capability, CheckKind, Condition, ExecutionState, Goal, HealthStatus, Point3,
    PoseEstimate, Provenance, Stamp, Task, TaskKind, UAV,
)
from risk_management import Clearance, OperatorConfirmation, RiskRegister, RiskReport, StandOffObservation
from task_assignment import LAB_ROUTINES, RouteResult, TaskScheduler

MAP = MapRef("example-map", 1, "map")
LIMITS = MotionLimits(0.6, AltitudeBand(0.5, 1.5, "map"), 0.4)  # Mock limits from the lab.
PLANNER = "mock-route-planner"
SENSOR = "mock-relative-sensor"
EVIDENCE = {FactKind.VIEWS_DONE: "mock-search", FactKind.INCIDENT_OBSERVED: SENSOR}
INSPECTION = frozenset({Capability.WAYPOINT_FLIGHT, Capability.RGB_INSPECTION,
                        Capability.TARGET_DETECTION})
OBSERVER = INSPECTION | {Capability.RELATIVE_UAV_OBSERVATION}
DOOR, SIDE_DOOR = "door-hall-lab", "door-store-lab"
OPERATOR = "operator-james"


class MockRun:
    """One scheduler, one risk register and a mock executor that numbers its reports."""

    def __init__(self, run: str) -> None:
        self.scheduler = TaskScheduler(run, MAP, LAB_ROUTINES, LIMITS, PLANNER, EVIDENCE)
        self.register = RiskRegister(self.scheduler, authorised_operators=(OPERATOR,))
        self.sent: dict = {}

    def at(self, seconds: float) -> Stamp:
        return self.scheduler.stamp(seconds)

    def uav(self, uav_id: str, seen: float, capabilities=INSPECTION) -> UAV:
        pose = PoseEstimate(Point3(0.0, 0.0, 1.0), (0.0, 0.0, 0.0, 1.0), "map",
                            Provenance("mock-localiser", self.at(seen), 1))
        return UAV(uav_id, frozenset(capabilities), HealthStatus.OPERATIONAL, ExecutionState.IDLE,
                   Provenance(f"mock-{uav_id}-status", self.at(seen), 1), pose_estimate=pose)

    def route(self, task_id: str, uav_id: str, cost: float, seen: float, regions) -> RouteResult:
        return RouteResult(task_id, uav_id, True, cost, MAP, self.at(seen), PLANNER,
                           region_ids=tuple(regions))

    def schedule(self, uavs, routes, now: float) -> list:
        return self.scheduler.schedule(uavs, routes, self.register.active_constraints(), now)

    def report(self, attempt_id: str, kind: ReportKind, seconds: float, quiescent: bool = False) -> str:
        execution = self.scheduler.ledger[self.scheduler.find_attempt(attempt_id)]
        self.sent[attempt_id] = self.sent.get(attempt_id, 0) + 1
        report = Report(execution.proposal.key, self.sent[attempt_id], kind, self.at(seconds), quiescent)
        return self.scheduler.receive_report(report, seconds)

    def start(self, attempt_id: str, seconds: float) -> None:
        self.report(attempt_id, ReportKind.ACCEPTED, seconds)
        self.report(attempt_id, ReportKind.APPLIED, seconds + 0.1)

    def finish_search(self, attempt_id: str, seconds: float) -> None:
        self.scheduler.record_evidence(attempt_id, FactKind.VIEWS_DONE, ViewsValue(frozenset({"lab-v1"})),
                                       "mock-search", seconds, seconds)
        self.report(attempt_id, ReportKind.SUCCEEDED, seconds + 0.5, quiescent=True)


def search_lab(created: Stamp) -> Task:
    return Task(id="search-lab", kind=TaskKind.SEARCH_ROOM, goal=Goal(region_id="lab", viewpoint_ids=("lab-v1",)),
                priority=1, required_capabilities=INSPECTION, preconditions=(), ongoing_guards=(),
                completion_criteria=(Condition("search-lab-views", CheckKind.VIEWPOINTS_INSPECTED,
                                               "search-lab", required_ids=("lab-v1",)),),
                created=Provenance("mock-search-planner", created, 1), max_attempts=2)


def blocked_doorway() -> MockRun:
    """Two independent blockers on one doorway. Clearing the first leaves it closed."""
    run = MockRun("risk-example-doorway")
    run.scheduler.add_task(search_lab(run.at(0.0)), 0.0)
    run.schedule([run.uav("uav-1", 1.0), run.uav("uav-2", 1.0)],
                 [run.route("search-lab", "uav-1", 2.0, 1.0, (DOOR,)),
                  run.route("search-lab", "uav-2", 5.0, 1.0, (SIDE_DOOR,))], 1.0)
    run.start("search-lab/attempt-1", 1.2)
    # t=3: mock mapping sees debris, then mock perception sees a fallen shelf, in the same doorway.
    run.register.open_restriction(RiskReport("blocked_doorway", DOOR, "mock-mapping", "mock-occupancy:scan-30",
                                             run.at(2.8), "debris in doorway on occupancy grid"), 3.0)
    run.register.open_restriction(RiskReport("blocked_doorway", DOOR, "mock-perception", "mock-image:frame-31",
                                             run.at(3.1), "fallen shelf across doorway"), 3.2)
    routes = [run.route("search-lab", "uav-1", 2.0, 4.0, (DOOR,)),
              run.route("search-lab", "uav-2", 5.0, 4.0, (SIDE_DOOR,))]
    run.schedule([run.uav("uav-2", 4.0)], routes[1:], 4.0)  # Still owned by attempt-1: nothing starts.
    run.report("search-lab/attempt-1", ReportKind.CANCELLED, 4.5, quiescent=True)
    run.schedule([run.uav("uav-1", 5.0), run.uav("uav-2", 5.0)],
                 [run.route("search-lab", "uav-1", 2.0, 5.0, (DOOR,)),
                  run.route("search-lab", "uav-2", 5.0, 5.0, (SIDE_DOOR,))], 5.0)
    run.start("search-lab/attempt-2", 5.2)
    run.finish_search("search-lab/attempt-2", 6.0)
    mapping_risk = f"blocked_doorway:mock-mapping:world:{DOOR}"
    shelf_risk = f"blocked_doorway:mock-perception:world:{DOOR}"
    # t=10: mapping sees the debris gone. The shelf still blocks the doorway.
    run.register.clear_restriction(Clearance(mapping_risk, DOOR, "mock-mapping", "mock-occupancy:scan-95",
                                             run.at(9.5), "doorway cells free"), 10.0)
    # t=30: an old perception frame arrives late. It is refused and the risk needs review.
    run.register.clear_restriction(Clearance(shelf_risk, DOOR, "mock-perception", "mock-image:frame-120",
                                             run.at(12.0), "doorway looks clear"), 30.0)
    # t=31: a fresh frame clears the shelf risk. Now the doorway is open.
    run.register.clear_restriction(Clearance(shelf_risk, DOOR, "mock-perception", "mock-image:frame-305",
                                             run.at(30.5), "shelf removed"), 31.0)
    return run


def lost_uav_recovery() -> MockRun:
    """uav-1 loses contact, uav-2 looks from a safe point, an operator confirms recovery."""
    run = MockRun("risk-example-recovery")
    run.scheduler.add_task(search_lab(run.at(0.0)), 0.0)
    run.schedule([run.uav("uav-1", 1.0)], [run.route("search-lab", "uav-1", 2.0, 1.0, (DOOR,))], 1.0)
    run.start("search-lab/attempt-1", 1.2)
    incident = run.register.contact_lost("uav-1", "lab", 3.0)
    investigate = run.register.request_investigation(incident, "hall-standoff", "hall-v1", 4.0)
    # t=4: uav-3 has no relative-observation sensor; uav-2's only route goes through the lab.
    run.schedule([run.uav("uav-2", 4.0, OBSERVER), run.uav("uav-3", 4.0)],
                 [run.route(investigate, "uav-2", 3.0, 4.0, ("lab", "hall")),
                  run.route(investigate, "uav-3", 1.0, 4.0, ("hall",))], 4.0)
    run.register.note_waiting_investigations(4.0)
    # t=6: the planner finds uav-2 a route along the hall only.
    run.schedule([run.uav("uav-2", 6.0, OBSERVER)],
                 [run.route(investigate, "uav-2", 4.0, 6.0, ("hall",))], 6.0)
    attempt = f"{investigate}/attempt-1"
    run.start(attempt, 6.2)
    run.register.observe_incident(StandOffObservation(
        "mock-obs-1", incident, attempt, "uav-2", SENSOR, run.at(7.0), "downed",
        "mock-range-bearing:3.1m@0.4rad", region_id=DOOR), 7.0)
    run.report(attempt, ReportKind.SUCCEEDED, 7.5, quiescent=True)
    downed_risk = f"downed_uav:{SENSOR}:uav-1:{DOOR}"
    # t=8: none of these can lift the downed-UAV keep-out.
    run.register.clear_restriction(Clearance(downed_risk, DOOR, SENSOR, "mock-obs-2", run.at(8.0),
                                             "doorway looks empty"), 8.0)
    run.register.confirm_by_operator(OperatorConfirmation(
        "op-old", OPERATOR, run.at(5.0), "written before the observation", incident), 8.0)
    run.register.confirm_by_operator(OperatorConfirmation(
        "op-wrong", OPERATOR, run.at(8.0), "names the risk, not the incident", risk_ids=(downed_risk,)), 8.0)
    run.register.confirm_by_operator(OperatorConfirmation(
        "op-other", OPERATOR, run.at(8.0), "names another incident", "incident-uav-9-1"), 8.0)
    # t=20: the operator records that uav-1 was removed and both areas are clear.
    run.register.confirm_by_operator(OperatorConfirmation(
        "op-20", OPERATOR, run.at(20.0), "uav-1 removed by hand; lab and doorway clear", incident), 20.0)
    run.schedule([run.uav("uav-2", 21.0)], [run.route("search-lab", "uav-2", 2.0, 21.0, (DOOR,))], 21.0)
    run.start("search-lab/attempt-2", 21.2)
    run.finish_search("search-lab/attempt-2", 22.0)
    return run


SHOWN = ("risk", "incident", "task", "uav", "attempt", "kind", "state", "region", "source", "evidence",
         "reason", "still_blocked_by", "uavs", "detail")


def describe(event: dict) -> str:
    parts = [f"{name}={event[name]}" for name in SHOWN if event.get(name) not in (None, "", {}, [])]
    return f"{event['time_s']:5.1f}  {event['event']:<32} " + " ".join(parts)


def show(title: str, run: MockRun, closeout_s: float) -> None:
    print(f"\n=== {title} ===")
    lines = run.register.closeout_report(closeout_s)
    for event in run.scheduler.events:
        print(describe(event))
    print("Summary:")
    for line in run.scheduler.summary() + run.register.summary() + lines:
        print("  " + line)


def main() -> int:
    print("MOCK RUNS: every input is a hand-written fixture, not a real UAV or sensor.")
    show("Blocked doorway with two risks", blocked_doorway(), 32.0)
    show("Lost UAV, stand-off investigation and operator recovery", lost_uav_recovery(), 23.0)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
