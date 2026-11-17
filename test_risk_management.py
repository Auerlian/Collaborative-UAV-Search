"""Checks for risk management and rescue, grouped by requirement. Every input is a mock."""
import unittest
from dataclasses import replace

from coordination_kernel import FactKind, MapRef, MotionLimits, Phase, Report, ReportKind, ViewsValue
from mission_models import (
    AltitudeBand, Capability, CheckKind, Condition, ConstraintKind, EvidenceOrigin, ExecutionState,
    Goal, HealthStatus, OperatingConstraint, Point3, PoseEstimate, Provenance, RiskStatus, Stamp,
    Task, TaskKind, TaskStatus, UAV,
)
from risk_management import Clearance, RiskRegister, RiskReport
from task_assignment import LAB_ROUTINES, RouteResult, TaskScheduler

RUN = "risk-test"
CLOCK = f"simulation:{RUN}"
MAP = MapRef("test-map", 1, "map")
LIMITS = MotionLimits(0.6, AltitudeBand(0.5, 1.5, "map"), 0.4)  # Mock limits.
PLANNER = "mock-route-planner"
EVIDENCE = {FactKind.VIEWS_DONE: "mock-search", FactKind.INCIDENT_OBSERVED: "mock-relative-sensor"}
DOOR = "door-hall-lab"
SIDE_DOOR = "door-store-lab"
INSPECTION = frozenset({Capability.WAYPOINT_FLIGHT, Capability.RGB_INSPECTION,
                        Capability.TARGET_DETECTION})


def at(seconds, clock=CLOCK):
    return Stamp(seconds, clock)


def make_scheduler():
    return TaskScheduler(RUN, MAP, LAB_ROUTINES, LIMITS, PLANNER, EVIDENCE)


def make_uav(uav_id, seen, capabilities=INSPECTION):
    pose = PoseEstimate(Point3(0.0, 0.0, 1.0), (0.0, 0.0, 0.0, 1.0), "map",
                        Provenance("mock-localiser", at(seen), 1))
    return UAV(uav_id, frozenset(capabilities), HealthStatus.OPERATIONAL, ExecutionState.IDLE,
               Provenance(f"mock-{uav_id}-status", at(seen), 1), pose_estimate=pose)


def search_task(task_id="search-lab", room="lab", view="lab-v1"):
    return Task(id=task_id, kind=TaskKind.SEARCH_ROOM, goal=Goal(region_id=room, viewpoint_ids=(view,)),
                priority=1, required_capabilities=INSPECTION, preconditions=(), ongoing_guards=(),
                completion_criteria=(Condition(f"{task_id}-views", CheckKind.VIEWPOINTS_INSPECTED,
                                               task_id, required_ids=(view,)),),
                created=Provenance("mock-search-planner", at(0.0), 1), max_attempts=2)


def route(task_id, uav_id, cost, computed, regions=()):
    return RouteResult(task_id, uav_id, cost is not None, cost, MAP, at(computed), PLANNER,
                       region_ids=tuple(regions))


class MockExecutor:
    """Stands in for the flight executor. It numbers its reports per attempt."""

    def __init__(self, scheduler):
        self.scheduler = scheduler
        self.sent = {}

    def send(self, attempt_id, kind, seconds, quiescent=False):
        execution = self.scheduler.ledger[self.scheduler.find_attempt(attempt_id)]
        self.sent[attempt_id] = self.sent.get(attempt_id, 0) + 1
        report = Report(execution.proposal.key, self.sent[attempt_id], kind, at(seconds), quiescent)
        return self.scheduler.receive_report(report, seconds)

    def start(self, attempt_id, seconds):
        self.send(attempt_id, ReportKind.ACCEPTED, seconds)
        self.send(attempt_id, ReportKind.APPLIED, seconds + 0.1)


def phase(scheduler, attempt_id):
    return scheduler.ledger[scheduler.find_attempt(attempt_id)].phase


def blocked(producer="mock-mapping", seen=5.0, evidence=None, region=DOOR, **kwargs):
    return RiskReport("blocked_doorway", region, producer, evidence or f"{producer}/scan:{seen}",
                      at(seen), f"{producer} reports the doorway blocked", **kwargs)


def debris_id(producer="mock-mapping", region=DOOR):
    return f"blocked_doorway:{producer}:world:{region}"


def clear(risk_id, producer="mock-mapping", seen=20.0, region=DOOR, **kwargs):
    return Clearance(risk_id, region, producer, f"mock-clear:{producer}:{seen}", at(seen),
                     "doorway seen empty", **kwargs)


class TwoRisksOnOneDoorway(unittest.TestCase):
    """RISK-R1, RISK-R2."""

    def setUp(self):
        self.register = RiskRegister(make_scheduler())
        self.register.open_restriction(blocked("mock-mapping", 5.0), 6.0)
        self.register.open_restriction(blocked("mock-perception", 7.0), 7.5)

    def test_each_risk_keeps_its_evidence_source_and_time(self):
        risk = self.register.risks[debris_id()]
        self.assertEqual(risk.category, "route-obstruction")
        self.assertEqual(risk.status, RiskStatus.CONFIRMED)
        self.assertEqual(risk.provenance.producer, "mock-mapping")
        self.assertEqual(risk.provenance.observed_at, at(5.0))
        self.assertEqual(risk.evidence_ids, ("mock-mapping/scan:5.0",))
        self.assertEqual(risk.affected_region_ids, (DOOR,))
        opened = self.register.history[debris_id()][0]
        self.assertEqual(opened["action"], "opened")
        self.assertEqual(opened["reason"], "mock-mapping reports the doorway blocked")

    def test_two_risks_make_two_keep_outs_on_the_same_doorway(self):
        self.assertEqual(self.register.blocked_routes(),
                         {DOOR: [debris_id(), debris_id("mock-perception")]})
        self.assertEqual(len(self.register.active_constraints()), 2)

    def test_clearing_one_leaves_the_doorway_blocked(self):
        result = self.register.clear_restriction(clear(debris_id()), 20.0)
        self.assertEqual(result, "cleared")
        self.assertEqual(self.register.blocked_routes(), {DOOR: [debris_id("mock-perception")]})
        self.assertEqual(self.register.risks[debris_id()].status, RiskStatus.CLEARED)
        cleared = self.register.history[debris_id()][-1]
        self.assertEqual((cleared["action"], cleared["source"], cleared["observed_at"]),
                         ("cleared", "mock-mapping", 20.0))
        self.assertEqual(cleared["reason"], "doorway seen empty")
        self.assertEqual(cleared["still_blocked_by"], [debris_id("mock-perception")])
        self.assertIn("mock-clear:mock-mapping:20.0", self.register.risks[debris_id()].evidence_ids)

    def test_clearance_for_one_risk_does_not_touch_the_other(self):
        self.register.clear_restriction(clear(debris_id()), 20.0)
        result = self.register.clear_restriction(clear(debris_id()), 21.0)
        self.assertEqual(result, "refused: risk is not active")
        self.assertIn(debris_id("mock-perception"), self.register.constraints)

    def test_only_the_reporting_source_can_clear_with_evidence(self):
        result = self.register.clear_restriction(clear(debris_id(), producer="mock-perception"), 20.0)
        self.assertTrue(result.startswith("refused: mock-perception did not report"))
        self.assertIn(debris_id(), self.register.constraints)
        self.assertEqual(self.register.history[debris_id()][-1]["action"], "clearance_refused")

    def test_newer_evidence_updates_the_same_risk(self):
        result = self.register.open_restriction(blocked("mock-mapping", 9.0), 9.0)
        self.assertEqual(result, "updated")
        risk = self.register.risks[debris_id()]
        self.assertEqual(risk.evidence_ids, ("mock-mapping/scan:5.0", "mock-mapping/scan:9.0"))
        self.assertEqual(risk.provenance.observed_at, at(9.0))
        self.assertEqual(len(self.register.active_constraints()), 2)

    def test_older_report_is_ignored(self):
        self.register.open_restriction(blocked("mock-mapping", 9.0), 9.0)
        result = self.register.open_restriction(blocked("mock-mapping", 4.0), 9.5)
        self.assertEqual(result, "ignored: older than the current assessment")


class RestrictionsUseTheTaskProtocol(unittest.TestCase):
    """RISK-R3, and RISK-R7 for reassignment after a stop."""

    def setUp(self):
        self.scheduler = make_scheduler()
        self.register = RiskRegister(self.scheduler)
        self.executor = MockExecutor(self.scheduler)
        self.scheduler.add_task(search_task(), 0.0)
        self.scheduler.schedule([make_uav("uav-1", 1.0)],
                                [route("search-lab", "uav-1", 2.0, 1.0, (DOOR,))], (), 1.0)
        self.executor.start("search-lab/attempt-1", 1.2)

    def test_closing_the_route_requests_cancellation(self):
        self.register.open_restriction(blocked(seen=3.0), 3.0)
        self.assertEqual(phase(self.scheduler, "search-lab/attempt-1"), Phase.CANCEL_REQUESTED)
        event = [e for e in self.scheduler.events if e["event"] == "cancellation_requested"][-1]
        self.assertEqual(event["reason"], f"route closed by {debris_id()}")

    def test_no_replacement_before_the_stop_is_confirmed(self):
        self.register.open_restriction(blocked(seen=3.0), 3.0)
        side = [route("search-lab", "uav-2", 5.0, 4.0, (SIDE_DOOR,))]
        attempts = self.scheduler.schedule([make_uav("uav-2", 4.0)], side,
                                           self.register.active_constraints(), 4.0)
        self.assertEqual(attempts, [])
        self.assertIsNone(self.scheduler.find_attempt("search-lab/attempt-2"))

    def test_replacement_avoids_the_doorway_after_the_stop(self):
        self.register.open_restriction(blocked(seen=3.0), 3.0)
        self.executor.send("search-lab/attempt-1", ReportKind.CANCELLED, 3.5, quiescent=True)
        routes = [route("search-lab", "uav-1", 2.0, 4.0, (DOOR,)),
                  route("search-lab", "uav-2", 5.0, 4.0, (SIDE_DOOR,))]
        attempts = self.scheduler.schedule([make_uav("uav-1", 4.0), make_uav("uav-2", 4.0)], routes,
                                           self.register.active_constraints(), 4.0)
        self.assertEqual(attempts, ["search-lab/attempt-2"])
        decision = [e for e in self.scheduler.events if e["event"] == "allocation_decision"][-1]
        self.assertEqual(decision["uav"], "uav-2")
        self.assertIn(f"keep-out keep-out:{debris_id()} covers {DOOR}",
                      decision["not_eligible"]["uav-1"])

    def test_new_work_through_the_doorway_is_deferred_with_the_risk(self):
        self.register.open_restriction(blocked(seen=3.0), 3.0)
        self.scheduler.add_task(search_task("search-hall", "hall", "hall-v1"), 3.0)
        self.scheduler.schedule([make_uav("uav-2", 4.0)],
                                [route("search-hall", "uav-2", 1.0, 4.0, (DOOR,))],
                                self.register.active_constraints(), 4.0)
        entry = self.scheduler.tasks["search-hall"]
        self.assertEqual(entry.task.status, TaskStatus.BLOCKED)
        deferred = [e for e in self.scheduler.events if e["event"] == "task_deferred"][-1]
        self.assertIn(debris_id(), deferred["uavs"]["uav-2"])

    def test_unsupported_limit_on_the_other_route_leaves_the_task_deferred(self):
        self.register.open_restriction(blocked(seen=3.0), 3.0)
        self.executor.send("search-lab/attempt-1", ReportKind.CANCELLED, 3.5, quiescent=True)
        reservation = OperatingConstraint("reserve-side", ConstraintKind.REQUIRE_RESERVATION,
                                          Provenance("mock-operator", at(0.0), 1), at(0.0),
                                          region_id=SIDE_DOOR)
        constraints = self.register.active_constraints() + (reservation,)
        self.scheduler.schedule([make_uav("uav-2", 4.0)],
                                [route("search-lab", "uav-2", 5.0, 4.0, (SIDE_DOOR,))], constraints, 4.0)
        entry = self.scheduler.tasks["search-lab"]
        self.assertEqual(entry.task.status, TaskStatus.BLOCKED)
        deferred = [e for e in self.scheduler.events if e["event"] == "task_deferred"][-1]
        self.assertIn("needs a reservation", deferred["uavs"]["uav-2"])

    def test_work_elsewhere_is_left_alone(self):
        self.register.open_restriction(blocked(seen=3.0, region="door-hall-kitchen"), 3.0)
        self.assertEqual(phase(self.scheduler, "search-lab/attempt-1"), Phase.APPLIED)

    def test_second_risk_on_the_same_doorway_does_not_cancel_twice(self):
        self.register.open_restriction(blocked(seen=3.0), 3.0)
        self.register.open_restriction(blocked("mock-perception", 3.2), 3.2)
        cancels = [e for e in self.scheduler.events if e["event"] == "cancellation_requested"]
        self.assertEqual(len(cancels), 1)


class ReportChecks(unittest.TestCase):
    """RISK-R1: inputs are checked where they enter."""

    def setUp(self):
        self.register = RiskRegister(make_scheduler())

    def test_reports_need_evidence_a_known_rule_and_the_run_clock(self):
        cases = {
            "no rule for smoke": RiskReport("smoke", DOOR, "mock-mapping", "e1", at(1.0), "smoke"),
            "evidence_id is missing": blocked(evidence=" "),
            "evidence time is not on the run clock": RiskReport(
                "blocked_doorway", DOOR, "mock-mapping", "e1", at(1.0, "wall-clock"), "blocked"),
            "evidence time is later than receipt": blocked(seen=50.0),
            "evaluation-only evidence cannot open a live restriction": blocked(
                origin=EvidenceOrigin.EVALUATION_ONLY),
        }
        for reason, report in cases.items():
            with self.subTest(reason):
                self.assertEqual(self.register.open_restriction(report, 10.0), "refused: " + reason)
        self.assertEqual(self.register.blocked_routes(), {})

    def test_clearance_must_be_newer_and_for_the_same_region(self):
        self.register.open_restriction(blocked(seen=5.0), 6.0)
        self.assertEqual(self.register.clear_restriction(clear(debris_id(), seen=5.0), 10.0),
                         "refused: evidence is not newer than the risk assessment")
        wrong_region = clear(debris_id(), region="door-lab-store")
        self.assertTrue(self.register.clear_restriction(wrong_region, 20.0).startswith(
            "refused: evidence is for door-lab-store"))
        self.assertIn(debris_id(), self.register.constraints)


if __name__ == "__main__":
    unittest.main()
