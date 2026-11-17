"""Checks for risk management and rescue, grouped by requirement. Every input is a mock."""
import unittest
from dataclasses import replace

from collaboration import Ack, Collaboration, Signal
from coordination_kernel import FactKind, MapRef, MotionLimits, Phase, Report, ReportKind, ViewsValue
from mission_models import (
    AltitudeBand, Capability, CheckKind, Condition, ConstraintKind, EvidenceOrigin, ExecutionState,
    Goal, HealthStatus, OperatingConstraint, Point3, PoseEstimate, Provenance, RiskStatus, Stamp,
    Task, TaskKind, TaskStatus, UAV,
)
from risk_management import (
    Clearance, IncidentState, RiskRegister, RiskReport, StandOffObservation,
)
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
OBSERVER = INSPECTION | {Capability.RELATIVE_UAV_OBSERVATION}
SENSOR = "mock-relative-sensor"
LAB, LAB_DOOR, STANDOFF = "lab", "door-hall-lab", "hall-standoff"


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


class LostContactIncident(unittest.TestCase):
    """RISK-R4, RISK-R5. uav-1 is searching the lab when contact is lost."""

    def setUp(self):
        self.scheduler = make_scheduler()
        self.register = RiskRegister(self.scheduler)
        self.executor = MockExecutor(self.scheduler)
        self.scheduler.add_task(search_task(), 0.0)
        self.scheduler.schedule([make_uav("uav-1", 1.0)],
                                [route("search-lab", "uav-1", 2.0, 1.0, (LAB_DOOR,))], (), 1.0)
        self.executor.start("search-lab/attempt-1", 1.2)
        self.incident_id = self.register.contact_lost("uav-1", LAB, 3.0)
        self.incident = self.register.incidents[self.incident_id]
        self.lost_risk = f"lost_contact:mission-control-contact:uav-1:{LAB}"

    def investigate(self, uavs, routes, now=4.0):
        task_id = self.register.request_investigation(self.incident_id, STANDOFF, "hall-v1", now)
        attempts = self.scheduler.schedule(uavs, routes, self.register.active_constraints(), now)
        self.register.note_waiting_investigations(now)
        return task_id, attempts

    def observation(self, attempt_id, outcome="downed", observer="uav-2", seen=5.0, **kwargs):
        return StandOffObservation(f"mock-obs:{seen}", self.incident_id, attempt_id, observer, SENSOR,
                                   at(seen), outcome, "mock-range-bearing:1", region_id=LAB_DOOR
                                   if outcome == "downed" else None, **kwargs)

    def test_contact_loss_alone_is_not_a_failure(self):
        self.assertEqual(self.incident.state, IncidentState.CONTACT_LOST)
        self.assertEqual(self.incident.attempt_ids, ("search-lab/attempt-1",))
        self.assertEqual(phase(self.scheduler, "search-lab/attempt-1"), Phase.RECONCILE)
        self.assertEqual(self.register.risks[self.lost_risk].status, RiskStatus.SUSPECTED)
        self.assertEqual(self.register.blocked_routes(), {LAB: [self.lost_risk]})
        self.assertNotIn("confirmed_downed", [e["event"] for e in self.scheduler.events])

    def test_cut_off_work_is_not_reassigned(self):
        self.scheduler.schedule([make_uav("uav-2", 4.0)],
                                [route("search-lab", "uav-2", 1.0, 4.0, (SIDE_DOOR,))],
                                self.register.active_constraints(), 4.0)
        self.assertIsNone(self.scheduler.find_attempt("search-lab/attempt-2"))

    def test_no_investigator_without_the_observation_capability(self):
        task_id, attempts = self.investigate([make_uav("uav-2", 4.0)],
                                             [route(f"investigate-{self.incident_id}", "uav-2", 1.0, 4.0)])
        self.assertEqual(attempts, [])
        self.assertEqual(self.incident.state, IncidentState.CONTACT_LOST)
        self.assertIn("missing capability: relative_uav_observation", self.incident.reason)
        events = [e for e in self.scheduler.events if e["event"] == "incident_unresolved"]
        self.assertEqual(events[-1]["incident"], self.incident_id)

    def test_no_investigator_through_the_suspected_area(self):
        task_id, attempts = self.investigate(
            [make_uav("uav-2", 4.0, OBSERVER)],
            [route(f"investigate-{self.incident_id}", "uav-2", 1.0, 4.0, (LAB,))])
        self.assertEqual(attempts, [])
        self.assertIn(f"keep-out keep-out:{self.lost_risk} covers {LAB}",
                      self.register._latest_deferral(task_id)["uav-2"])
        self.assertIn("no investigation running", self.incident.reason)

    def test_stand_off_point_cannot_be_inside_a_keep_out(self):
        result = self.register.request_investigation(self.incident_id, LAB, "lab-v1", 4.0)
        self.assertEqual(result, f"refused: stand-off point {LAB} is inside a keep-out")

    def test_investigator_with_a_safe_route_confirms_the_incident(self):
        task_id, attempts = self.investigate(
            [make_uav("uav-2", 4.0, OBSERVER)],
            [route(f"investigate-{self.incident_id}", "uav-2", 1.0, 4.0, ("hall",))])
        self.assertEqual(attempts, [f"{task_id}/attempt-1"])
        self.executor.start(attempts[0], 4.2)
        self.assertEqual(self.register.observe_incident(self.observation(attempts[0]), 5.0),
                         "confirmed_downed")
        self.assertEqual(self.executor.send(attempts[0], ReportKind.SUCCEEDED, 5.5, True), "succeeded")
        self.assertEqual(self.incident.state, IncidentState.CONFIRMED_DOWNED)
        downed = f"downed_uav:{SENSOR}:uav-1:{LAB_DOOR}"
        self.assertEqual(self.register.blocked_routes(), {LAB: [self.lost_risk], LAB_DOOR: [downed]})
        self.assertIn(downed, self.incident.risk_ids)
        # Seeing it down does not stop the old attempt; that needs recovery.
        self.assertEqual(phase(self.scheduler, "search-lab/attempt-1"), Phase.RECONCILE)

    def test_inconclusive_observation_keeps_the_incident_open(self):
        task_id, attempts = self.investigate(
            [make_uav("uav-2", 4.0, OBSERVER)],
            [route(f"investigate-{self.incident_id}", "uav-2", 1.0, 4.0, ("hall",))])
        self.executor.start(attempts[0], 4.2)
        result = self.register.observe_incident(self.observation(attempts[0], "inconclusive"), 5.0)
        self.assertEqual(result, "inconclusive")
        self.assertTrue(self.executor.send(attempts[0], ReportKind.SUCCEEDED, 5.5, True)
                        .startswith("refused success"))
        self.assertEqual(self.incident.state, IncidentState.INCONCLUSIVE)
        self.assertEqual(self.register.blocked_routes(), {LAB: [self.lost_risk]})

    def test_observation_must_come_from_the_running_investigator(self):
        task_id, attempts = self.investigate(
            [make_uav("uav-2", 4.0, OBSERVER)],
            [route(f"investigate-{self.incident_id}", "uav-2", 1.0, 4.0, ("hall",))])
        cases = {
            "attempt is proposed, not running": self.observation(attempts[0]),
        }
        for reason, observation in cases.items():
            self.assertEqual(self.register.observe_incident(observation, 5.0), "refused: " + reason)
        self.executor.start(attempts[0], 4.2)
        cases = {
            "uav-3 is not running " + attempts[0]: self.observation(attempts[0], observer="uav-3"),
            "search-lab/attempt-1 is not this incident's investigation":
                self.observation("search-lab/attempt-1"),
            "captured before the investigation started": self.observation(attempts[0], seen=4.0),
            "a downed outcome must name the region where the UAV was seen":
                replace(self.observation(attempts[0]), region_id=None),
            "evaluation-only evidence cannot confirm an incident":
                self.observation(attempts[0], origin=EvidenceOrigin.EVALUATION_ONLY),
        }
        for reason, observation in cases.items():
            with self.subTest(reason):
                self.assertEqual(self.register.observe_incident(observation, 5.0), "refused: " + reason)
        self.assertEqual(self.incident.state, IncidentState.CONTACT_LOST)

    def test_contact_restored_recovers_but_keeps_the_keep_out(self):
        task_id, attempts = self.investigate([make_uav("uav-2", 4.0)], [])
        self.register.contact_restored("uav-1", 6.0)
        self.assertEqual(self.incident.state, IncidentState.RECOVERED)
        self.assertEqual(self.scheduler.tasks[task_id].task.status, TaskStatus.CANCELLED)
        self.assertEqual(self.register.blocked_routes(), {LAB: [self.lost_risk]})


class LostContactWithCollaboration(unittest.TestCase):
    """RISK-R4: the collaboration's contact gap is used, not a second copy of it."""

    def test_collaboration_marks_the_gap(self):
        scheduler = make_scheduler()
        collab = Collaboration(scheduler, ("uav-1", "uav-2"))
        collab.send_signal(Signal.START, 0.0)
        for uav_id in ("uav-1", "uav-2"):
            collab.receive_ack(Ack(RUN, f"{RUN}/start", uav_id, at(0.0)), 0.0)
        register = RiskRegister(scheduler, collab)
        scheduler.add_task(search_task(), 0.0)
        collab.schedule([make_uav("uav-1", 1.0)], [route("search-lab", "uav-1", 2.0, 1.0)], (), 1.0)
        incident_id = register.contact_lost("uav-1", LAB, 3.0)
        self.assertIn("uav-1", collab.gaps)
        self.assertEqual(register.incidents[incident_id].attempt_ids, ("search-lab/attempt-1",))
        self.assertEqual(register.contact_lost("uav-1", LAB, 3.5), incident_id)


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
