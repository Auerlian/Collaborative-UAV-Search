"""Checks for risk management and rescue, grouped by requirement. Every input is a mock."""
import unittest

from coordination_kernel import FactKind, MapRef, MotionLimits
from mission_models import AltitudeBand, EvidenceOrigin, RiskStatus, Stamp
from risk_management import Clearance, RiskRegister, RiskReport
from task_assignment import LAB_ROUTINES, TaskScheduler

RUN = "risk-test"
CLOCK = f"simulation:{RUN}"
MAP = MapRef("test-map", 1, "map")
LIMITS = MotionLimits(0.6, AltitudeBand(0.5, 1.5, "map"), 0.4)  # Mock limits.
PLANNER = "mock-route-planner"
EVIDENCE = {FactKind.VIEWS_DONE: "mock-search", FactKind.INCIDENT_OBSERVED: "mock-relative-sensor"}
DOOR = "door-hall-lab"


def at(seconds, clock=CLOCK):
    return Stamp(seconds, clock)


def make_scheduler():
    return TaskScheduler(RUN, MAP, LAB_ROUTINES, LIMITS, PLANNER, EVIDENCE)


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
