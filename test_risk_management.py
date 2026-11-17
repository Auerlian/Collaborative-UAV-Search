"""Check the two risk demos and the cases that could leave a route unsafe."""
import unittest
from dataclasses import replace

from collaboration import Ack, Collaboration, Signal
from coordination_kernel import Phase, ReportKind
from mission_models import EvidenceOrigin, RiskStatus, Stamp, TaskStatus
from risk_example import DOOR, OBSERVER, OPERATOR, SENSOR, SIDE_DOOR, MockRun
from risk_example import blocked_doorway, lost_uav_recovery, search_lab
from risk_management import (
    Clearance, IncidentState, OperatorConfirmation, RiskRegister, RiskReport,
    StandOffObservation, risk_id_for,
)


def events(run, name):
    return [event for event in run.scheduler.events if event["event"] == name]


class RiskTests(unittest.TestCase):

    def setUp(self):
        self.run = MockRun("risk-test")
        self.register = self.run.register

    def block(self, region=DOOR, at=5.0):
        report = RiskReport("blocked_doorway", region, "mock-mapping",
                            f"scan-{at}", self.run.at(at), "debris in doorway")
        self.register.open_restriction(report, at)
        return risk_id_for(report)

    def start_search(self):
        self.run.scheduler.add_task(search_lab(self.run.at(0.0)), 0.0)
        route = self.run.route("search-lab", "uav-1", 2.0, 1.0, (DOOR,))
        attempt, = self.run.schedule([self.run.uav("uav-1", 1.0)], [route], 1.0)
        self.run.start(attempt, 1.2)
        return attempt

    def phase(self, attempt):
        index = self.run.scheduler.find_attempt(attempt)
        return self.run.scheduler.ledger[index].phase

    def start_investigation(self, collaboration=None):
        incident_id = self.register.contact_lost("uav-1", "lab", 3.0)
        task = self.register.request_investigation(incident_id, "hall", "hall-v1", 4.0)
        uavs = [self.run.uav("uav-2", 4.0, OBSERVER)]
        routes = [self.run.route(task, "uav-2", 1.0, 4.0, ("hall",))]
        if collaboration is None:
            attempt, = self.run.schedule(uavs, routes, 4.0)
        else:
            attempt, = collaboration.schedule(uavs, routes, self.register.active_constraints(), 4.0)
        self.run.start(attempt, 4.2)
        return StandOffObservation("obs-5", incident_id, attempt, "uav-2", SENSOR,
                                   self.run.at(5.0), "downed", "mock-view", region_id=DOOR)

    def confirm(self, incident_id, at=8.0):
        confirmation = OperatorConfirmation(f"op-{at}", OPERATOR, self.run.at(at),
                                            "UAV stopped and area cleared", incident_id=incident_id)
        return self.register.confirm_by_operator(confirmation, at)

    def test_doorway_demo_keeps_the_second_blocker_and_reassigns_after_stop(self):
        run = blocked_doorway()
        first, second = events(run, "risk_opened")
        self.assertEqual((first["source"], first["evidence"], first["observed_at"]),
                         ("mock-mapping", "mock-occupancy:scan-30", 2.8))
        cleared, last_clearance = events(run, "risk_cleared")
        self.assertEqual(cleared["still_blocked_by"], [second["risk"]])
        self.assertEqual(last_clearance["still_blocked_by"], [])
        self.assertIn("expired", events(run, "risk_review_needed")[0]["reason"])

        stopped, = events(run, "assignment_cancelled")
        original, replacement = events(run, "assignment_proposed")
        self.assertEqual(stopped["attempt"], original["attempt"])
        self.assertLess(stopped["time_s"], replacement["time_s"])
        self.assertEqual(replacement["uav"], "uav-2")
        self.assertEqual(run.scheduler.tasks["search-lab"].task.status, TaskStatus.COMPLETED)

    def test_recovery_demo_checks_routes_and_retries_after_operator_clearance(self):
        run = lost_uav_recovery()
        waiting, = events(run, "task_deferred")
        self.assertIn("keep-out", waiting["uavs"]["uav-2"])
        self.assertIn("relative_uav_observation", waiting["uavs"]["uav-3"])
        self.assertEqual(len(events(run, "operator_confirmation_refused")), 3)
        stopped, = events(run, "assignment_resolved_without_report")
        retry = events(run, "assignment_proposed")[-1]
        self.assertEqual(stopped["attempt"], "search-lab/attempt-1")
        self.assertLess(stopped["time_s"], retry["time_s"])
        self.assertEqual(run.scheduler.tasks["search-lab"].task.status, TaskStatus.COMPLETED)
        self.assertEqual(run.register.unresolved_incidents(), [])

    def test_new_risk_can_stop_an_attempt_on_its_refreshed_route(self):
        attempt = self.start_search()
        route = self.run.route("search-lab", "uav-1", 2.0, 2.0, (SIDE_DOOR,))
        self.run.schedule([], [route], 2.0)
        self.assertEqual(self.phase(attempt), Phase.APPLIED)
        self.block(SIDE_DOOR, at=3.0)
        self.assertEqual(self.phase(attempt), Phase.CANCEL_REQUESTED)

    def test_attempt_cannot_refresh_its_route_through_an_existing_keep_out(self):
        attempt = self.start_search()
        risk_id = self.block(SIDE_DOOR, at=2.0)
        self.assertEqual(self.phase(attempt), Phase.APPLIED)
        route = self.run.route("search-lab", "uav-1", 2.0, 3.0, (SIDE_DOOR,))
        self.run.schedule([], [route], 3.0)
        self.assertEqual(self.phase(attempt), Phase.CANCEL_REQUESTED)
        self.assertIn(risk_id, events(self.run, "cancellation_requested")[-1]["reason"])

    def test_waiting_work_cannot_use_a_blocked_doorway(self):
        risk_id = self.block()
        self.run.scheduler.add_task(search_lab(self.run.at(6.0)), 6.0)
        route = self.run.route("search-lab", "uav-2", 1.0, 6.0, (DOOR,))
        self.assertEqual(self.run.schedule([self.run.uav("uav-2", 6.0)], [route], 6.0), [])
        self.assertIn(risk_id, events(self.run, "task_deferred")[-1]["uavs"]["uav-2"])

    def test_clearance_must_be_fresh_and_match_the_risk(self):
        risk_id = self.block()
        report = Clearance(risk_id, DOOR, "mock-mapping", "clear-10", self.run.at(10.0), "clear")
        for invalid in (replace(report, region_id=SIDE_DOOR),
                        replace(report, producer="mock-perception"),
                        replace(report, observed_at=self.run.at(5.0))):
            self.assertTrue(self.register.clear_restriction(invalid, 12.0).startswith("refused:"))
        self.assertTrue(self.register.clear_restriction(report, 30.0).startswith("refused:"))
        self.assertIn(risk_id, self.register.constraints)
        self.assertIn("expired", events(self.run, "risk_review_needed")[-1]["reason"])

    def test_old_assessments_are_flagged_for_review_and_keep_the_constraint(self):
        risk_id = self.block()
        self.assertEqual(self.register.check_reviews(64.0), [])
        self.assertEqual(self.register.check_reviews(65.0), [risk_id])
        self.register.check_reviews(70.0)
        self.assertEqual(len(events(self.run, "risk_review_needed")), 1)
        self.assertIn(risk_id, self.register.constraints)

    def test_bad_risk_reports_leave_the_route_open(self):
        report = RiskReport("blocked_doorway", DOOR, "mock-mapping", "scan-1",
                            self.run.at(1.0), "blocked")
        for invalid in (replace(report, evidence_id=""), replace(report, rule="unknown"),
                        replace(report, observed_at=Stamp(1.0, "different-clock")),
                        replace(report, origin=EvidenceOrigin.EVALUATION_ONLY)):
            self.assertTrue(self.register.open_restriction(invalid, 2.0).startswith("refused:"))
        self.assertEqual(self.register.blocked_routes(), {})

    def test_operator_checks_all_risk_ids_before_clearing(self):
        risk_id = self.block()
        confirmation = OperatorConfirmation("op-9", OPERATOR, self.run.at(9.0), "checked by hand",
                                            risk_ids=(risk_id,))
        for invalid in (replace(confirmation, risk_ids=(risk_id, risk_id)),
                        replace(confirmation, operator_id="unknown")):
            self.assertTrue(self.register.confirm_by_operator(invalid, 9.0).startswith("refused:"))
            self.assertIn(risk_id, self.register.constraints)
        self.assertEqual(self.register.confirm_by_operator(confirmation, 9.0), "confirmed")
        self.assertEqual(self.register.risks[risk_id].status, RiskStatus.CLEARED)

    def test_lost_contact_keeps_ownership_and_operator_can_clear_after_reconnect(self):
        attempt = self.start_search()
        collaboration = Collaboration(self.run.scheduler, ("uav-1", "uav-2"))
        self.register = RiskRegister(self.run.scheduler, collaboration, (OPERATOR,))
        incident_id = self.register.contact_lost("uav-1", "lab", 3.0)
        incident = self.register.incidents[incident_id]
        self.assertEqual(incident.state, IncidentState.CONTACT_LOST)
        self.assertEqual(self.phase(attempt), Phase.RECONCILE)
        self.assertTrue(self.register.request_investigation(incident_id, "lab", "lab-v1", 4.0)
                        .startswith("refused:"))
        self.register.contact_restored("uav-1", 6.0)
        self.assertEqual(incident.state, IncidentState.CONTACT_RESTORED)
        self.assertIn("lab", self.register.blocked_routes())
        self.assertNotIn("uav-1", collaboration.gaps)
        self.assertEqual(self.register.contact_lost("uav-1", "doorway", 7.0), incident_id)
        self.assertIn("uav-1", collaboration.gaps)
        self.assertEqual(set(self.register.blocked_routes()), {"lab", "doorway"})
        self.register.contact_restored("uav-1", 7.5)
        self.assertEqual(self.confirm(incident_id), "confirmed")
        self.assertEqual(incident.state, IncidentState.RECOVERED)
        self.assertEqual(self.register.blocked_routes(), {})

    def test_confirmation_only_clears_the_named_incident(self):
        first = self.register.contact_lost("uav-1", "lab", 3.0)
        second = self.register.contact_lost("uav-2", "lab", 4.0)
        self.assertEqual(self.confirm(second), "confirmed")
        self.assertEqual(self.register.unresolved_incident_ids(), [first])
        self.assertEqual(self.register.blocked_routes(), {"lab": self.register.incidents[first].risk_ids})
        new_incident = self.register.contact_lost("uav-2", "lab", 9.0)
        risk_id, = self.register.incidents[new_incident].risk_ids
        confirmation = OperatorConfirmation("op-10", OPERATOR, self.run.at(10.0), "lab clear",
                                            risk_ids=(risk_id,))
        self.assertIn(f"belongs to {new_incident}", self.register.confirm_by_operator(confirmation, 10.0))

    def test_only_the_running_investigator_can_confirm_down(self):
        observation = self.start_investigation()
        wrong_observer = replace(observation, observer_uav="uav-3")
        self.assertTrue(self.register.observe_incident(wrong_observer, 5.0).startswith("refused:"))
        self.assertEqual(self.register.observe_incident(observation, 5.0), "confirmed_downed")
        uncertain = replace(observation, id="obs-6", captured_at=self.run.at(6.0),
                            outcome="inconclusive", region_id=None)
        self.assertTrue(self.register.observe_incident(uncertain, 6.0).startswith("refused:"))
        self.assertEqual(self.run.report(observation.attempt_id, ReportKind.SUCCEEDED, 6.5, True),
                         "succeeded")
        incident = self.register.incidents[observation.incident_id]
        self.assertEqual(incident.state, IncidentState.CONFIRMED_DOWNED)

    def test_inconclusive_observation_keeps_the_incident_open(self):
        observation = replace(self.start_investigation(), outcome="inconclusive", region_id=None)
        self.assertEqual(self.register.observe_incident(observation, 5.0), "inconclusive")
        self.assertEqual(self.register.unresolved_incident_ids(), [observation.incident_id])
        self.assertIn("lab", self.register.blocked_routes())

    def test_fleet_closeout_reports_an_incident_even_after_contact_returns(self):
        collaboration = Collaboration(self.run.scheduler, ("uav-1", "uav-2"))
        collaboration.send_signal(Signal.START, 0.0)
        collaboration.receive_ack(Ack(self.run.scheduler.run, f"{self.run.scheduler.run}/start",
                                      "uav-2", self.run.at(0.0)), 0.0)
        self.register = RiskRegister(self.run.scheduler, collaboration)
        observation = self.start_investigation(collaboration)
        self.assertEqual(self.register.observe_incident(observation, 5.0), "confirmed_downed")
        self.run.report(observation.attempt_id, ReportKind.SUCCEEDED, 5.5, True)
        self.register.contact_restored("uav-1", 6.0)
        collaboration.send_signal(Signal.ABORT, 7.0)
        for uav_id in collaboration.fleet:
            ack = Ack(self.run.scheduler.run, f"{self.run.scheduler.run}/abort", uav_id, self.run.at(8.0))
            collaboration.receive_ack(ack, 8.0)
        self.assertEqual(collaboration.check_closeout(8.0), "closed")
        self.assertEqual(events(self.run, "mission_closed")[0]["unresolved_incidents"],
                         [observation.incident_id])


if __name__ == "__main__":
    unittest.main()
