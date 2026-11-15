"""Checks for multi-agent collaboration, grouped by requirement. Every input is a mock."""
import unittest
from dataclasses import replace

import collaboration_example

from collaboration import (
    Ack, BufferedResult, Collaboration, CollaborationError, CoverageSummary, Inbox, Message,
    MessageKind, SecondView, Sighting, Signal, Verdict,
)
from coordination_kernel import BooleanValue, FactKind, MapRef, MotionLimits, Phase, Report, ReportKind
from mission_models import (
    AltitudeBand, Capability, CheckKind, Condition, CoverageEstimate, EvidenceOrigin, ExecutionState,
    Goal, HealthStatus, MissionStatus, Observation, Point3, PoseEstimate, Provenance, Stamp, Task, TaskKind,
    TaskStatus, UAV,
)
from role_assignment import RoleAssigner, RoleRules
from task_assignment import LAB_ROUTINES, RouteResult, TaskScheduler

RUN = "collab-test"
CLOCK = f"simulation:{RUN}"
MAP = MapRef("test-map", 1, "map")
LIMITS = MotionLimits(0.6, AltitudeBand(0.5, 1.5, "map"), 0.4)  # Mock limits.
PLANNER = "mock-route-planner"
PERCEPTION = "mock-perception"
EVIDENCE = {FactKind.VIEWS_DONE: PERCEPTION, FactKind.TARGET_VERIFIED: PERCEPTION,
            FactKind.FRONTIER_DONE: "mock-mapping"}
INSPECTION = frozenset({Capability.WAYPOINT_FLIGHT, Capability.RGB_INSPECTION,
                        Capability.TARGET_DETECTION})
FLEET = ("uav-1", "uav-2", "uav-3")


def at(seconds):
    return Stamp(seconds, CLOCK)


def make_uav(uav_id, seen, capabilities=INSPECTION, health=HealthStatus.OPERATIONAL):
    pose = PoseEstimate(Point3(0.0, 0.0, 1.0), (0.0, 0.0, 0.0, 1.0), "map",
                        Provenance("mock-localiser", at(seen), 1))
    return UAV(uav_id, frozenset(capabilities), health, ExecutionState.IDLE,
               Provenance(f"mock-{uav_id}-status", at(seen), 1), pose_estimate=pose)


def fleet(seen, **changes):
    """All three UAVs, idle and healthy. `changes` maps a UAV ID to a replace() dict."""
    return [replace(make_uav(uav_id, seen), **changes.get(uav_id, {})) for uav_id in FLEET]


def route(task_id, uav_id, cost, computed):
    return RouteResult(task_id, uav_id, cost is not None, cost, MAP, at(computed), PLANNER)


def observation(obs_id, source, captured, ref=None, origin=EvidenceOrigin.OPERATIONAL, clock=CLOCK):
    return Observation(obs_id, "target_candidate", source,
                       Provenance(PERCEPTION, Stamp(captured, clock), 1, origin),
                       f"{source}/camera", "mock-detection-v1", ref or f"mock-image:{obs_id}")


def sighting(obs_id="obs-1", source="uav-1", captured=4.0, candidate="target-1", **kwargs):
    return Sighting(candidate, observation(obs_id, source, captured, **kwargs), "alcove-door",
                    "alcove-far-side")


def make_collaboration(assigner_rules=None, capacity=8, started=True):
    """A collaboration for the mock fleet. By default Start is sent and acknowledged at t=0."""
    scheduler = TaskScheduler(RUN, MAP, LAB_ROUTINES, LIMITS, PLANNER, EVIDENCE)
    assigner = RoleAssigner(scheduler, assigner_rules) if assigner_rules else None
    collab = Collaboration(scheduler, FLEET, assigner, inbox=Inbox(capacity))
    if started:
        collab.send_signal(Signal.START, 0.0)
        acknowledge(collab, Signal.START, FLEET, 0.0)
    return collab


def acknowledge(collab, signal, uav_ids, seconds):
    command = f"{RUN}/{signal.value}"
    return [collab.receive_ack(Ack(RUN, command, uav_id, at(seconds)), seconds) for uav_id in uav_ids]


def coverage_message(source, sequence, room, fraction=0.5):
    summary = CoverageSummary(room, CoverageEstimate(fraction, "mock-count",
                                                     Provenance("mock-search", at(1.0), 1)))
    return Message(MessageKind.COVERAGE, source, sequence, summary)


def frontier_task(room="workshop", created=0.0):
    task_id = f"frontier-{room}"
    return Task(id=task_id, kind=TaskKind.EXPLORE_FRONTIER, goal=Goal(region_id=room), priority=3,
                required_capabilities=frozenset({Capability.WAYPOINT_FLIGHT}), preconditions=(),
                ongoing_guards=(),
                completion_criteria=(Condition(f"{task_id}-done", CheckKind.FRONTIER_DONE, task_id),),
                created=Provenance("mock-search-planner", at(created), 1), max_attempts=2)


def verify_routes(computed, costs=None):
    costs = costs or {"uav-1": 1.0, "uav-2": 2.0, "uav-3": 3.0}
    return [route("verify-target-1", uav_id, cost, computed) for uav_id, cost in costs.items()]


def events(collab, name):
    return [event for event in collab.scheduler.events if event["event"] == name]


class MockExecutor:
    """Stands in for the flight executor. It numbers its reports per attempt."""

    def __init__(self, collab):
        self.collab = collab
        self.sent = {}

    def send(self, attempt_id, kind, seconds, quiescent=False):
        scheduler = self.collab.scheduler
        execution = scheduler.ledger[scheduler.find_attempt(attempt_id)]
        self.sent[attempt_id] = self.sent.get(attempt_id, 0) + 1
        report = Report(execution.proposal.key, self.sent[attempt_id], kind, at(seconds), quiescent)
        return self.collab.receive_report(report, seconds)

    def start(self, attempt_id, seconds):
        self.send(attempt_id, ReportKind.ACCEPTED, seconds)
        self.send(attempt_id, ReportKind.APPLIED, seconds + 0.1)


def running_verification(costs=None):
    """A collaboration with uav-1's sighting and the verification running on uav-2 from t=6.1."""
    collab = make_collaboration()
    executor = MockExecutor(collab)
    collab.receive_sighting(sighting(), 5.0)
    attempts = collab.schedule(fleet(6.0), verify_routes(6.0, costs), (), 6.0)
    executor.start(attempts[0], 6.0)
    return collab, executor, attempts[0]


def second_view(attempt, verdict, obs_id="view-1", source="uav-2", captured=7.0,
                viewpoint="alcove-far-side", candidate="target-1"):
    return SecondView(candidate, "verify-target-1", attempt, viewpoint, verdict,
                      observation(obs_id, source, captured))


class SharedSightingTests(unittest.TestCase):
    """COLLAB-R1: identity is kept and duplicates have one mission effect."""

    def test_sighting_keeps_source_times_and_evidence(self):
        collab = make_collaboration()
        self.assertEqual(collab.receive_sighting(sighting(), 5.0), "reported")
        event = events(collab, "sighting_reported")[0]
        self.assertEqual((event["source"], event["observation"], event["candidate"]),
                         ("uav-1", "obs-1", "target-1"))
        self.assertEqual((event["captured_at"], event["received_at"]), (4.0, 5.0))
        self.assertEqual(event["evidence"], "mock-image:obs-1")
        finding = collab.candidates["target-1"].findings[0]
        self.assertEqual(finding.received_at, at(5.0))
        self.assertEqual(finding.sighting.observation.provenance.observed_at, at(4.0))

    def test_repeat_delivery_creates_one_task(self):
        collab = make_collaboration()
        collab.receive_sighting(sighting(), 5.0)
        self.assertEqual(collab.receive_sighting(sighting(), 6.0), "ignored: duplicate")
        self.assertEqual(list(collab.scheduler.tasks), ["verify-target-1"])
        self.assertEqual(len(events(collab, "verification_requested")), 1)
        self.assertEqual(len(collab.candidates["target-1"].findings), 1)

    def test_second_report_of_same_candidate_is_merged(self):
        collab = make_collaboration()
        collab.receive_sighting(sighting(), 5.0)
        self.assertEqual(collab.receive_sighting(sighting("obs-2", captured=5.5), 6.0), "merged")
        self.assertEqual(list(collab.scheduler.tasks), ["verify-target-1"])
        self.assertEqual(len(collab.candidates["target-1"].findings), 2)

    def test_reused_observation_id_with_other_content_is_refused(self):
        collab = make_collaboration()
        collab.receive_sighting(sighting(), 5.0)
        result = collab.receive_sighting(sighting(captured=4.5), 6.0)
        self.assertTrue(result.startswith("refused: observation ID reused"))
        self.assertEqual(len(collab.candidates["target-1"].findings), 1)

    def test_bad_sightings_are_refused_without_a_task(self):
        cases = {
            "unknown source": sighting(source="uav-9"),
            "evaluation-only": sighting(origin=EvidenceOrigin.EVALUATION_ONLY),
            "other clock": sighting(clock="simulation:other-run"),
            "future time": sighting(captured=9.0),
        }
        for name, bad in cases.items():
            with self.subTest(name):
                collab = make_collaboration()
                self.assertTrue(collab.receive_sighting(bad, 5.0).startswith("refused"))
                self.assertEqual(collab.scheduler.tasks, {})

    def test_sighting_needs_a_different_second_viewpoint(self):
        with self.assertRaises(CollaborationError):
            Sighting("target-1", observation("obs-1", "uav-1", 4.0), "alcove-door", "alcove-door")


class TeammateChoiceTests(unittest.TestCase):
    """COLLAB-R2: one task, a different capable UAV, or the work stays pending."""

    def test_reporter_is_not_chosen_even_when_nearest(self):
        collab = make_collaboration()
        collab.receive_sighting(sighting(), 5.0)
        attempts = collab.schedule(fleet(6.0), verify_routes(6.0), (), 6.0)
        self.assertEqual(attempts, ["verify-target-1/attempt-1"])
        decision = events(collab, "allocation_decision")[0]
        self.assertEqual(decision["uav"], "uav-2")
        self.assertEqual(decision["not_eligible"]["uav-1"], "reporter cannot verify its own sighting")

    def test_no_eligible_teammate_leaves_verification_pending(self):
        collab = make_collaboration()
        collab.receive_sighting(sighting(), 5.0)
        uavs = fleet(6.0, **{"uav-2": {"capabilities": frozenset({Capability.WAYPOINT_FLIGHT})}})
        routes = verify_routes(6.0, {"uav-1": 1.0, "uav-2": 2.0, "uav-3": None})
        self.assertEqual(collab.schedule(uavs, routes, (), 6.0), [])
        self.assertEqual(collab.scheduler.tasks["verify-target-1"].task.status, TaskStatus.BLOCKED)
        candidate = collab.candidates["target-1"]
        self.assertEqual(candidate.status, "pending")
        self.assertIn("no eligible UAV", candidate.reason)
        waiting = events(collab, "verification_waiting")[0]
        self.assertEqual(waiting["candidate"], "target-1")
        self.assertFalse(any(e.get("uav") == "uav-1" for e in events(collab, "assignment_proposed")))

    def test_reporter_exclusion_also_applies_through_the_role_assigner(self):
        collab = make_collaboration(RoleRules("dynamic"))
        collab.receive_sighting(sighting(), 5.0)
        attempts = collab.schedule(fleet(6.0), verify_routes(6.0), (), 6.0)
        self.assertEqual(len(attempts), 1)
        owner = collab.scheduler.active_attempt(task_id="verify-target-1")
        self.assertEqual(owner.proposal.key.uav, "uav-2")
        self.assertEqual(owner.phase, Phase.PROPOSED)
        self.assertEqual(events(collab, "role_requested")[0]["uav"], "uav-2")


class TeammateEvidenceTests(unittest.TestCase):
    """COLLAB-R3: confirmed, rejected and inconclusive are kept apart and tied to one attempt."""

    def test_confirmation_completes_only_after_the_success_report(self):
        collab, executor, attempt = running_verification()
        self.assertEqual(collab.receive_second_view(second_view(attempt, Verdict.CONFIRMED), 7.5),
                         "confirmed")
        self.assertEqual(collab.candidates["target-1"].status, "awaiting_success")
        self.assertIsNone(collab.objective_met_by)
        self.assertEqual(executor.send(attempt, ReportKind.SUCCEEDED, 8.0, quiescent=True), "succeeded")
        self.assertEqual(collab.candidates["target-1"].status, "confirmed")
        self.assertEqual(collab.objective_met_by, "target-1")
        execution = collab.scheduler.ledger[collab.scheduler.find_attempt(attempt)]
        self.assertTrue(all(evidence.fact.execution == execution.proposal.key
                            for proof in execution.proof for evidence in proof.evidence))

    def test_rejection_stops_the_attempt_and_cannot_complete(self):
        collab, executor, attempt = running_verification()
        self.assertEqual(collab.receive_second_view(second_view(attempt, Verdict.REJECTED), 7.5),
                         "rejected")
        self.assertEqual(collab.candidates["target-1"].status, "rejected")
        result = executor.send(attempt, ReportKind.SUCCEEDED, 8.0, quiescent=True)
        self.assertTrue(result.startswith("refused success"))
        executor.send(attempt, ReportKind.CANCELLED, 8.5, quiescent=True)
        self.assertEqual(collab.scheduler.tasks["verify-target-1"].task.status, TaskStatus.CANCELLED)
        self.assertEqual(collab.candidates["target-1"].status, "rejected")
        self.assertIsNone(collab.objective_met_by)

    def test_inconclusive_view_records_nothing_and_allows_a_retry(self):
        collab, executor, attempt = running_verification()
        self.assertEqual(collab.receive_second_view(second_view(attempt, Verdict.INCONCLUSIVE), 7.5),
                         "inconclusive")
        self.assertFalse(any(e["kind"] == "target_verified" for e in events(collab, "evidence_recorded")))
        self.assertTrue(executor.send(attempt, ReportKind.SUCCEEDED, 8.0, quiescent=True)
                        .startswith("refused success"))
        executor.send(attempt, ReportKind.CANCELLED, 8.5, quiescent=True)
        self.assertEqual(collab.scheduler.tasks["verify-target-1"].task.status, TaskStatus.PENDING)
        self.assertEqual(collab.candidates["target-1"].status, "pending")

    def test_evidence_from_an_old_attempt_cannot_complete_the_new_one(self):
        collab, executor, first = running_verification()
        collab.receive_second_view(second_view(first, Verdict.INCONCLUSIVE), 7.5)
        executor.send(first, ReportKind.CANCELLED, 8.0, quiescent=True)
        second = collab.schedule(fleet(9.0), verify_routes(9.0), (), 9.0)[0]
        executor.start(second, 9.0)
        late = second_view(first, Verdict.CONFIRMED, obs_id="view-late", captured=9.5)
        self.assertIn("not the current attempt", collab.receive_second_view(late, 9.6))
        self.assertTrue(executor.send(second, ReportKind.SUCCEEDED, 10.0, quiescent=True)
                        .startswith("refused success"))
        self.assertEqual(collab.candidates["target-1"].status, "pending")

    def test_mismatched_second_views_are_refused(self):
        cases = {
            "other UAV": dict(source="uav-3"),
            "reporter": dict(source="uav-1"),
            "wrong viewpoint": dict(viewpoint="alcove-door"),
            "before running": dict(captured=6.05),
            "unknown candidate": dict(candidate="target-9"),
        }
        for name, change in cases.items():
            with self.subTest(name):
                collab, executor, attempt = running_verification()
                result = collab.receive_second_view(second_view(attempt, Verdict.CONFIRMED, **change), 7.5)
                self.assertTrue(result.startswith("refused"), result)
                self.assertEqual(collab.candidates["target-1"].status, "pending")
                self.assertTrue(executor.send(attempt, ReportKind.SUCCEEDED, 8.0, quiescent=True)
                                .startswith("refused success"))

    def test_view_before_the_attempt_is_applied_is_refused(self):
        collab = make_collaboration()
        collab.receive_sighting(sighting(), 5.0)
        attempt = collab.schedule(fleet(6.0), verify_routes(6.0), (), 6.0)[0]
        result = collab.receive_second_view(second_view(attempt, Verdict.CONFIRMED), 7.0)
        self.assertIn("attempt is proposed", result)

    def test_repeated_second_view_has_one_effect(self):
        collab, executor, attempt = running_verification()
        view = second_view(attempt, Verdict.CONFIRMED)
        collab.receive_second_view(view, 7.5)
        self.assertEqual(collab.receive_second_view(view, 7.6), "ignored: duplicate")
        self.assertEqual(len(events(collab, "second_view_confirmed")), 1)

    def test_last_inconclusive_attempt_leaves_candidate_unresolved(self):
        collab, executor, first = running_verification()
        collab.receive_second_view(second_view(first, Verdict.INCONCLUSIVE), 7.5)
        executor.send(first, ReportKind.CANCELLED, 8.0, quiescent=True)
        second = collab.schedule(fleet(9.0), verify_routes(9.0), (), 9.0)[0]
        executor.start(second, 9.0)
        collab.receive_second_view(second_view(second, Verdict.INCONCLUSIVE, obs_id="view-2",
                                               captured=9.5), 9.6)
        executor.send(second, ReportKind.CANCELLED, 10.0, quiescent=True)
        self.assertEqual(collab.scheduler.tasks["verify-target-1"].task.status, TaskStatus.FAILED)
        self.assertEqual(collab.candidates["target-1"].status, "unresolved")
        self.assertEqual(len(events(collab, "verification_unresolved")), 1)


class MessageQueueTests(unittest.TestCase):
    """COLLAB-R4: sightings first, summaries coalesced, bounded queue, control never waits."""

    def test_coverage_flood_stays_bounded_and_keeps_the_newest(self):
        collab = make_collaboration(capacity=4)
        for sequence in range(1, 201):
            collab.send(coverage_message("uav-1", sequence, f"room-{sequence % 3}", sequence / 200), 1.0)
        self.assertLessEqual(collab.inbox.optional_count(), 4)
        self.assertEqual(len(collab.inbox.coverage), 3)
        self.assertEqual(collab.inbox.coalesced, 197)
        collab.deliver(2.0, budget=10)
        self.assertEqual(collab.coverage[("uav-1", "room-2")].coverage.fraction, 200 / 200)

    def test_too_many_rooms_drops_the_oldest_summary_and_logs_it(self):
        collab = make_collaboration(capacity=2)
        for sequence, room in enumerate(("hall", "office", "store"), start=1):
            collab.send(coverage_message("uav-2", sequence, room), 1.0)
        self.assertEqual(collab.inbox.optional_count(), 2)
        self.assertEqual(len(collab.inbox.newest_coverage), 2)
        dropped = events(collab, "message_dropped")
        self.assertEqual(len(dropped), 1)
        self.assertEqual((dropped[0]["kind"], dropped[0]["sequence"]), ("coverage", 1))

    def test_older_coverage_summary_is_ignored(self):
        collab = make_collaboration()
        collab.send(coverage_message("uav-1", 5, "hall", 0.8), 1.0)
        collab.deliver(1.5)
        self.assertEqual(collab.send(coverage_message("uav-1", 4, "hall", 0.2), 2.0),
                         "ignored: older coverage summary")
        self.assertEqual(collab.coverage[("uav-1", "hall")].coverage.fraction, 0.8)

    def test_sighting_is_delivered_before_earlier_summaries(self):
        collab = make_collaboration(capacity=3)
        for sequence, room in enumerate(("hall", "office", "store"), start=1):
            collab.send(coverage_message("uav-2", sequence, room), 4.0)
        self.assertEqual(collab.send(Message(MessageKind.FINDING, "uav-1", 1, sighting()), 4.5), "queued")
        self.assertEqual(collab.inbox.optional_count(), 3)
        self.assertEqual(collab.deliver(5.0, budget=1), ["reported"])
        self.assertEqual(events(collab, "coverage_summary_delivered"), [])

    def test_finding_is_dropped_and_logged_only_when_all_places_hold_findings(self):
        collab = make_collaboration(capacity=1)
        collab.send(Message(MessageKind.FINDING, "uav-1", 1, sighting()), 4.5)
        result = collab.send(Message(MessageKind.FINDING, "uav-2", 1,
                                     sighting("obs-9", "uav-2", candidate="target-2")), 4.6)
        self.assertTrue(result.startswith("dropped"))
        self.assertEqual(events(collab, "message_dropped")[0]["kind"], "finding")

    def test_control_messages_are_handled_even_when_data_is_flooded(self):
        collab, executor, attempt = running_verification()
        for sequence in range(1, 50):
            collab.send(coverage_message("uav-3", sequence, f"room-{sequence}"), 7.0)
        collab.send(Message(MessageKind.FINDING, "uav-3", 1,
                            sighting("obs-other", "uav-3", candidate="target-2")), 7.2)
        view = second_view(attempt, Verdict.CONFIRMED)
        collab.send(Message(MessageKind.FINDING, "uav-2", 1, view), 7.5)
        key = collab.scheduler.ledger[collab.scheduler.find_attempt(attempt)].proposal.key
        report = Report(key, 3, ReportKind.SUCCEEDED, at(8.0), True)
        collab.send(Message(MessageKind.CONTROL, "uav-2", 1, report), 8.0)
        self.assertEqual(collab.deliver(8.0, budget=0), ["confirmed", "succeeded"])
        self.assertEqual(collab.candidates["target-1"].status, "confirmed")
        self.assertNotIn("target-2", collab.candidates)
        self.assertEqual(collab.deliver(8.1, budget=1), ["reported"])
        self.assertLessEqual(collab.inbox.optional_count(), 8)

    def test_full_control_queue_refuses_new_message_for_retry(self):
        collab = make_collaboration(started=False)
        collab.inbox = Inbox(control_capacity=2)
        collab.send_signal(Signal.START, 0.0)
        messages = [Message(MessageKind.CONTROL, uav, 1, Ack(RUN, f"{RUN}/start", uav, at(1.0)))
                    for uav in FLEET]
        self.assertEqual(collab.send(messages[0], 1.0), "queued")
        self.assertEqual(collab.send(replace(messages[0], sequence=2), 1.0),
                         "ignored: duplicate control message")
        self.assertEqual(collab.send(messages[1], 1.0), "queued")
        self.assertEqual(collab.send(messages[2], 1.0),
                         "refused: control queue full; retry after delivery")
        self.assertEqual(events(collab, "control_queue_full")[0]["source"], "uav-3")
        self.assertEqual(collab.deliver(1.1, budget=0), ["acknowledged", "acknowledged"])
        self.assertEqual(collab.send(messages[2], 1.2), "queued")
        self.assertEqual(collab.deliver(1.3, budget=0), ["acknowledged"])

    def test_message_from_another_sender_is_refused(self):
        collab = make_collaboration()
        collab.send(Message(MessageKind.FINDING, "uav-2", 1, sighting()), 4.5)
        self.assertEqual(collab.deliver(5.0), ["refused: sighting source differs from sender"])
        self.assertEqual(collab.candidates, {})


def offline_survey(valid_for=20.0):
    """uav-1 is running frontier-workshop (applied at 1.1 s) when contact is lost at 3.0 s."""
    collab = make_collaboration()
    collab.scheduler.policy_duration_s = valid_for
    executor = MockExecutor(collab)
    collab.scheduler.add_task(frontier_task(), 0.0)
    routes = [route("frontier-workshop", "uav-1", 1.0, 1.0)]
    attempt = collab.schedule(fleet(1.0), routes, (), 1.0)[0]
    executor.start(attempt, 1.0)
    collab.lose_contact("uav-1", 3.0)
    return collab, executor, attempt


def buffered_frontier(attempt, captured):
    return BufferedResult(attempt, "mock-mapping", at(captured), FactKind.FRONTIER_DONE, BooleanValue(True))


class ContactGapTests(unittest.TestCase):
    """COLLAB-R5: ownership is kept during a gap and reconciled before buffered results are used."""

    def test_work_is_not_reassigned_during_the_gap(self):
        collab, executor, attempt = offline_survey()
        routes = [route("frontier-workshop", uav_id, 1.0, 4.0) for uav_id in FLEET]
        lost = {"uav-1": {"health": HealthStatus.COMMUNICATION_LOST}}
        self.assertEqual(collab.schedule(fleet(4.0, **lost), routes, (), 4.0), [])
        execution = collab.scheduler.ledger[collab.scheduler.find_attempt(attempt)]
        self.assertEqual(execution.phase, Phase.RECONCILE)
        self.assertEqual(collab.scheduler.tasks["frontier-workshop"].task.status, TaskStatus.RUNNING)
        self.assertEqual(events(collab, "work_held_for_contact")[0]["attempts"], [attempt])
        self.assertIn("note", events(collab, "contact_lost")[0])
        self.assertIn("buffer results", events(collab, "attempt_unreconciled")[0]["mock_executor"])
        self.assertTrue(collab.scheduler.record_evidence(attempt, FactKind.FRONTIER_DONE, BooleanValue(True),
                                                         "mock-mapping", 3.5, 4.0).startswith("refused"))

    def test_idle_uav_out_of_contact_is_not_offered_new_work(self):
        for rules in (None, RoleRules("dynamic")):
            with self.subTest(with_role_assigner=rules is not None):
                collab = make_collaboration(rules)
                collab.lose_contact("uav-1", 1.0)
                collab.scheduler.add_task(frontier_task(), 1.0)
                routes = [route("frontier-workshop", "uav-1", 1.0, 1.0),
                          route("frontier-workshop", "uav-2", 2.0, 1.0)]
                collab.schedule(fleet(1.0), routes, (), 1.5)
                owner = collab.scheduler.active_attempt(task_id="frontier-workshop")
                self.assertEqual(owner.proposal.key.uav, "uav-2")

    def test_buffered_result_keeps_its_time_and_is_used_after_reconcile(self):
        collab, executor, attempt = offline_survey()
        buffered = [buffered_frontier(attempt, 4.0), buffered_frontier(attempt, 8.0)]
        results = collab.reconnect("uav-1", 6.0, attempt, buffered)
        self.assertEqual(results, ["recorded", "refused: capture time is later than reconnect"])
        self.assertEqual(len(events(collab, "buffered_result_used")), 1)
        recorded = events(collab, "evidence_recorded")[0]
        self.assertEqual((recorded["captured_at"], recorded["time_s"]), (4.0, 6.0))
        names = [e["event"] for e in collab.scheduler.events]
        self.assertLess(names.index("attempt_reconciled"), names.index("buffered_result_used"))
        self.assertEqual(executor.send(attempt, ReportKind.SUCCEEDED, 6.0, quiescent=True), "succeeded")

    def test_buffered_sighting_reaches_the_team_with_its_original_time(self):
        collab, executor, attempt = offline_survey()
        seen = BufferedResult(attempt, PERCEPTION, sighting=sighting(captured=4.0))
        self.assertEqual(collab.reconnect("uav-1", 6.0, attempt, [seen]), ["reported"])
        reported = events(collab, "sighting_reported")[0]
        self.assertEqual((reported["captured_at"], reported["received_at"]), (4.0, 6.0))

    def test_expired_policy_cancels_and_ignores_buffered_results(self):
        collab, executor, attempt = offline_survey(valid_for=5.0)
        results = collab.reconnect("uav-1", 8.0, attempt, [buffered_frontier(attempt, 4.0)])
        self.assertTrue(results[0].startswith("refused"))
        execution = collab.scheduler.ledger[collab.scheduler.find_attempt(attempt)]
        self.assertEqual(execution.phase, Phase.CANCEL_REQUESTED)
        executor.send(attempt, ReportKind.CANCELLED, 8.5, quiescent=True)
        self.assertEqual(collab.scheduler.tasks["frontier-workshop"].task.status, TaskStatus.PENDING)

    def test_uav_that_stopped_its_attempt_is_cancelled_cleanly(self):
        collab, executor, attempt = offline_survey()
        results = collab.reconnect("uav-1", 6.0, None, [buffered_frontier(attempt, 4.0)])
        self.assertIn("could not be reconciled", results[0])
        reconciled = events(collab, "attempt_reconciled")[0]
        self.assertIn("reports no attempt", reconciled["problem"])

    def test_stale_buffered_data_does_not_touch_newer_assignment_state(self):
        collab, executor, attempt = offline_survey()
        collab.reconnect("uav-1", 6.0, attempt)
        collab.scheduler.record_evidence(attempt, FactKind.FRONTIER_DONE, BooleanValue(True),
                                         "mock-mapping", 6.5, 6.5)
        collab.lose_contact("uav-1", 7.0)
        older = buffered_frontier(attempt, 5.0)
        old_attempt = buffered_frontier("frontier-hall/attempt-1", 6.0)
        results = collab.reconnect("uav-1", 8.0, attempt, [older, old_attempt])
        self.assertIn("older than frontier_done evidence", results[0])
        self.assertIn("was not running on uav-1", results[1])
        held = [s.update.fact for s in collab.scheduler.store.current
                if s.update.fact.key.kind == FactKind.FRONTIER_DONE]
        self.assertEqual(held[0].captured_at, at(6.5))

    def test_task_without_offline_authority_stops_on_reconnect(self):
        collab, executor, attempt = running_verification()
        collab.lose_contact("uav-2", 7.0)
        self.assertIn("buffer nothing", events(collab, "attempt_unreconciled")[0]["mock_executor"])
        late = BufferedResult(attempt, PERCEPTION, at(7.5), FactKind.TARGET_VERIFIED, BooleanValue(True))
        results = collab.reconnect("uav-2", 8.0, attempt, [late])
        self.assertIn("could not be reconciled", results[0])
        self.assertIn("may not keep working on verify_target offline",
                      events(collab, "attempt_reconciled")[0]["problem"])
        owner = collab.scheduler.active_attempt(task_id="verify-target-1")
        self.assertEqual(owner.phase, Phase.CANCEL_REQUESTED)
        view = second_view(attempt, Verdict.CONFIRMED, captured=7.5)
        self.assertIn("not running", collab.receive_second_view(view, 8.1))
        executor.send(attempt, ReportKind.CANCELLED, 8.2, quiescent=True)
        self.assertEqual(collab.scheduler.tasks["verify-target-1"].task.status, TaskStatus.PENDING)

    def test_repeated_contact_loss_and_unknown_reconnect_are_harmless(self):
        collab, executor, attempt = offline_survey()
        self.assertEqual(collab.lose_contact("uav-1", 3.5), "ignored: already out of contact")
        self.assertEqual(collab.reconnect("uav-2", 4.0, None), [])
        self.assertEqual(events(collab, "reconnect_refused")[0]["uav"], "uav-2")


class MissionSignalTests(unittest.TestCase):
    """COLLAB-R6, COLLAB-R7: run-scoped commands, acknowledgements and closeout."""

    def test_nothing_is_dispatched_before_start(self):
        collab = make_collaboration(started=False)
        collab.scheduler.add_task(frontier_task(), 0.0)
        routes = [route("frontier-workshop", "uav-1", 1.0, 1.0)]
        self.assertEqual(collab.schedule(fleet(1.0), routes, (), 1.0), [])
        self.assertEqual(events(collab, "dispatch_blocked")[0]["reason"], "mission not started")

    def test_only_uavs_that_acknowledged_start_get_work(self):
        collab = make_collaboration(started=False)
        self.assertEqual(collab.send_signal(Signal.START, 0.0), "sent")
        self.assertEqual(collab.send_signal(Signal.START, 0.5), "ignored: already sent")
        acknowledge(collab, Signal.START, ["uav-2"], 0.5)
        self.assertEqual(acknowledge(collab, Signal.START, ["uav-2"], 0.6), ["ignored: duplicate"])
        collab.scheduler.add_task(frontier_task(), 0.0)
        routes = [route("frontier-workshop", uav_id, cost, 1.0)
                  for uav_id, cost in (("uav-1", 1.0), ("uav-2", 3.0))]
        collab.schedule(fleet(1.0), routes, (), 1.0)
        owner = collab.scheduler.active_attempt(task_id="frontier-workshop")
        self.assertEqual(owner.proposal.key.uav, "uav-2")
        self.assertEqual(events(collab, "start_not_acknowledged")[0]["uavs"], ["uav-1", "uav-3"])
        self.assertEqual(len(events(collab, "signal_sent")), 1)

    def test_wrong_acknowledgements_are_refused(self):
        collab = make_collaboration(started=False)
        collab.send_signal(Signal.START, 0.05)
        cases = {"run other-run": Ack("other-run", f"{RUN}/start", "uav-1", at(0.1)),
                 "unknown command": Ack(RUN, f"{RUN}/abort", "uav-1", at(0.1)),
                 "not in this run": Ack(RUN, f"{RUN}/start", "uav-9", at(0.1)),
                 "run clock": Ack(RUN, f"{RUN}/start", "uav-1", Stamp(0.1, "other-clock"))}
        for expected, ack in cases.items():
            with self.subTest(expected):
                self.assertIn(expected, collab.receive_ack(ack, 0.1))
        for stamp in (at(0.0), at(0.2)):
            ack = Ack(RUN, f"{RUN}/start", "uav-1", stamp)
            self.assertIn("outside command send and receipt", collab.receive_ack(ack, 0.1))
        message = Message(MessageKind.CONTROL, "uav-2", 1, Ack(RUN, f"{RUN}/start", "uav-1", at(0.1)))
        collab.send(message, 0.1)
        self.assertEqual(collab.deliver(0.2), ["refused: acknowledgement is for another UAV"])
        self.assertEqual(collab.commands[Signal.START].acks, {})

    def test_abort_stops_work_and_blocks_new_dispatch(self):
        collab, executor, attempt = running_verification()
        collab.scheduler.add_task(frontier_task(), 0.0)
        self.assertEqual(collab.send_signal(Signal.ABORT, 7.0, "operator stop"), "sent")
        self.assertEqual(collab.send_signal(Signal.ABORT, 7.1), "ignored: already sent")
        cancels = events(collab, "cancellation_requested")
        self.assertEqual([(c["attempt"], c["retry"]) for c in cancels], [(attempt, False)])
        self.assertIn("motors are not disabled", events(collab, "dispatch_stopped")[0]["note"])
        routes = [route("frontier-workshop", uav_id, 1.0, 7.5) for uav_id in FLEET]
        self.assertEqual(collab.schedule(fleet(7.5), routes, (), 7.5), [])
        collab.receive_sighting(sighting("obs-7", "uav-3", 7.0, candidate="target-2"), 7.5)
        self.assertNotIn("verify-target-2", collab.scheduler.tasks)
        abort_index = collab.scheduler.events.index(events(collab, "signal_sent")[-1])
        self.assertFalse(any(e["event"] == "assignment_proposed"
                             for e in collab.scheduler.events[abort_index:]))
        self.assertIn("in progress", collab.send_signal(Signal.COMPLETE, 7.6))

    def test_abort_closes_once_all_acknowledge_and_work_is_quiet(self):
        collab, executor, attempt = running_verification()
        collab.send_signal(Signal.ABORT, 7.0)
        acknowledge(collab, Signal.ABORT, FLEET, 7.2)
        self.assertEqual(collab.check_closeout(7.3), "waiting")
        executor.send(attempt, ReportKind.CANCELLED, 7.5, quiescent=True)
        self.assertEqual(collab.check_closeout(7.6), "closed")
        self.assertEqual(collab.mission.status, MissionStatus.ABORTED)
        self.assertEqual(collab.candidates["target-1"].status, "unresolved")
        self.assertEqual(len(events(collab, "mission_closed")), 1)
        self.assertEqual(acknowledge(collab, Signal.ABORT, ["uav-1"], 8.0), ["ignored: duplicate"])
        self.assertEqual(collab.check_closeout(9.0), "closed")
        self.assertEqual(len(events(collab, "mission_closed")), 1)

    def test_closeout_timeout_lists_missing_acks_and_unresolved_incidents(self):
        collab, executor, attempt = offline_survey()
        collab.send_signal(Signal.ABORT, 4.0)
        self.assertEqual(events(collab, "stop_waiting_for_contact")[0]["attempt"], attempt)
        acknowledge(collab, Signal.ABORT, ["uav-2"], 4.2)
        self.assertEqual(collab.check_closeout(8.9), "waiting")
        collab.reconnect("uav-1", 9.0, attempt)
        self.assertEqual(collab.check_closeout(9.0), "timed out")
        timeout = events(collab, "closeout_timed_out")[0]
        self.assertEqual(timeout["missing_acks"], ["uav-1", "uav-3"])
        self.assertEqual(timeout["unresolved_attempts"], [f"{attempt} (reconcile)"])
        self.assertEqual(timeout["contact_lost"], ["uav-1"])
        self.assertEqual(collab.mission.status, MissionStatus.ABORTED)
        self.assertFalse(collab.fleet_closed)

    def test_late_ack_times_out_without_an_earlier_check(self):
        collab = make_collaboration()
        collab.send_signal(Signal.ABORT, 1.0)
        acknowledge(collab, Signal.ABORT, FLEET[:2], 2.0)
        acknowledge(collab, Signal.ABORT, FLEET[2:], 6.0)
        self.assertEqual(collab.check_closeout(6.0), "timed out")
        self.assertEqual(events(collab, "closeout_timed_out")[0]["missing_acks"], ["uav-3"])

    def test_late_stop_leaves_attempt_on_timeout_report(self):
        collab, executor, attempt = running_verification()
        collab.send_signal(Signal.ABORT, 7.0)
        acknowledge(collab, Signal.ABORT, FLEET, 8.0)
        self.assertEqual(executor.send(attempt, ReportKind.CANCELLED, 13.0, quiescent=True),
                         "cancelled")
        self.assertEqual(collab.check_closeout(13.0), "timed out")
        timeout = events(collab, "closeout_timed_out")[0]
        self.assertEqual(timeout["unresolved_attempts"], [f"{attempt} (cancel_requested)"])

    def test_reconnect_after_abort_stops_the_attempt_without_retry(self):
        collab, executor, attempt = offline_survey()
        collab.send_signal(Signal.ABORT, 4.0)
        results = collab.reconnect("uav-1", 5.0, attempt, [buffered_frontier(attempt, 4.5)])
        self.assertIn("could not be reconciled", results[0])
        executor.send(attempt, ReportKind.CANCELLED, 5.5, quiescent=True)
        self.assertEqual(collab.scheduler.tasks["frontier-workshop"].task.status, TaskStatus.CANCELLED)

    def test_complete_needs_the_objective_and_is_separate_from_closeout(self):
        collab, executor, attempt = running_verification()
        self.assertIn("objective is not met", collab.send_signal(Signal.COMPLETE, 7.0))
        collab.receive_second_view(second_view(attempt, Verdict.CONFIRMED), 7.5)
        executor.send(attempt, ReportKind.SUCCEEDED, 8.0, quiescent=True)
        self.assertEqual(collab.objective_met_by, "target-1")
        self.assertEqual(collab.mission.status, MissionStatus.RUNNING)
        self.assertEqual(collab.send_signal(Signal.COMPLETE, 8.5), "sent")
        self.assertEqual(collab.send_signal(Signal.COMPLETE, 8.6), "ignored: already sent")
        self.assertIn("in progress", collab.send_signal(Signal.ABORT, 8.7))
        acknowledge(collab, Signal.COMPLETE, ["uav-1", "uav-2"], 9.0)
        self.assertEqual(collab.check_closeout(9.0), "waiting")
        acknowledge(collab, Signal.COMPLETE, ["uav-3"], 9.2)
        self.assertEqual(collab.mission.status, MissionStatus.COMPLETED)
        self.assertTrue(collab.fleet_closed)


class ExampleTests(unittest.TestCase):
    """The design's example flow, checked on collaboration_example.py."""

    def test_handoff_run(self):
        mock = collaboration_example.handoff_run()
        log = mock.scheduler.events
        self.assertEqual(len([e for e in log if e["event"] == "verification_requested"]), 1)
        self.assertEqual([e["uav"] for e in log if e["event"] == "assignment_proposed"], ["uav-2"])
        self.assertEqual(mock.collab.mission.status, MissionStatus.COMPLETED)
        self.assertTrue(mock.collab.fleet_closed)
        self.assertLessEqual(mock.collab.inbox.optional_count(), mock.collab.inbox.optional_capacity)

    def test_offline_run(self):
        mock = collaboration_example.offline_run()
        log = mock.scheduler.events
        reported = next(e for e in log if e["event"] == "sighting_reported")
        self.assertEqual((reported["captured_at"], reported["received_at"]), (4.5, 6.0))
        abort = next(i for i, e in enumerate(log) if e["event"] == "signal_sent" and e["signal"] == "abort")
        self.assertFalse(any(e["event"] == "assignment_proposed" for e in log[abort:]))
        self.assertEqual(log[-1]["event"], "closeout_timed_out")
        self.assertEqual(log[-1]["missing_acks"], ["uav-3"])
        self.assertEqual(mock.collab.mission.status, MissionStatus.ABORTED)


if __name__ == "__main__":
    unittest.main()
