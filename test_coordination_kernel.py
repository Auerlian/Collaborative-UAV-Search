"""Adversarial local contract tests, not simulator or safety validation."""
import unittest
from dataclasses import replace

from coordination_kernel import (
    Authority, BooleanValue, CapabilitiesValue, Execution, Fact, FactKey, FactKind,
    GuardRule, IsTrue, MapRef, MotionLimits, Phase, Refused, Report, ReportKind, Rule,
    Truth, Update, ViewsValue, age, all_of, any_of, check_start, compose_limits,
    evaluate, lose_contact, monitor, receive_report, reduce_report, reduce_update, request_cancel,
    reserve_execution,
)
from kernel_example import MAP, RUN, fixture_store, proposal, publish, ready, report, stamp
from mission_models import AltitudeBand, Capability, EvidenceOrigin, GuardResponse, RoleKind, Stamp


class KernelTests(unittest.TestCase):
    def setUp(self):
        self.p = proposal(role=RoleKind.FINDER)
        self.empty = fixture_store((self.p,))
        self.store = ready(self.empty, self.p)

    def applied(self):
        e = report(Execution(self.p), ReportKind.ACCEPTED, 10.1, self.store)
        return report(e, ReportKind.APPLIED, 10.2, self.store)

    def completed_evidence(self, execution=None, at=11, map_ref=MAP):
        return publish(self.store, self.p.completion[0].key,
                       ViewsValue(frozenset({"view-a", "view-b"})), at,
                       self.p.key if execution is None else execution, map_ref)

    def test_three_valued_composition(self):
        self.assertEqual(all_of((Truth.UNKNOWN, Truth.UNSATISFIED)), Truth.UNSATISFIED)
        self.assertEqual(all_of((Truth.SATISFIED, Truth.UNKNOWN)), Truth.UNKNOWN)
        self.assertEqual(any_of((Truth.UNKNOWN, Truth.SATISFIED)), Truth.SATISFIED)
        self.assertEqual(any_of((Truth.UNKNOWN, Truth.UNSATISFIED)), Truth.UNKNOWN)
        self.assertEqual(any_of(()), Truth.UNSATISFIED)
        with self.assertRaises(Refused):
            replace(self.p, completion=())

    def test_missing_stale_future_and_wrong_clock_are_unknown(self):
        rule = self.p.capability_rule
        self.assertEqual(evaluate(rule, self.empty, stamp(10), MAP).value, Truth.UNKNOWN)
        for now in (stamp(16), stamp(9), Stamp(10, "other-epoch")):
            with self.subTest(now=now):
                self.assertEqual(evaluate(rule, self.store, now, MAP).value, Truth.UNKNOWN)
        self.assertEqual(evaluate(rule, self.store, stamp(15), MAP).value, Truth.SATISFIED)

    def test_capability_routine_union_catches_camera_only_worker(self):
        store = publish(self.store, self.p.capability_rule.key,
                        CapabilitiesValue(frozenset({Capability.RGB_INSPECTION})), map_ref=None)
        with self.assertRaises(Refused):
            check_start(self.p, store, stamp(10), MAP)
        weak = replace(self.p.capability_rule,
                       predicate=replace(self.p.capability_rule.predicate,
                                         required=frozenset({Capability.RGB_INSPECTION})))
        with self.assertRaises(Refused):
            replace(self.p, capability_rule=weak)

    def test_geometry_change_does_not_expire_map_independent_capabilities(self):
        changed = replace(MAP, revision=2)
        self.assertEqual(evaluate(self.p.capability_rule, self.store, stamp(10), changed).value,
                         Truth.SATISFIED)
        self.assertEqual(evaluate(self.p.route_rule, self.store, stamp(10), changed).value,
                         Truth.UNKNOWN)
        with self.assertRaises(Refused):
            check_start(self.p, self.store, stamp(10), changed)

    def test_route_must_match_attempt_and_be_explicitly_true(self):
        for value, key in ((BooleanValue(False), self.p.key),
                           (BooleanValue(True), replace(self.p.key, assignment="old"))):
            store = publish(self.store, self.p.route_rule.key, value, execution=key)
            with self.assertRaises(Refused):
                check_start(self.p, store, stamp(10), MAP)

    def test_fact_reducer_duplicate_is_noop_without_refreshing_receipt(self):
        original = self.store.journal[0]
        duplicated = reduce_update(self.store, original.update, Stamp(99, "receiver:boot-1"))
        self.assertIs(duplicated, self.store)
        self.assertEqual(duplicated.journal[0].received_at, original.received_at)

    def test_conflicting_duplicate_and_evidence_id_reuse_refused(self):
        original = self.store.journal[-1].update
        altered = replace(original, fact=replace(original.fact, value=BooleanValue(False)))
        with self.assertRaises(Refused):
            reduce_update(self.store, altered, Stamp(3, "receiver:boot-1"))
        with self.assertRaises(Refused):
            reduce_update(self.store, replace(original, sequence=2), Stamp(3, "receiver:boot-1"))

    def test_reducer_rejects_gap_wrong_authority_truth_boot_and_run(self):
        original = self.store.journal[-1].update
        new = replace(original, sequence=2, fact=replace(original.fact, id="new-evidence"))
        for bad in (replace(new, sequence=3), replace(new, producer="other"),
                    replace(new, origin=EvidenceOrigin.EVALUATION_ONLY),
                    replace(new, boot="new-boot"), replace(new, run="other-run")):
            with self.subTest(update=bad):
                with self.assertRaises(Refused):
                    reduce_update(self.store, bad, Stamp(3, "receiver:boot-1"))

    def test_receiver_clock_reset_requires_reconciliation(self):
        event = self.store.journal[-1].update
        event = replace(event, sequence=2, fact=replace(event.fact, id="new-evidence"))
        for clock in (Stamp(1, "receiver:boot-1"), Stamp(3, "receiver:boot-2")):
            with self.assertRaises(Refused):
                reduce_update(self.store, event, clock)

    def test_independent_streams_do_not_erase_other_fields(self):
        route_before = next(x for x in self.store.current if x.update.fact.key == self.p.route_rule.key)
        store = publish(self.store, self.p.capability_rule.key,
                        CapabilitiesValue(frozenset({Capability.WAYPOINT_FLIGHT})), map_ref=None)
        self.assertEqual(len(store.current), 2)
        self.assertIn(route_before, store.current)
        self.assertEqual(store.revision, self.store.revision + 1)

    def test_bad_predicate_and_payload_schema_are_rejected(self):
        with self.assertRaises(Refused):
            replace(self.p.capability_rule, predicate=IsTrue())
        with self.assertRaises(Refused):
            Fact("bad", self.p.capability_rule.key, BooleanValue(True), stamp(10))
        with self.assertRaises(Refused):
            replace(self.p.route_rule, map_dependent=False)
        with self.assertRaises(Refused):
            replace(self.p.route_rule, max_age_s=float("nan"))

    def test_limits_tighten_in_correct_directions(self):
        self.assertEqual(self.p.limits.max_speed_mps, .3)
        self.assertEqual(self.p.limits.minimum_clearance_m, .4)
        self.assertEqual(self.p.limits.altitude, AltitudeBand(.8, 1.2, "map"))
        for band in (AltitudeBand(2, 3, "map"), AltitudeBand(.8, 1.2, "odom")):
            with self.assertRaises(Refused):
                compose_limits(self.p.limits, MotionLimits(.3, band, .4))

    def test_acceptance_does_not_imply_application(self):
        e = report(Execution(self.p), ReportKind.ACCEPTED, 10.1, self.store)
        self.assertEqual(e.phase, Phase.ACCEPTED)
        self.assertIsNone(e.applied_at)
        e = report(e, ReportKind.APPLIED, 10.2, self.store)
        self.assertEqual(e.applied_at, stamp(10.2))

    def test_application_requires_acceptance_and_report_order(self):
        with self.assertRaises(Refused):
            report(Execution(self.p), ReportKind.APPLIED, 10.1, self.store)
        gap = Report(self.p.key, 2, ReportKind.ACCEPTED, stamp(10.1))
        with self.assertRaises(Refused):
            reduce_report(Execution(self.p), gap, self.store, stamp(10.1), MAP)

    def test_application_rechecks_freshness_and_map(self):
        e = report(Execution(self.p), ReportKind.ACCEPTED, 10.1, self.store)
        with self.assertRaises(Refused):
            report(e, ReportKind.APPLIED, 16, self.store)
        event = Report(self.p.key, 2, ReportKind.APPLIED, stamp(10.2))
        with self.assertRaises(Refused):
            reduce_report(e, event, self.store, stamp(10.2), replace(MAP, revision=2))

    def test_mock_executor_rejects_unknown_routine_and_weakened_hard_limits(self):
        bad_routine = replace(self.p, routine=replace(self.p.routine, version=2))
        bad_limits = replace(self.p, limits=replace(self.p.limits, max_speed_mps=5))
        for p in (bad_routine, bad_limits):
            with self.assertRaises(Refused):
                report(Execution(p), ReportKind.ACCEPTED, 10.1, self.store)
            rejected = report(Execution(p), ReportKind.REJECTED, 10.1, self.store, quiescent=True)
            self.assertEqual(rejected.phase, Phase.REJECTED)

    def test_conflicting_executor_duplicate_is_refused(self):
        e = self.applied()
        altered = replace(e.reports[-1], kind=ReportKind.FAILED, quiescent=True)
        with self.assertRaises(Refused):
            reduce_report(e, altered, self.store, stamp(10.3), MAP)

    def test_proposed_slots_are_exclusive_for_both_task_and_uav(self):
        ledger = reserve_execution((), self.p)
        for other in (replace(self.p, key=replace(self.p.key, assignment="other")),
                      proposal("uav-2", "task-1", "other", RoleKind.FINDER),
                      proposal("uav-1", "task-2", "other", RoleKind.FINDER)):
            with self.assertRaises(Refused):
                reserve_execution(ledger, other)

    def test_cancellation_requires_quiescence_before_role_switch(self):
        e = request_cancel(self.applied())
        new = proposal("uav-1", "new-task", "new-attempt")
        with self.assertRaises(Refused):
            reserve_execution((e,), new)
        with self.assertRaises(Refused):
            report(e, ReportKind.CANCELLED, 10.3, self.store)
        e = report(e, ReportKind.CANCELLED, 10.3, self.store, quiescent=True)
        self.assertEqual(len(reserve_execution((e,), new)), 2)

    def test_late_acceptance_and_application_do_not_clear_cancellation(self):
        e = request_cancel(Execution(self.p))
        e = report(e, ReportKind.ACCEPTED, 10.1, self.store)
        e = report(e, ReportKind.APPLIED, 10.2, self.store)
        self.assertEqual(e.phase, Phase.CANCEL_REQUESTED)
        self.assertIsNotNone(e.applied_at)

    def test_complete_views_produce_correlated_proof(self):
        e = report(self.applied(), ReportKind.SUCCEEDED, 11.1,
                   self.completed_evidence(), quiescent=True)
        self.assertEqual(e.phase, Phase.SUCCEEDED)
        self.assertEqual(e.proof[0].evidence[0].fact.execution, self.p.key)
        self.assertEqual(e.proof[0].rule, self.p.completion[0])

    def test_wrong_attempt_map_and_preapplication_evidence_cannot_complete(self):
        stores = (self.completed_evidence(execution=replace(self.p.key, assignment="old-attempt")),
                  self.completed_evidence(map_ref=replace(MAP, revision=2)),
                  self.completed_evidence(at=10.1), self.completed_evidence(at=12))
        for store in stores:
            with self.assertRaises(Refused):
                report(self.applied(), ReportKind.SUCCEEDED, 11.1, store, quiescent=True)

    def test_missing_and_partial_views_do_not_complete(self):
        partial = publish(self.store, self.p.completion[0].key,
                          ViewsValue(frozenset({"view-a"})), 11, self.p.key)
        for store in (self.store, partial):
            with self.assertRaises(Refused):
                report(self.applied(), ReportKind.SUCCEEDED, 11.1, store, quiescent=True)

    def test_refused_success_receipt_allows_following_cancellation(self):
        execution = self.applied()
        success = Report(self.p.key, 3, ReportKind.SUCCEEDED, stamp(11), True)
        received, refusal = receive_report(execution, success, self.store, stamp(11), MAP)
        self.assertIn("Completion proof", refusal)
        self.assertEqual(received.phase, Phase.APPLIED)
        self.assertEqual(received.reports[-1], success)
        self.assertEqual(receive_report(received, success, self.store, stamp(11), MAP),
                         (received, None))
        with self.assertRaises(Refused):
            reserve_execution((received,), proposal(received.proposal.key.uav, "next", "next"))

        stopped = Report(self.p.key, 4, ReportKind.CANCELLED, stamp(12), True)
        cancelled, refusal = receive_report(request_cancel(received), stopped, self.store,
                                            stamp(12), MAP)
        self.assertIsNone(refusal)
        self.assertEqual(cancelled.phase, Phase.CANCELLED)

    def test_success_cancel_race_needs_valid_proof_and_quiescence(self):
        e = request_cancel(self.applied())
        with self.assertRaises(Refused):
            report(e, ReportKind.SUCCEEDED, 11.1, self.completed_evidence())
        e = report(e, ReportKind.SUCCEEDED, 11.1, self.completed_evidence(), quiescent=True)
        self.assertEqual(e.phase, Phase.SUCCEEDED)

    def test_old_policy_and_executor_boot_reports_cannot_change_state(self):
        e = self.applied()
        for key in (replace(self.p.key, policy_version=2),
                    replace(self.p.key, executor_boot="restarted"),
                    replace(self.p.key, coordinator_epoch="old")):
            event = Report(key, 3, ReportKind.SUCCEEDED, stamp(11.1), True)
            with self.assertRaises(Refused):
                reduce_report(e, event, self.completed_evidence(), stamp(11.1), MAP)

    def test_duplicate_terminal_report_is_idempotent_and_new_report_cannot_resurrect(self):
        store = self.completed_evidence()
        e = report(self.applied(), ReportKind.SUCCEEDED, 11.1, store, quiescent=True)
        self.assertIs(reduce_report(e, e.reports[-1], store, stamp(12), MAP), e)
        event = Report(self.p.key, 4, ReportKind.APPLIED, stamp(12))
        with self.assertRaises(Refused):
            reduce_report(e, event, store, stamp(12), MAP)

    def test_contact_loss_does_not_fail_or_free_worker_and_late_ack_needs_reconcile(self):
        e = lose_contact(self.applied())
        self.assertEqual(e.phase, Phase.RECONCILE)
        with self.assertRaises(Refused):
            reserve_execution((e,), proposal("uav-1", "new-task", "retry"))
        with self.assertRaises(Refused):
            report(e, ReportKind.SUCCEEDED, 11.1, self.completed_evidence(), quiescent=True)

    def test_expiry_and_clock_jump_request_transition_without_declaring_failure(self):
        for now in (stamp(20), stamp(9), Stamp(11, "new-simulation-epoch")):
            decision = monitor(self.p, self.store, now, MAP)
            self.assertIn(GuardResponse.REQUEST_SAFE_TRANSITION, decision.responses)
            self.assertEqual(decision.failure, Truth.UNSATISFIED)
        self.assertIsNone(age(Stamp(2, "b"), Stamp(1, "a")))

    def test_guard_unknown_and_false_use_explicit_responses(self):
        key = FactKey(FactKind.ENTRY_ALLOWED, "room-1")
        rule = Rule("entry", key, IsTrue(), 5, True)
        p = replace(self.p, guards=(GuardRule(rule, GuardResponse.REQUEST_REPLAN,
                                            GuardResponse.REQUEST_SAFE_TRANSITION),))
        store = replace(self.store, authorities=self.store.authorities +
                        (Authority(key, "mock-executor", "producer-boot-1", "entry"),))
        self.assertIn(GuardResponse.REQUEST_SAFE_TRANSITION, monitor(p, store, stamp(11), MAP).responses)
        store = publish(store, key, BooleanValue(False))
        self.assertIn(GuardResponse.REQUEST_REPLAN, monitor(p, store, stamp(11), MAP).responses)

    def test_failure_unknown_is_not_physical_failure_true_blocks_completion(self):
        key = FactKey(FactKind.ATTEMPT_FAILED, self.p.key.task)
        p = replace(self.p, failures=(Rule("failed", key, IsTrue(), 5, True),))
        store = replace(self.store, authorities=self.store.authorities +
                        (Authority(key, "mock-executor", "producer-boot-1", "failure"),))
        self.assertEqual(monitor(p, store, stamp(11), MAP).failure, Truth.UNKNOWN)
        stale_attempt = publish(store, key, BooleanValue(True),
                                execution=replace(self.p.key, assignment="old"))
        self.assertEqual(monitor(p, stale_attempt, stamp(11), MAP).failure, Truth.UNKNOWN)
        store = publish(store, key, BooleanValue(True), execution=self.p.key)
        decision = monitor(p, store, stamp(11), MAP)
        self.assertEqual(decision.failure, Truth.SATISFIED)
        self.assertIn(GuardResponse.FAIL_TASK, decision.responses)
        with self.assertRaises(Refused):
            check_start(p, store, stamp(11), MAP)


if __name__ == "__main__":
    unittest.main()
