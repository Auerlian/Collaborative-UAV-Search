"""Checks for task assignment, grouped by requirement. Every input is a mock."""
import itertools
import unittest
from dataclasses import replace

from coordination_kernel import (
    BooleanValue, FactKind, MapRef, MotionLimits, Phase, Report, ReportKind, ViewsValue,
)
from mission_models import (
    AltitudeBand, Capability, CheckKind, Condition, ConstraintKind, ExecutionState, Goal,
    Guard, GuardResponse, HealthStatus, OperatingConstraint, Point3, PoseEstimate, Provenance, Stamp, Task, TaskKind,
    TaskStatus, UAV,
)
from task_assignment import (
    LAB_ROUTINES, AssignmentError, Candidate, RouteResult, TaskScheduler, pick_pairs,
    rank_assignments,
)

RUN = "test-run"
CLOCK = f"simulation:{RUN}"
INSPECTION = frozenset({Capability.WAYPOINT_FLIGHT, Capability.RGB_INSPECTION,
                        Capability.TARGET_DETECTION})
MAP = MapRef("test-map", 1, "map")
LIMITS = MotionLimits(0.6, AltitudeBand(0.5, 1.5, "map"), 0.4)  # Mock limits.
PLANNER = "mock-route-planner"
EVIDENCE = {FactKind.VIEWS_DONE: "mock-search", FactKind.TARGET_VERIFIED: "mock-perception",
            FactKind.FRONTIER_DONE: "mock-mapping"}


def at(seconds):
    return Stamp(seconds, CLOCK)


def search_task(task_id="search-a", room="room-a", priority=1, revision=1, max_attempts=2,
                kind=TaskKind.SEARCH_ROOM):
    views = (f"{room}-view",)
    return Task(
        id=task_id, kind=kind, goal=Goal(region_id=room, viewpoint_ids=views),
        priority=priority, required_capabilities=INSPECTION, preconditions=(),
        ongoing_guards=(),
        completion_criteria=(Condition(f"{task_id}-views", CheckKind.VIEWPOINTS_INSPECTED,
                                       task_id, required_ids=views),),
        created=Provenance("mock-search-planner", at(0), revision), max_attempts=max_attempts,
    )


def new_scheduler():
    return TaskScheduler(RUN, MAP, LAB_ROUTINES, LIMITS, PLANNER, EVIDENCE)


def send(scheduler, attempt_id, kind, seconds, quiescent=False, sequence=None, **key_changes):
    """Mock executor: build the next report for an attempt and pass it to the scheduler."""
    execution = scheduler.ledger[scheduler.find_attempt(attempt_id)]
    key = replace(execution.proposal.key, **key_changes)
    if sequence is None:
        sequence = len(execution.reports) + 1
    return scheduler.receive_report(Report(key, sequence, kind, at(seconds), quiescent), seconds)


def uav(uav_id, seen=10.0, capabilities=INSPECTION, health=HealthStatus.OPERATIONAL,
        frame="map"):
    pose = PoseEstimate(Point3(0.0, 0.0, 1.0), (0.0, 0.0, 0.0, 1.0), frame,
                        Provenance("mock-localiser", at(seen), 1))
    return UAV(uav_id, frozenset(capabilities), health, ExecutionState.IDLE,
               Provenance(f"mock-{uav_id}-status", at(seen), 1), pose_estimate=pose)


def route(task_id, uav_id, cost=2.0, valid=True, computed=10.0, map_ref=MAP, regions=()):
    return RouteResult(task_id, uav_id, valid, cost if valid else None, map_ref, at(computed),
                       PLANNER, regions, "" if valid else "doorway closed")


def all_routes(task_ids, uav_ids, cost=2.0):
    return [route(t, u, cost) for t in task_ids for u in uav_ids]


class TaskQueueTests(unittest.TestCase):
    """TASK-R1: one entry per stable task ID."""

    def test_repeated_candidate_does_not_duplicate_the_task(self):
        scheduler = new_scheduler()
        task = search_task()
        self.assertEqual(scheduler.add_task(task, 0), "created")
        self.assertEqual(scheduler.add_task(task, 1), "ignored: duplicate")
        self.assertEqual(list(scheduler.tasks), ["search-a"])
        stored = scheduler.tasks["search-a"].task
        self.assertEqual(stored.goal, task.goal)
        self.assertEqual(stored.priority, 1)
        self.assertEqual(stored.completion_criteria, task.completion_criteria)
        self.assertEqual(stored.status, TaskStatus.PENDING)

    def test_newer_revision_updates_and_older_is_ignored(self):
        scheduler = new_scheduler()
        scheduler.add_task(search_task(priority=3), 0)
        self.assertEqual(scheduler.add_task(search_task(priority=0, revision=2), 1), "updated")
        self.assertEqual(scheduler.tasks["search-a"].task.priority, 0)
        result = scheduler.add_task(search_task(priority=5, revision=1), 2)
        self.assertTrue(result.startswith("ignored: older revision"))
        self.assertEqual(scheduler.tasks["search-a"].task.priority, 0)

    def test_reused_revision_with_new_content_is_refused(self):
        scheduler = new_scheduler()
        scheduler.add_task(search_task(priority=3), 0)
        with self.assertRaises(AssignmentError):
            scheduler.add_task(search_task(priority=1), 1)

    def test_finished_task_is_not_reopened(self):
        scheduler = new_scheduler()
        scheduler.add_task(search_task(), 0)
        entry = scheduler.tasks["search-a"]
        entry.task = replace(entry.task, status=TaskStatus.COMPLETED)
        result = scheduler.add_task(search_task(revision=2), 1)
        self.assertEqual(result, "ignored: task is already completed")


class RankingTests(unittest.TestCase):
    """TASK-R3: priority, then supplied travel cost, then stable IDs."""

    def test_priority_then_cost_then_ids(self):
        pairs = [Candidate("b", "uav-2", 1, 4.0), Candidate("a", "uav-3", 1, 4.0),
                 Candidate("c", "uav-1", 0, 9.0), Candidate("a", "uav-1", 1, 2.0)]
        ranked = rank_assignments(pairs)
        self.assertEqual([(c.task_id, c.uav_id) for c in ranked],
                         [("c", "uav-1"), ("a", "uav-1"), ("a", "uav-3"), ("b", "uav-2")])

    def test_ties_give_the_same_result_for_every_input_order(self):
        pairs = [Candidate("a", "uav-1", 1, 3.0), Candidate("a", "uav-2", 1, 3.0),
                 Candidate("b", "uav-1", 1, 3.0), Candidate("b", "uav-2", 1, 3.0)]
        results = {tuple(pick_pairs(rank_assignments(order)))
                   for order in itertools.permutations(pairs)}
        self.assertEqual(len(results), 1)
        chosen = results.pop()
        self.assertEqual([(c.task_id, c.uav_id) for c in chosen],
                         [("a", "uav-1"), ("b", "uav-2")])

    def test_one_choice_cannot_claim_the_same_task_or_uav_twice(self):
        pairs = [Candidate("a", "uav-1", 0, 1.0), Candidate("a", "uav-2", 0, 2.0),
                 Candidate("b", "uav-1", 0, 1.5), Candidate("b", "uav-3", 0, 5.0)]
        chosen = pick_pairs(rank_assignments(pairs))
        self.assertEqual([(c.task_id, c.uav_id) for c in chosen],
                         [("a", "uav-1"), ("b", "uav-3")])



class EligibilityTests(unittest.TestCase):
    """TASK-R2: capability, availability, route, fresh facts and restrictions."""

    def reasons(self, uavs, routes, constraints=(), now=10.0, task=None):
        scheduler = new_scheduler()
        scheduler.add_task(task or search_task(), 0)
        self.assertEqual(scheduler.schedule(uavs, routes, constraints, now), [])
        event = scheduler.events[-1]
        self.assertEqual(event["event"], "task_deferred")
        return event["uavs"] or event["reason"]

    def test_missing_capability_is_excluded(self):
        camera_less = uav("uav-1", capabilities={Capability.WAYPOINT_FLIGHT})
        reasons = self.reasons([camera_less], [route("search-a", "uav-1")])
        self.assertEqual(reasons["uav-1"], "missing capability: rgb_inspection, target_detection")

    def test_uav_must_report_idle_with_no_active_assignment(self):
        idle = uav("uav-1")
        cases = (
            (replace(idle, active_assignment_id="another-job"), "active assignment another-job"),
            (replace(idle, execution_state=ExecutionState.TRAVELLING), "execution state is travelling"),
            (replace(idle, execution_state=ExecutionState.UNKNOWN), "execution state is unknown"),
        )
        for status, expected in cases:
            with self.subTest(expected=expected):
                reasons = self.reasons([status], [route("search-a", idle.id)])
                self.assertIn(expected, reasons[idle.id])

    def test_blocked_and_unknown_routes_are_excluded(self):
        routes = [route("search-a", "uav-1", valid=False), route("search-a", "uav-2", valid=None)]
        reasons = self.reasons([uav("uav-1"), uav("uav-2"), uav("uav-3")], routes)
        self.assertEqual(reasons["uav-1"], "route blocked: doorway closed")
        self.assertTrue(reasons["uav-2"].startswith("route unknown"))
        self.assertEqual(reasons["uav-3"], "no route result")

    def test_route_for_an_old_map_or_too_old_is_excluded(self):
        old_map = MapRef("test-map", 2, "map")
        routes = [route("search-a", "uav-1", map_ref=old_map), route("search-a", "uav-2", computed=0)]
        reasons = self.reasons([uav("uav-1"), uav("uav-2")], routes, now=10.5)
        self.assertEqual(reasons["uav-1"], "route is for map revision 2, current is 1")
        self.assertIn("stale", reasons["uav-2"])

    def test_stale_or_unknown_pose_and_health_are_excluded(self):
        no_pose = replace(uav("uav-2"), pose_estimate=None)
        uavs = [uav("uav-1", seen=7.0), no_pose, uav("uav-3", health=HealthStatus.UNKNOWN),
                uav("uav-4", frame="drone_4/odom")]
        reasons = self.reasons(uavs, all_routes(["search-a"], ["uav-1", "uav-2", "uav-3", "uav-4"]))
        self.assertEqual(reasons["uav-1"], "pose is stale (3.0 s old, limit 1.0 s)")
        self.assertEqual(reasons["uav-2"], "pose unknown")
        self.assertEqual(reasons["uav-3"], "health is unknown")
        self.assertEqual(reasons["uav-4"], "pose is in frame drone_4/odom, not map")

    def test_pose_from_another_clock_is_unknown(self):
        other = replace(uav("uav-1"), pose_estimate=replace(
            uav("uav-1").pose_estimate,
            provenance=Provenance("mock-localiser", Stamp(10.0, "other-clock"), 1)))
        reasons = self.reasons([other], [route("search-a", "uav-1")])
        self.assertEqual(reasons["uav-1"], "pose time cannot be compared with the scheduler clock")

    def test_active_keep_out_on_goal_or_route_is_excluded(self):
        keep_out = OperatingConstraint("keep-out-1", ConstraintKind.KEEP_OUT,
                                       Provenance("mock-risk", at(5), 1), at(5),
                                       region_id="corridor")
        routes = [route("search-a", "uav-1", regions=("corridor", "room-a")),
                  route("search-a", "uav-2", regions=("hall", "room-a"))]
        scheduler = new_scheduler()
        scheduler.add_task(search_task(), 0)
        attempts = scheduler.schedule([uav("uav-1"), uav("uav-2")], routes, [keep_out], 10.0)
        self.assertEqual(attempts, ["search-a/attempt-1"])
        decision = next(e for e in scheduler.events if e["event"] == "allocation_decision")
        self.assertEqual(decision["uav"], "uav-2")
        self.assertEqual(decision["not_eligible"]["uav-1"], "keep-out keep-out-1 covers corridor")
        ended = replace(keep_out, valid_until=at(8))
        scheduler = new_scheduler()
        scheduler.add_task(search_task(), 0)
        self.assertEqual(scheduler.schedule([uav("uav-1")], routes[:1], [ended], 10.0),
                         ["search-a/attempt-1"])

    def test_unchecked_precondition_defers_with_a_reason(self):
        task = replace(search_task(), preconditions=(
            Condition("room-a-open", CheckKind.ROOM_ACCESSIBLE, "room-a"),))
        reason = self.reasons([uav("uav-1")], [route("search-a", "uav-1")], task=task)
        self.assertEqual(reason, "cannot check precondition room-a-open (room_accessible) here")

    def test_unchecked_task_requirements_defer_with_a_reason(self):
        basic = search_task()
        confirmed = Condition("confirm-target", CheckKind.TARGET_VERIFIED, basic.id)
        cases = (
            (replace(basic, completion_criteria=basic.completion_criteria + (confirmed,)),
             "cannot check completion criterion confirm-target"),
            (replace(basic, ongoing_guards=(Guard(
                Condition("stay-fresh", CheckKind.POSE_FRESH, "uav-1", threshold=0.1),
                GuardResponse.REQUEST_SAFE_TRANSITION),)), "cannot monitor ongoing guard stay-fresh"),
            (replace(basic, failure_conditions=(confirmed,)), "cannot check failure condition confirm-target"),
        )
        for task, expected in cases:
            with self.subTest(expected=expected):
                reason = self.reasons([uav("uav-1")], [route(basic.id, "uav-1")], task=task)
                self.assertIn(expected, reason)

    def test_task_without_a_supplied_routine_is_deferred(self):
        task = replace(search_task(), kind=TaskKind.IDENTIFY_ROOM)
        reason = self.reasons([uav("uav-1")], [route("search-a", "uav-1")], task=task)
        self.assertEqual(reason, "no supplied routine for identify_room")


class OwnershipTests(unittest.TestCase):
    """TASK-R3, TASK-R4: one decision per pair, logged, with one owner each."""

    def test_two_tasks_three_uavs_each_task_once(self):
        scheduler = new_scheduler()
        scheduler.add_task(search_task("search-a", "room-a"), 0)
        scheduler.add_task(search_task("search-b", "room-b", priority=0), 0)
        uavs = [uav("uav-1", capabilities={Capability.WAYPOINT_FLIGHT}), uav("uav-2"), uav("uav-3")]
        routes = [route("search-a", "uav-2", 3.0), route("search-a", "uav-3", 1.0),
                  route("search-b", "uav-2", 1.0), route("search-b", "uav-3", 1.0),
                  route("search-a", "uav-1", 0.5), route("search-b", "uav-1", 0.5)]
        attempts = scheduler.schedule(uavs, routes, (), 10.0)
        self.assertEqual(attempts, ["search-b/attempt-1", "search-a/attempt-1"])
        owners = {e.proposal.key.task: e.proposal.key.uav for e in scheduler.ledger}
        self.assertEqual(owners, {"search-b": "uav-2", "search-a": "uav-3"})
        decision = [e for e in scheduler.events if e["event"] == "allocation_decision"][0]
        self.assertEqual(decision["priority"], 0)
        self.assertEqual(decision["other_eligible"], [("uav-3", 1.0)])
        self.assertIn("missing capability", decision["not_eligible"]["uav-1"])
        self.assertEqual(scheduler.tasks["search-a"].task.status, TaskStatus.ASSIGNED)

    def test_second_schedule_does_not_claim_an_owned_task_or_uav(self):
        scheduler = new_scheduler()
        scheduler.add_task(search_task("search-a"), 0)
        uavs = [uav("uav-1"), uav("uav-2")]
        scheduler.schedule(uavs, all_routes(["search-a"], ["uav-1", "uav-2"]), (), 10.0)
        scheduler.add_task(search_task("search-b", "room-b"), 10.2)
        routes = all_routes(["search-a", "search-b"], ["uav-1", "uav-2"])
        attempts = scheduler.schedule(uavs, routes, (), 10.5)
        self.assertEqual(attempts, ["search-b/attempt-1"])
        self.assertEqual(scheduler.ledger[1].proposal.key.uav, "uav-2")
        self.assertEqual(len(scheduler.ledger), 2)

    def test_same_tie_gives_the_same_owners_every_run(self):
        results = set()
        for order in itertools.permutations(["uav-1", "uav-2", "uav-3"]):
            scheduler = new_scheduler()
            for task_id in ("search-b", "search-a"):
                scheduler.add_task(search_task(task_id), 0)
            routes = all_routes(["search-a", "search-b"], list(order))
            scheduler.schedule([uav(u) for u in order], routes, (), 10.0)
            results.add(tuple((e.proposal.key.task, e.proposal.key.uav) for e in scheduler.ledger))
        self.assertEqual(results, {(("search-a", "uav-1"), ("search-b", "uav-2"))})

    def test_proposed_attempt_is_held_by_the_kernel(self):
        scheduler = new_scheduler()
        scheduler.add_task(search_task(), 0)
        scheduler.schedule([uav("uav-1")], [route("search-a", "uav-1")], (), 10.0)
        execution = scheduler.ledger[0]
        self.assertEqual(execution.phase, Phase.PROPOSED)
        self.assertEqual(execution.proposal.routine.id, "room-inspection")
        self.assertIs(scheduler.active_attempt(uav_id="uav-1"), execution)
        updated = scheduler.add_task(search_task(revision=2, priority=0), 10.1)
        self.assertTrue(updated.startswith("ignored: unresolved attempt search-a/attempt-1"))



class FeedbackTests(unittest.TestCase):
    """TASK-R5, TASK-R6: correlated reports and task-specific completion evidence."""

    def start(self, task=None):
        scheduler = new_scheduler()
        scheduler.add_task(task or search_task(), 0)
        attempt = scheduler.schedule([uav("uav-1")], [route("search-a", "uav-1")], (), 10.0)[0]
        return scheduler, attempt

    def phase(self, scheduler, attempt):
        return scheduler.ledger[scheduler.find_attempt(attempt)].phase

    def status(self, scheduler):
        return scheduler.tasks["search-a"].task.status

    def test_states_stay_distinct_until_evidence_completes_the_task(self):
        scheduler, attempt = self.start()
        self.assertEqual(self.phase(scheduler, attempt), Phase.PROPOSED)
        self.assertEqual(send(scheduler, attempt, ReportKind.ACCEPTED, 10.1), "accepted")
        self.assertEqual(self.status(scheduler), TaskStatus.ASSIGNED)
        self.assertEqual(send(scheduler, attempt, ReportKind.APPLIED, 10.2), "applied")
        self.assertEqual(self.status(scheduler), TaskStatus.RUNNING)
        result = scheduler.record_evidence(attempt, FactKind.VIEWS_DONE,
                                           ViewsValue(frozenset({"room-a-view"})),
                                           "mock-search", 12.0, 12.0)
        self.assertEqual(result, "recorded")
        self.assertEqual(send(scheduler, attempt, ReportKind.SUCCEEDED, 12.5, True), "succeeded")
        self.assertEqual(self.status(scheduler), TaskStatus.COMPLETED)
        self.assertIsNone(scheduler.active_attempt(uav_id="uav-1"))

    def test_wrong_run_boot_or_policy_cannot_change_the_attempt(self):
        scheduler, attempt = self.start()
        for change in ({"run": "old-run"}, {"executor_boot": "rebooted"}, {"policy_version": 2}):
            with self.subTest(change=change):
                result = send(scheduler, attempt, ReportKind.ACCEPTED, 10.1, **change)
                self.assertTrue(result.startswith("refused"))
                self.assertEqual(self.phase(scheduler, attempt), Phase.PROPOSED)
        result = send(scheduler, attempt, ReportKind.ACCEPTED, 10.1, assignment="search-a/attempt-9")
        self.assertEqual(result, "refused: unknown attempt")

    def test_duplicate_report_has_one_effect_and_conflicting_copy_is_refused(self):
        scheduler, attempt = self.start()
        send(scheduler, attempt, ReportKind.ACCEPTED, 10.1)
        self.assertEqual(send(scheduler, attempt, ReportKind.ACCEPTED, 10.1, sequence=1),
                         "ignored: duplicate")
        self.assertTrue(send(scheduler, attempt, ReportKind.REJECTED, 10.1, True,
                             sequence=1).startswith("refused"))
        accepted = [e for e in scheduler.events if e["event"] == "assignment_accepted"]
        self.assertEqual(len(accepted), 1)
        self.assertEqual(len(scheduler.ledger[0].reports), 1)

    def test_declared_viewpoints_are_required_as_well_as_the_goal_view(self):
        task = search_task()
        extra_view = Condition("check-back", CheckKind.VIEWPOINTS_INSPECTED,
                               task.id, required_ids=("back-view",))
        task = replace(task, completion_criteria=task.completion_criteria + (extra_view,))
        scheduler, attempt = self.start(task)
        send(scheduler, attempt, ReportKind.ACCEPTED, 10.1)
        send(scheduler, attempt, ReportKind.APPLIED, 10.2)
        scheduler.record_evidence(attempt, FactKind.VIEWS_DONE, ViewsValue(frozenset({"room-a-view"})),
                                  "mock-search", 12.0, 12.0)
        self.assertIn("Completion proof", send(scheduler, attempt, ReportKind.SUCCEEDED, 12.5, True))

    def test_reaching_the_view_does_not_verify_a_target(self):
        scheduler, attempt = self.start(search_task(kind=TaskKind.VERIFY_TARGET))
        send(scheduler, attempt, ReportKind.ACCEPTED, 10.1)
        send(scheduler, attempt, ReportKind.APPLIED, 10.2)
        scheduler.record_evidence(attempt, FactKind.VIEWS_DONE, ViewsValue(frozenset({"room-a-view"})),
                                  "mock-search", 12.0, 12.0)
        result = send(scheduler, attempt, ReportKind.SUCCEEDED, 12.5, True)
        self.assertTrue(result.startswith("refused success: Completion proof"))
        self.assertEqual(self.phase(scheduler, attempt), Phase.CANCEL_REQUESTED)
        self.assertNotEqual(self.status(scheduler), TaskStatus.COMPLETED)
        # The refused success must not stop a later, valid stop acknowledgement.
        self.assertEqual(send(scheduler, attempt, ReportKind.CANCELLED, 13.0, True), "cancelled")

    def test_success_without_evidence_is_refused_and_owner_is_kept(self):
        scheduler, attempt = self.start()
        send(scheduler, attempt, ReportKind.ACCEPTED, 10.1)
        send(scheduler, attempt, ReportKind.APPLIED, 10.2)
        self.assertTrue(send(scheduler, attempt, ReportKind.SUCCEEDED, 12.5, True)
                        .startswith("refused success"))
        self.assertIsNotNone(scheduler.active_attempt(uav_id="uav-1"))

    def test_evidence_needs_its_producer_and_a_kind_the_task_uses(self):
        scheduler, attempt = self.start()
        views = ViewsValue(frozenset({"room-a-view"}))
        self.assertEqual(scheduler.record_evidence(attempt, FactKind.VIEWS_DONE, views,
                                                   "mock-perception", 11.0, 11.0),
                         "refused: mock-perception may not send views_done")
        self.assertEqual(scheduler.record_evidence(attempt, FactKind.TARGET_VERIFIED,
                                                   BooleanValue(True), "mock-perception", 11.0, 11.0),
                         "refused: search_room does not use target_verified")

    def test_stop_report_must_confirm_quiescence(self):
        scheduler, attempt = self.start()
        send(scheduler, attempt, ReportKind.ACCEPTED, 10.1)
        self.assertIn("quiescence", send(scheduler, attempt, ReportKind.FAILED, 10.2))
        self.assertEqual(self.phase(scheduler, attempt), Phase.ACCEPTED)



class RetryTests(unittest.TestCase):
    """TASK-R4, TASK-R7: cancel first, wait for the stop, bounded retries."""

    def setUp(self):
        self.scheduler = new_scheduler()
        self.scheduler.add_task(search_task(max_attempts=2), 0)
        self.uavs = [uav("uav-1"), uav("uav-2")]

    def schedule(self, now):
        fresh = [uav(u.id, seen=now) for u in self.uavs]
        routes = [route("search-a", u.id, cost, computed=now)
                  for u, cost in zip(fresh, (1.0, 2.0))]
        return self.scheduler.schedule(fresh, routes, (), now)

    def run_until_applied(self, now):
        attempt = self.schedule(now)[0]
        send(self.scheduler, attempt, ReportKind.ACCEPTED, now + 0.1)
        send(self.scheduler, attempt, ReportKind.APPLIED, now + 0.2)
        return attempt

    def entry(self):
        return self.scheduler.tasks["search-a"]

    def test_retry_waits_for_the_stop_acknowledgement(self):
        first = self.run_until_applied(10.0)
        self.assertEqual(self.scheduler.cancel(first, "route blocked", 11.0), "cancel requested")
        self.assertEqual(self.schedule(11.5), [])
        self.assertIn("unresolved", self.scheduler.summary()[-1])
        self.assertTrue(send(self.scheduler, first, ReportKind.CANCELLED, 12.0).startswith("refused"))
        self.assertEqual(self.schedule(12.2), [])
        self.assertEqual(send(self.scheduler, first, ReportKind.CANCELLED, 12.5, True), "cancelled")
        self.assertEqual(self.entry().task.status, TaskStatus.PENDING)
        self.assertEqual(self.schedule(13.0), ["search-a/attempt-2"])

    def test_blocked_active_route_prevents_success_and_holds_ownership(self):
        first = self.run_until_applied(10.0)
        pair = ("search-a", "uav-1")
        self.scheduler.schedule(self.uavs, [route(*pair, valid=False, computed=11.0)], (), 11.0)
        proof = ViewsValue(frozenset({"room-a-view"}))
        self.scheduler.record_evidence(first, FactKind.VIEWS_DONE, proof, "mock-search", 11.2, 11.2)
        self.assertIn("refused success", send(self.scheduler, first, ReportKind.SUCCEEDED, 11.3, True))
        self.assertEqual(self.scheduler.active_attempt(task_id=pair[0]).phase, Phase.CANCEL_REQUESTED)
        self.assertEqual(self.schedule(11.4), [])
        self.assertEqual(send(self.scheduler, first, ReportKind.CANCELLED, 11.5, True), "cancelled")
        self.assertEqual(self.schedule(12.0), ["search-a/attempt-2"])

    def test_newer_valid_route_refreshes_the_running_attempt(self):
        first = self.run_until_applied(10.0)
        pair = ("search-a", "uav-1")
        self.scheduler.schedule(self.uavs, [route(*pair, computed=19.0)], (), 19.0)
        delayed = route(*pair, valid=False, computed=18.0)
        self.scheduler.schedule(self.uavs, [delayed], (), 19.5)
        proof = ViewsValue(frozenset({"room-a-view"}))
        self.scheduler.record_evidence(first, FactKind.VIEWS_DONE, proof, "mock-search", 20.5, 20.5)
        self.assertEqual(send(self.scheduler, first, ReportKind.SUCCEEDED, 21.0, True), "succeeded")

    def test_retries_stop_at_the_configured_limit(self):
        first = self.run_until_applied(10.0)
        send(self.scheduler, first, ReportKind.FAILED, 11.0, True)
        second = self.run_until_applied(12.0)
        self.assertEqual(second, "search-a/attempt-2")
        send(self.scheduler, second, ReportKind.FAILED, 13.0, True)
        self.assertEqual(self.entry().task.status, TaskStatus.FAILED)
        self.assertTrue(self.entry().reason.startswith("exhausted"))
        self.assertEqual(self.schedule(14.0), [])
        self.assertIn("task search-a: failed, attempts 2/2, exhausted", self.scheduler.summary()[0])

    def test_old_attempt_report_cannot_change_the_new_attempt(self):
        first = self.run_until_applied(10.0)
        self.scheduler.cancel(first, "replace", 11.0)
        send(self.scheduler, first, ReportKind.CANCELLED, 11.5, True)
        second = self.run_until_applied(12.0)
        late = send(self.scheduler, first, ReportKind.SUCCEEDED, 12.5, True)
        self.assertTrue(late.startswith("refused"))
        new = self.scheduler.ledger[self.scheduler.find_attempt(second)]
        self.assertEqual(new.phase, Phase.APPLIED)
        self.assertEqual(self.entry().task.status, TaskStatus.RUNNING)

    def test_old_attempt_evidence_cannot_replace_retry_proof(self):
        first = self.run_until_applied(10.0)
        self.scheduler.cancel(first, "replace", 11.0)
        send(self.scheduler, first, ReportKind.CANCELLED, 11.5, True)
        second = self.run_until_applied(12.0)
        proof = ViewsValue(frozenset({"room-a-view"}))
        self.scheduler.record_evidence(second, FactKind.VIEWS_DONE, proof, "mock-search", 12.4, 12.4)
        late = self.scheduler.record_evidence(first, FactKind.VIEWS_DONE, proof, "mock-search", 10.8, 12.5)
        self.assertTrue(late.startswith("refused"))
        self.assertEqual(send(self.scheduler, second, ReportKind.SUCCEEDED, 12.6, True), "succeeded")

    def test_cancel_without_retry_closes_the_task(self):
        for kind in (ReportKind.CANCELLED, ReportKind.FAILED, ReportKind.REJECTED):
            with self.subTest(kind=kind):
                self.setUp()
                first = (self.schedule(10.0)[0] if kind == ReportKind.REJECTED
                         else self.run_until_applied(10.0))
                self.scheduler.cancel(first, "operator stop", 11.0, retry=False)
                self.assertEqual(send(self.scheduler, first, kind, 11.5, True), kind.value)
                self.assertEqual(self.entry().task.status, TaskStatus.CANCELLED)
                self.assertEqual(self.schedule(12.0), [])

    def test_refused_success_then_valid_stop_then_retry(self):
        first = self.run_until_applied(10.0)
        self.assertTrue(send(self.scheduler, first, ReportKind.SUCCEEDED, 11.0, True)
                        .startswith("refused success"))
        self.assertEqual(self.schedule(11.2), [])
        self.assertEqual(send(self.scheduler, first, ReportKind.CANCELLED, 11.5, True), "cancelled")
        self.assertEqual(self.schedule(12.0), ["search-a/attempt-2"])

    def test_stop_without_acknowledgement_stays_visible(self):
        first = self.run_until_applied(10.0)
        self.scheduler.cancel(first, "route blocked", 11.0)
        lines = self.scheduler.summary()
        self.assertIn("waiting for search-a/attempt-1 to confirm it stopped", lines[0])
        self.assertEqual(lines[1], "attempt search-a/attempt-1 on uav-1: cancel_requested (unresolved)")
        self.assertNotEqual(self.entry().task.status, TaskStatus.COMPLETED)



class ExampleTests(unittest.TestCase):
    """The worked example: two tasks, three UAVs, one cancel and one retry."""

    def test_retry_starts_only_after_the_cancelled_attempt_stopped(self):
        from task_assignment_example import run_example
        scheduler = run_example()
        names = [(e["event"], e.get("attempt")) for e in scheduler.events]
        stopped = names.index(("assignment_cancelled", "search-gallery/attempt-1"))
        retried = names.index(("assignment_proposed", "search-gallery/attempt-2"))
        late = names.index(("completion_refused", "search-gallery/attempt-1"))
        self.assertLess(late, stopped)
        self.assertLess(stopped, retried)
        owners = [(e.proposal.key.assignment, e.proposal.key.uav, e.phase) for e in scheduler.ledger]
        self.assertEqual(owners, [
            ("verify-target-1/attempt-1", "uav-2", Phase.SUCCEEDED),
            ("search-gallery/attempt-1", "uav-3", Phase.CANCELLED),
            ("search-gallery/attempt-2", "uav-2", Phase.SUCCEEDED)])
        self.assertEqual(len(scheduler.tasks), 2)


if __name__ == "__main__":
    unittest.main()
