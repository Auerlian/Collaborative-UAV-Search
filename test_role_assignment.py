"""Checks for role assignment, grouped by requirement. Every input is a mock."""
import unittest
from dataclasses import replace

import test_task_assignment as fx  # Shared mock helpers; imported as a module so its tests do not run twice.
from coordination_kernel import Phase, Report, ReportKind
from mission_models import (
    AltitudeBand, Capability, CheckKind, Condition, ConstraintKind, Goal, OperatingConstraint,
    Provenance, RoleKind, Task, TaskKind, TaskStatus,
)
from role_assignment import (
    LAB_BEHAVIOURS, LAB_ROLE_PROFILES, RoleAssigner, RoleError, RoleInputs, RoleRules,
    choose_roles, role_behaviour,
)
from task_assignment import LAB_ROUTINES
import role_assignment_example as example

EXPLORER, FINDER = RoleKind.EXPLORER, RoleKind.FINDER
FLEET = ("uav-1", "uav-2", "uav-3")


def inputs(free=("uav-1", "uav-2", "uav-3"), applied=None, costs=None, frontiers=2,
           backlog=0, verifications=0, busy_explorers=0):
    if costs is None:
        costs = {uav_id: 2.0 for uav_id in free}
    return RoleInputs(tuple(free), dict(applied or {}), costs, frontiers, backlog,
                      verifications, busy_explorers, frozenset(free) if frontiers else frozenset())


def roles(choices):
    return {choice.uav_id: choice.role for choice in choices}


class RoleRuleTests(unittest.TestCase):
    """ROLE-R1, ROLE-R2: fixed baseline and one dynamic rule on the same inputs."""

    def test_fixed_and_dynamic_differ_on_the_same_inputs(self):
        same = inputs(backlog=1)
        fixed = RoleRules("fixed", {"uav-1": EXPLORER, "uav-2": FINDER, "uav-3": EXPLORER})
        dynamic = RoleRules("dynamic", inspection_backlog=2)
        self.assertEqual(roles(choose_roles(fixed, same)),
                         {"uav-1": EXPLORER, "uav-2": FINDER, "uav-3": EXPLORER})
        self.assertEqual(roles(choose_roles(dynamic, same)),
                         {"uav-1": EXPLORER, "uav-2": EXPLORER, "uav-3": EXPLORER})

    def test_fixed_role_ignores_the_work_and_says_why(self):
        rules = RoleRules("fixed", {"uav-1": EXPLORER, "uav-2": FINDER})
        choices = choose_roles(rules, inputs(backlog=4, frontiers=0))
        self.assertEqual(roles(choices), {"uav-1": EXPLORER, "uav-2": FINDER, "uav-3": None})
        self.assertIn("no fixed role", choices[2].reason)

    def test_backlog_just_below_threshold_keeps_everyone_exploring(self):
        choices = choose_roles(RoleRules(inspection_backlog=2), inputs(backlog=1))
        self.assertEqual(set(roles(choices).values()), {EXPLORER})
        self.assertIn("below threshold 2", choices[0].reason)

    def test_backlog_at_threshold_makes_finders(self):
        choices = choose_roles(RoleRules(inspection_backlog=2), inputs(backlog=2))
        self.assertEqual(roles(choices), {"uav-1": FINDER, "uav-2": FINDER, "uav-3": EXPLORER})
        self.assertIn("reached threshold 2", choices[0].reason)

    def test_threshold_is_configurable(self):
        choices = choose_roles(RoleRules(inspection_backlog=1), inputs(backlog=1))
        self.assertEqual(list(roles(choices).values()).count(FINDER), 1)

    def test_verification_gets_a_finder_below_the_backlog_threshold(self):
        choices = choose_roles(RoleRules(inspection_backlog=3), inputs(backlog=1, verifications=1))
        self.assertEqual(list(roles(choices).values()).count(FINDER), 1)
        self.assertIn("verification", choices[0].reason)

    def test_cheapest_uav_becomes_finder(self):
        costs = {"uav-1": 5.0, "uav-2": 1.0, "uav-3": 3.0}
        choices = choose_roles(RoleRules(inspection_backlog=1), inputs(costs=costs, backlog=1))
        self.assertEqual(roles(choices)["uav-2"], FINDER)

    def test_uav_that_cannot_reach_finder_work_explores(self):
        choices = choose_roles(RoleRules(inspection_backlog=1),
                               inputs(costs={"uav-3": 4.0}, backlog=1))
        self.assertEqual(roles(choices), {"uav-1": EXPLORER, "uav-2": EXPLORER, "uav-3": FINDER})

    def test_bad_settings_are_refused(self):
        for settings in ({"mode": "random"}, {"inspection_backlog": 0},
                         {"inspection_backlog": True}, {"switch_penalty_s": -1.0},
                         {"reserve_explorer": "yes"}, {"mode": "fixed"},
                         {"fixed_roles": {"uav-1": RoleKind.IDENTIFIER}}):
            with self.subTest(settings=settings):
                with self.assertRaises(RoleError):
                    RoleRules(**settings)


def frontier_task(task_id="frontier-a", room="room-a", priority=3):
    return Task(
        id=task_id, kind=TaskKind.EXPLORE_FRONTIER, goal=Goal(region_id=room), priority=priority,
        required_capabilities=frozenset({Capability.WAYPOINT_FLIGHT}), preconditions=(),
        ongoing_guards=(),
        completion_criteria=(Condition(f"{task_id}-done", CheckKind.FRONTIER_DONE, task_id),),
        created=Provenance("mock-search-planner", fx.at(0), 1), max_attempts=2,
    )


def new_assigner(**settings):
    return RoleAssigner(fx.new_scheduler(), RoleRules(**settings))


def assign(assigner, now, uav_ids=FLEET):
    """One round with fresh mock statuses and a 2 s route for every task/UAV pair."""
    task_ids = sorted(assigner.scheduler.tasks)
    routes = [fx.route(t, u, computed=now) for t in task_ids for u in uav_ids]
    return assigner.assign([fx.uav(u, seen=now) for u in uav_ids], routes, (), now)


def send(assigner, attempt_id, kind, seconds, quiescent=False, **key_changes):
    """Mock executor: next report for an attempt, passed through the role assigner."""
    scheduler = assigner.scheduler
    execution = scheduler.ledger[scheduler.find_attempt(attempt_id)]
    key = replace(execution.proposal.key, **key_changes)
    report = Report(key, len(execution.reports) + 1, kind, fx.at(seconds), quiescent)
    return assigner.receive_report(report, seconds)


def events(assigner, name):
    return [e for e in assigner.scheduler.events if e["event"] == name]


def owner_of(assigner, attempt_id):
    return assigner.scheduler.ledger[assigner.scheduler.find_attempt(attempt_id)].proposal.key.uav


class TaskBoundaryTests(unittest.TestCase):
    """ROLE-R3: a UAV keeps its role until its attempt is terminal or confirmed stopped."""

    def setUp(self):
        self.assigner = new_assigner(inspection_backlog=2)
        for room in ("a", "b", "c"):
            self.assigner.scheduler.add_task(frontier_task(f"frontier-{room}", f"room-{room}"), 10.0)
        self.first = assign(self.assigner, 10.0)
        for room in ("d", "e"):
            self.assigner.scheduler.add_task(fx.search_task(f"search-{room}", f"room-{room}"), 10.5)

    def test_active_attempts_are_not_replaced(self):
        self.assertEqual(len(self.first), 3)
        send(self.assigner, "frontier-a/attempt-1", ReportKind.ACCEPTED, 10.6)
        send(self.assigner, "frontier-a/attempt-1", ReportKind.APPLIED, 10.7)
        self.assertEqual(assign(self.assigner, 11.0), [])
        held = events(self.assigner, "role_held")
        self.assertEqual({e["uav"] for e in held}, set(FLEET))
        self.assertEqual(self.assigner.applied_role("uav-1"), EXPLORER)

    def test_cancel_without_confirmed_stop_still_holds_the_role(self):
        attempt = "frontier-a/attempt-1"
        uav_id = owner_of(self.assigner, attempt)
        send(self.assigner, attempt, ReportKind.ACCEPTED, 10.6)
        send(self.assigner, attempt, ReportKind.APPLIED, 10.7)
        self.assigner.scheduler.cancel(attempt, "test stop", 10.8, retry=False)
        self.assertEqual(assign(self.assigner, 11.0), [])
        held = [e for e in events(self.assigner, "role_held") if e["uav"] == uav_id]
        self.assertEqual(held[-1]["phase"], "cancel_requested")

        send(self.assigner, attempt, ReportKind.CANCELLED, 11.5, quiescent=True)
        new = assign(self.assigner, 12.0)
        self.assertEqual(len(new), 1)
        self.assertEqual(owner_of(self.assigner, new[0]), uav_id)
        self.assertEqual(self.assigner.requested_role(uav_id), FINDER)
        self.assertEqual(self.assigner.applied_role(uav_id), EXPLORER)


class RequestedAppliedTests(unittest.TestCase):
    """ROLE-R4: requested and applied roles stay separate."""

    def setUp(self):
        self.assigner = new_assigner(inspection_backlog=1)
        self.assigner.scheduler.add_task(frontier_task(), 10.0)
        [self.attempt] = assign(self.assigner, 10.0, ("uav-1",))

    def test_only_an_applied_report_changes_the_applied_role(self):
        self.assertEqual(self.assigner.requested_role("uav-1"), EXPLORER)
        self.assertIsNone(self.assigner.applied_role("uav-1"))
        send(self.assigner, self.attempt, ReportKind.ACCEPTED, 10.5)
        self.assertIsNone(self.assigner.applied_role("uav-1"))
        send(self.assigner, self.attempt, ReportKind.APPLIED, 10.6)
        self.assertEqual(self.assigner.applied_role("uav-1"), EXPLORER)
        self.assertIsNone(self.assigner.requested_role("uav-1"))
        [applied] = events(self.assigner, "role_applied")
        self.assertEqual((applied["previous"], applied["role"], applied["change"]),
                         (None, "explorer", True))

    def _explorer_then_finder_request(self):
        send(self.assigner, self.attempt, ReportKind.ACCEPTED, 10.5)
        send(self.assigner, self.attempt, ReportKind.APPLIED, 10.6)
        self.assigner.scheduler.cancel(self.attempt, "test stop", 10.7, retry=False)
        send(self.assigner, self.attempt, ReportKind.CANCELLED, 10.8, quiescent=True)
        self.assigner.scheduler.add_task(fx.search_task("search-a", "room-a"), 10.9)
        [finder] = assign(self.assigner, 11.0, ("uav-1",))
        self.assertEqual(self.assigner.requested_role("uav-1"), FINDER)
        return finder

    def test_rejected_request_does_not_change_the_applied_role(self):
        finder = self._explorer_then_finder_request()
        send(self.assigner, finder, ReportKind.REJECTED, 11.5, quiescent=True)
        self.assertEqual(self.assigner.applied_role("uav-1"), EXPLORER)
        self.assertIsNone(self.assigner.requested_role("uav-1"))
        [closed] = events(self.assigner, "role_request_closed")
        self.assertEqual((closed["requested"], closed["applied"]), ("finder", "explorer"))
        self.assertEqual(len(events(self.assigner, "role_applied")), 1)

    def test_refused_report_changes_nothing(self):
        finder = self._explorer_then_finder_request()
        send(self.assigner, finder, ReportKind.ACCEPTED, 11.2)
        result = send(self.assigner, finder, ReportKind.APPLIED, 11.3, policy_version=2)
        self.assertTrue(result.startswith("refused"))
        self.assertEqual(self.assigner.applied_role("uav-1"), EXPLORER)
        self.assertEqual(self.assigner.requested_role("uav-1"), FINDER)

    def test_late_application_while_stopping_is_recorded_but_still_holds(self):
        finder = self._explorer_then_finder_request()
        send(self.assigner, finder, ReportKind.ACCEPTED, 11.2)
        self.assigner.scheduler.cancel(finder, "test stop", 11.3)
        send(self.assigner, finder, ReportKind.APPLIED, 11.4)
        execution = self.assigner.scheduler.ledger[self.assigner.scheduler.find_attempt(finder)]
        self.assertEqual(execution.phase, Phase.CANCEL_REQUESTED)
        self.assertEqual(self.assigner.applied_role("uav-1"), FINDER)
        self.assertEqual(events(self.assigner, "role_applied")[-1]["phase"], "cancel_requested")
        self.assertEqual(assign(self.assigner, 12.0, ("uav-1",)), [])

    def test_unavailable_uav_gets_no_role(self):
        scheduler = self.assigner.scheduler
        scheduler.add_task(frontier_task("frontier-b", "room-b"), 10.0)
        sick = replace(fx.uav("uav-2", seen=10.5), health=fx.HealthStatus.DEGRADED)
        self.assigner.assign([sick], [fx.route("frontier-b", "uav-2", computed=10.5)], (), 10.5)
        self.assertNotIn("uav-2", [e["uav"] for e in events(self.assigner, "role_choice")])
        self.assertIn("health is degraded", events(self.assigner, "role_held")[-1]["reason"])
        self.assertEqual(scheduler.tasks["frontier-b"].task.status, TaskStatus.BLOCKED)


def attempts_by_role(assigner, attempt_ids):
    scheduler = assigner.scheduler
    found = {}
    for attempt_id in attempt_ids:
        role = scheduler.ledger[scheduler.find_attempt(attempt_id)].proposal.role
        found.setdefault(role, []).append(attempt_id)
    return found


class ExplorerReserveTests(unittest.TestCase):
    """ROLE-R5: keep exploring while a frontier is reachable; do not starve the last inspection."""

    def setUp(self):
        self.pair = ("uav-1", "uav-2")

    def add_work(self, assigner, frontier=True, rooms=("d", "e")):
        if frontier:
            assigner.scheduler.add_task(frontier_task(), 10.0)
        for room in rooms:
            assigner.scheduler.add_task(fx.search_task(f"search-{room}", f"room-{room}"), 10.0)

    def test_one_uav_keeps_exploring_while_a_frontier_is_reachable(self):
        assigner = new_assigner(inspection_backlog=2, reserve_explorer=True)
        self.add_work(assigner)
        found = attempts_by_role(assigner, assign(assigner, 10.0, self.pair))
        self.assertEqual((len(found[EXPLORER]), len(found[FINDER])), (1, 1))

    def test_reserve_keeps_the_only_uav_that_can_take_the_frontier(self):
        assigner = new_assigner(inspection_backlog=1)
        self.add_work(assigner, rooms=("d",))
        routes = [fx.route("frontier-a", "uav-1"),
                  fx.route("search-d", "uav-1", cost=1),
                  fx.route("search-d", "uav-2", cost=5)]
        attempts = assigner.assign([fx.uav(u) for u in self.pair], routes, (), 10.0)
        owners = {e.proposal.key.task: e.proposal.key.uav for e in assigner.scheduler.ledger}
        self.assertEqual(len(attempts), 2)
        self.assertEqual(owners, {"frontier-a": "uav-1", "search-d": "uav-2"})

    def test_keep_out_frontier_does_not_hold_back_last_inspection(self):
        assigner = new_assigner(inspection_backlog=2)
        self.add_work(assigner, rooms=("d",))
        routes = [fx.route("frontier-a", "uav-1"), fx.route("search-d", "uav-2")]
        keep_out = restriction("closed", ConstraintKind.KEEP_OUT, region="room-a")
        attempts = assigner.assign([fx.uav(u) for u in self.pair], routes, (keep_out,), 10.0)
        self.assertEqual(attempts, ["search-d/attempt-1"])

    def test_below_threshold_finder_only_gets_verification(self):
        assigner = new_assigner(inspection_backlog=2, reserve_explorer=False)
        self.add_work(assigner, rooms=())
        assigner.scheduler.add_task(fx.search_task("search-d", "room-d", priority=0), 10.0)
        verify = fx.search_task("verify-e", "room-e", priority=1, kind=TaskKind.VERIFY_TARGET)
        assigner.scheduler.add_task(verify, 10.0)
        routes = [fx.route("frontier-a", "uav-1"),
                  fx.route("search-d", "uav-1", cost=1),
                  fx.route("search-d", "uav-2", cost=1),
                  fx.route("verify-e", "uav-2", cost=8)]
        attempts = assigner.assign([fx.uav(u) for u in self.pair], routes, (), 10.0)
        owners = {e.proposal.key.task: e.proposal.key.uav for e in assigner.scheduler.ledger}
        self.assertEqual(len(attempts), 2)
        self.assertEqual(owners, {"frontier-a": "uav-1", "verify-e": "uav-2"})

    def test_without_the_reserve_both_uavs_inspect(self):
        assigner = new_assigner(inspection_backlog=2, reserve_explorer=False)
        self.add_work(assigner)
        found = attempts_by_role(assigner, assign(assigner, 10.0, self.pair))
        self.assertEqual(len(found[FINDER]), 2)
        self.assertNotIn(EXPLORER, found)

    def test_blocked_frontier_does_not_hold_a_uav_back(self):
        assigner = new_assigner(inspection_backlog=2, reserve_explorer=True)
        self.add_work(assigner)
        routes = [fx.route(t, u, computed=10.0, valid=(t != "frontier-a"))
                  for t in sorted(assigner.scheduler.tasks) for u in self.pair]
        new = assigner.assign([fx.uav(u, seen=10.0) for u in self.pair], routes, (), 10.0)
        self.assertEqual(len(attempts_by_role(assigner, new)[FINDER]), 2)

    def test_last_inspection_runs_when_no_frontier_is_left(self):
        assigner = new_assigner(inspection_backlog=2)
        self.add_work(assigner, frontier=False, rooms=("d",))
        found = attempts_by_role(assigner, assign(assigner, 10.0, self.pair))
        self.assertEqual(len(found[FINDER]), 1)
        choice = [e for e in events(assigner, "role_choice") if e["role"] == "finder"][0]
        self.assertIn("no reachable frontier left", choice["reason"])

    def test_below_threshold_with_a_frontier_the_inspection_waits(self):
        assigner = new_assigner(inspection_backlog=2)
        self.add_work(assigner, rooms=("d",))
        assign(assigner, 10.0, self.pair)
        self.assertEqual(assigner.scheduler.tasks["search-d"].task.status, TaskStatus.BLOCKED)
        deferred = [e for e in events(assigner, "task_deferred") if e["task"] == "search-d"][-1]
        self.assertIn("task needs role finder", deferred["uavs"]["uav-2"])


def restriction(cid, kind, uav_ids=(), region=None, speed=None, band=None, start=0.0, clock=None):
    clock = clock or fx.CLOCK
    return OperatingConstraint(cid, kind, Provenance("mock-risk", fx.Stamp(start, clock), 1),
                               fx.Stamp(start, clock), applies_to_uav_ids=uav_ids,
                               region_id=region, max_speed_mps=speed, altitude_band=band)


class BehaviourLimitTests(unittest.TestCase):
    """ROLE-R6: behaviour settings combined with restrictions; unsupported settings refused."""

    def run_round(self, constraints, rules=None):
        assigner = new_assigner(**(rules or {"inspection_backlog": 1, "reserve_explorer": False}))
        assigner.scheduler.add_task(frontier_task(), 10.0)
        assigner.scheduler.add_task(fx.search_task("search-d", "room-d", priority=1), 10.0)
        uav_ids = ("uav-1", "uav-2")
        routes = [fx.route(t, u, computed=10.0) for t in sorted(assigner.scheduler.tasks) for u in uav_ids]
        new = assigner.assign([fx.uav(u, seen=10.0) for u in uav_ids], routes, constraints, 10.0)
        limits = {}
        for attempt_id in new:
            proposal = assigner.scheduler.ledger[assigner.scheduler.find_attempt(attempt_id)].proposal
            limits[proposal.role] = proposal.limits
        return assigner, limits

    def test_lab_behaviours_without_restrictions(self):
        _, limits = self.run_round(())
        self.assertEqual(limits[FINDER].max_speed_mps, 0.3)
        self.assertEqual(limits[EXPLORER].max_speed_mps, 0.6)

    def test_lower_speed_cap_wins(self):
        _, limits = self.run_round((restriction("slow", ConstraintKind.MAX_SPEED, speed=0.5),))
        self.assertEqual(limits[FINDER].max_speed_mps, 0.3)
        self.assertEqual(limits[EXPLORER].max_speed_mps, 0.5)

    def test_speed_cap_for_another_uav_is_ignored(self):
        cap = restriction("slow", ConstraintKind.MAX_SPEED, uav_ids=("uav-9",), speed=0.1)
        _, limits = self.run_round((cap,))
        self.assertEqual(limits[EXPLORER].max_speed_mps, 0.6)

    def test_altitude_band_is_the_overlap(self):
        band = restriction("high", ConstraintKind.ALTITUDE_BAND, band=AltitudeBand(1.0, 2.0, "map"))
        _, limits = self.run_round((band,))
        self.assertEqual((limits[FINDER].altitude.minimum_m, limits[FINDER].altitude.maximum_m),
                         (1.0, 1.5))

    def test_conflicting_or_unsupported_restrictions_refuse_the_role(self):
        cases = {
            "empty overlap": restriction("x", ConstraintKind.ALTITUDE_BAND,
                                         band=AltitudeBand(2.0, 3.0, "map")),
            "another frame": restriction("x", ConstraintKind.ALTITUDE_BAND,
                                         band=AltitudeBand(0.5, 1.5, "odom")),
            "regional speed": restriction("x", ConstraintKind.MAX_SPEED, region="room-d", speed=0.2),
            "other clock": restriction("x", ConstraintKind.MAX_SPEED, speed=0.2, clock="wall:1"),
        }
        for name, constraint in cases.items():
            with self.subTest(name):
                assigner, limits = self.run_round((constraint,))
                self.assertEqual(limits, {})
                refused = events(assigner, "role_refused")
                self.assertEqual({e["uav"] for e in refused}, {"uav-1", "uav-2"})

    def test_future_restriction_is_not_applied_yet(self):
        later = restriction("later", ConstraintKind.MAX_SPEED, speed=0.1, start=50.0)
        _, limits = self.run_round((later,))
        self.assertEqual(limits[EXPLORER].max_speed_mps, 0.6)

    def test_unsupported_roles_and_routines_are_refused(self):
        for role in (RoleKind.IDENTIFIER, RoleKind.LOCALISER, RoleKind.INVESTIGATOR):
            with self.subTest(role=role):
                with self.assertRaises(RoleError):
                    role_behaviour(role, TaskKind.SEARCH_ROOM, LAB_ROLE_PROFILES, LAB_BEHAVIOURS, LAB_ROUTINES)
        wrong = dict(LAB_BEHAVIOURS)
        wrong["finder-inspection"] = replace(wrong["finder-inspection"], routine_id="hover-dance")
        with self.assertRaises(RoleError):
            role_behaviour(FINDER, TaskKind.SEARCH_ROOM, LAB_ROLE_PROFILES, wrong, LAB_ROUTINES)

    def test_investigator_uses_active_limits_even_without_a_search_role(self):
        task = replace(fx.search_task(), kind=TaskKind.INVESTIGATE_UAV,
                       required_capabilities=frozenset(),
                       completion_criteria=(Condition("incident", CheckKind.INCIDENT_OBSERVED, "search-a"),))
        uav = fx.uav("uav-1", capabilities={Capability.WAYPOINT_FLIGHT, Capability.RELATIVE_UAV_OBSERVATION})
        route = fx.route(task.id, uav.id)
        cap = restriction("slow", ConstraintKind.MAX_SPEED, speed=0.1)
        band = restriction("high", ConstraintKind.ALTITUDE_BAND, band=AltitudeBand(1.0, 2.0, "map"))
        for altitude, expected in ((band, True),
                                   (replace(band, altitude_band=AltitudeBand(2.0, 3.0, "map")), False)):
            with self.subTest(expected=expected):
                assigner = new_assigner(mode="fixed", fixed_roles={"uav-2": EXPLORER})
                assigner.scheduler.add_task(task, 10.0)
                attempts = assigner.assign([uav], [route], [cap, altitude], 10.0)
                self.assertEqual(bool(attempts), expected)
                if expected:
                    proposal = assigner.scheduler.ledger[0].proposal
                    self.assertEqual(proposal.role, RoleKind.INVESTIGATOR)
                    self.assertEqual(proposal.limits.max_speed_mps, 0.1)
                    self.assertEqual(proposal.limits.altitude, AltitudeBand(1.0, 1.5, "map"))

    def test_finder_profile_is_checked_against_the_task_and_routine(self):
        task = fx.search_task(kind=TaskKind.VERIFY_TARGET)
        inspection_only = dict(LAB_ROLE_PROFILES)
        inspection_only[FINDER] = replace(inspection_only[FINDER],
                                          allowed_task_types=frozenset({TaskKind.SEARCH_ROOM}))
        wrong_behaviour = dict(LAB_BEHAVIOURS)
        wrong_behaviour["finder-verification"] = wrong_behaviour["finder-inspection"]
        cases = ((inspection_only, LAB_BEHAVIOURS, "does not allow"),
                 (LAB_ROLE_PROFILES, wrong_behaviour, "does not match"),
                 (LAB_ROLE_PROFILES, LAB_BEHAVIOURS, None))
        for profiles, behaviours, error in cases:
            with self.subTest(error=error):
                assigner = RoleAssigner(fx.new_scheduler(), RoleRules("fixed", {"uav-1": FINDER}),
                                        profiles, behaviours)
                assigner.scheduler.add_task(task, 10.0)
                attempts = assigner.assign([fx.uav("uav-1")], [fx.route(task.id, "uav-1")], (), 10.0)
                if error:
                    self.assertEqual(attempts, [])
                    self.assertIn(error, events(assigner, "role_refused")[-1]["reason"])
                else:
                    self.assertEqual(len(attempts), 1)
                    self.assertEqual(assigner.scheduler.ledger[0].proposal.routine.id, "detailed-inspection")

    def test_switch_penalty_changes_ranking_not_timing(self):
        costs = {"uav-1": 1.0, "uav-2": 2.0}
        applied = {"uav-1": EXPLORER, "uav-2": FINDER}
        same = inputs(free=("uav-1", "uav-2"), applied=applied, costs=costs, backlog=1)
        no_penalty = roles(choose_roles(RoleRules(inspection_backlog=1, reserve_explorer=False), same))
        penalty = roles(choose_roles(RoleRules(inspection_backlog=1, reserve_explorer=False,
                                               switch_penalty_s=3.0), same))
        self.assertEqual(no_penalty["uav-1"], FINDER)
        self.assertEqual(penalty["uav-2"], FINDER)

        assigner, _ = self.run_round((), {"inspection_backlog": 1, "reserve_explorer": False,
                                          "switch_penalty_s": 3.0})
        for execution in assigner.scheduler.ledger:
            self.assertEqual(execution.proposal.issued_at, fx.at(10.0))
            self.assertEqual(execution.proposal.valid_until, fx.at(30.0))


class TraceTests(unittest.TestCase):
    """ROLE-R7: the same fixture with fixed and dynamic roles, explained by the trace alone."""

    @classmethod
    def setUpClass(cls):
        cls.runs = {mode: example.MockMission(mode).run() for mode in ("fixed", "dynamic")}

    def role_events(self, mode):
        return [e for e in self.runs[mode].scheduler.events if e["event"].startswith("role_")]

    def test_both_modes_inspect_every_room(self):
        for mode, mission in self.runs.items():
            with self.subTest(mode=mode):
                self.assertIsNotNone(mission.finished_at)
                self.assertTrue(mission.all_inspected())

    def test_every_role_event_names_uav_reason_and_time(self):
        for mode in self.runs:
            for event in self.role_events(mode):
                with self.subTest(mode=mode, event=event["event"]):
                    self.assertTrue(event["uav"])
                    self.assertTrue(event["reason"])
                    self.assertIsInstance(event["time_s"], float)
                    if event["event"] in ("role_requested", "role_applied", "role_request_closed"):
                        self.assertTrue(event["task"])

    def test_each_applied_role_follows_its_own_request(self):
        for mode in self.runs:
            requested = {}
            for event in self.role_events(mode):
                if event["event"] == "role_requested":
                    requested[event["attempt"]] = event
                if event["event"] == "role_applied":
                    request = requested[event["attempt"]]
                    self.assertEqual(request["role"], event["role"])
                    self.assertLessEqual(request["time_s"], event["time_s"])

    def test_rejected_request_leaves_applied_role(self):
        closed = [e for e in self.role_events("dynamic") if e["event"] == "role_request_closed"]
        self.assertEqual([(e["attempt"], e["requested"], e["applied"]) for e in closed],
                         [(example.REJECT_ONCE, "finder", "explorer")])

    def test_fixed_roles_never_change_and_dynamic_roles_do(self):
        fixed = example.summary(self.runs["fixed"])
        dynamic = example.summary(self.runs["dynamic"])
        self.assertEqual(fixed["role_changes_applied"], 0)
        self.assertGreater(dynamic["role_changes_applied"], 0)

    def test_last_inspection_is_staffed_after_exploration_ends(self):
        reasons = [e["reason"] for e in self.role_events("dynamic") if e["event"] == "role_requested"]
        self.assertTrue(any("no reachable frontier left" in r for r in reasons))


if __name__ == "__main__":
    unittest.main()
