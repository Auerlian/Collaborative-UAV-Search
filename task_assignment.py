"""Task queue and assignment for mission control, using the coordination kernel.

Local Python only. Routes, UAV status and completion evidence are supplied by
their owners (mocks in the example and tests). Times are seconds on one named
clock. See TASK_ASSIGNMENT.md for the rules and an example run.
"""
from __future__ import annotations

from dataclasses import dataclass, replace
from math import isfinite

from coordination_kernel import (
    ASSIGNMENT_STATUS_FOR_PHASE, TERMINAL, Authority, BooleanValue, CapabilitiesValue, Execution, ExecutionKey, Fact,
    FactKey, FactKind, FactStore, HasCapabilities, IsTrue, MapRef, MotionLimits, Phase,
    Proposal, Refused, Report, RoutineContract, Rule, Update, ViewsInclude, age,
    receive_report, reduce_update, request_cancel, reserve_execution,
)
from mission_models import (
    Capability, CheckKind, ConstraintKind, ExecutionState, HealthStatus, RoleKind, Stamp, Task, TaskKind,
    TaskStatus,
)


class AssignmentError(ValueError):
    """Bad input given to the task scheduler."""


# A finished task is never reopened by a repeated candidate.
FINISHED = frozenset({TaskStatus.COMPLETED, TaskStatus.FAILED, TaskStatus.CANCELLED})
# Tasks with no attempt in progress. Only these are offered to UAVs.
WAITING = frozenset({TaskStatus.PENDING, TaskStatus.BLOCKED})

# The basic role for each task kind, as in the lab's SearchTask.role. This is a
# fixed table, not a role-switch strategy.
ROLE_FOR_TASK = {
    TaskKind.EXPLORE_FRONTIER: RoleKind.EXPLORER,
    TaskKind.SEARCH_ROOM: RoleKind.FINDER,
    TaskKind.VERIFY_TARGET: RoleKind.FINDER,
    TaskKind.INVESTIGATE_UAV: RoleKind.INVESTIGATOR,
}

# The lab's existing task-to-routine table (phase1_sim.ROUTINES). The scheduler
# is given a table like this; it does not invent routines.
_WAYPOINT = frozenset({Capability.WAYPOINT_FLIGHT})
_INSPECTION = _WAYPOINT | {Capability.RGB_INSPECTION, Capability.TARGET_DETECTION}
LAB_ROUTINES = {
    TaskKind.EXPLORE_FRONTIER: RoutineContract(
        "frontier-survey", 1, frozenset({TaskKind.EXPLORE_FRONTIER}), _WAYPOINT),
    TaskKind.VERIFY_TARGET: RoutineContract(
        "detailed-inspection", 1, frozenset({TaskKind.VERIFY_TARGET}), _INSPECTION),
    TaskKind.SEARCH_ROOM: RoutineContract(
        "room-inspection", 1, frozenset({TaskKind.SEARCH_ROOM}), _INSPECTION),
    TaskKind.INVESTIGATE_UAV: RoutineContract(
        "stand-off-observation", 1, frozenset({TaskKind.INVESTIGATE_UAV}),
        _WAYPOINT | {Capability.RELATIVE_UAV_OBSERVATION}),
}

# Preconditions this scheduler can check itself. Any other kind defers the task.
CHECKED_PRECONDITIONS = frozenset({CheckKind.HAS_CAPABILITY, CheckKind.POSE_FRESH})


@dataclass
class TaskEntry:
    """The scheduler's copy of one task, its attempt count and the latest reason."""
    task: Task
    attempts: int = 0
    reason: str = "waiting for an eligible UAV"


@dataclass(frozen=True)
class RouteResult:
    """A route answer from the planner for one task/UAV pair.

    `valid` is True, False or None (the planner does not know). The travel
    cost is in seconds and is only needed for a valid route. `region_ids`
    lists the regions the route passes through, for keep-out checks.
    """
    task_id: str
    uav_id: str
    valid: bool | None
    travel_cost_s: float | None
    map_ref: MapRef
    computed_at: Stamp
    producer: str
    region_ids: tuple = ()
    reason: str = ""

    def __post_init__(self) -> None:
        if not self.task_id or not self.uav_id or not self.producer:
            raise AssignmentError("A route result needs a task, a UAV and a producer")
        if self.valid not in (True, False, None):
            raise AssignmentError("RouteResult.valid must be True, False or None")
        if not isinstance(self.map_ref, MapRef) or not isinstance(self.computed_at, Stamp):
            raise AssignmentError("A route result needs a MapRef and a Stamp")
        if self.valid is True:
            cost = self.travel_cost_s
            if (isinstance(cost, bool) or not isinstance(cost, (int, float))
                    or not isfinite(cost) or cost < 0):
                raise AssignmentError("A valid route needs a finite, nonnegative travel cost")


@dataclass(frozen=True)
class Candidate:
    """One eligible task/UAV pair with the travel cost supplied by the planner."""
    task_id: str
    uav_id: str
    priority: int  # Smaller number goes first, as in the lab scheduler (0 = most urgent).
    travel_cost_s: float


def rank_assignments(candidates) -> list:
    """Sort by task priority, then travel cost, then task ID, then UAV ID.

    The two IDs make ties give the same answer whatever order the input had.
    """
    return sorted(candidates, key=lambda c: (c.priority, c.travel_cost_s, c.task_id, c.uav_id))


def pick_pairs(ranked) -> list:
    """Walk the ranked list and keep a pair only if its task and UAV are both still free."""
    used_tasks, used_uavs, chosen = set(), set(), []
    for candidate in ranked:
        if candidate.task_id in used_tasks or candidate.uav_id in used_uavs:
            continue
        chosen.append(candidate)
        used_tasks.add(candidate.task_id)
        used_uavs.add(candidate.uav_id)
    return chosen


COMPLETION_CHECKS = {
    TaskKind.EXPLORE_FRONTIER: {CheckKind.FRONTIER_DONE: FactKind.FRONTIER_DONE},
    TaskKind.SEARCH_ROOM: {CheckKind.VIEWPOINTS_INSPECTED: FactKind.VIEWS_DONE},
    TaskKind.VERIFY_TARGET: {CheckKind.VIEWPOINTS_INSPECTED: FactKind.VIEWS_DONE,
                             CheckKind.TARGET_VERIFIED: FactKind.TARGET_VERIFIED},
    TaskKind.INVESTIGATE_UAV: {CheckKind.INCIDENT_OBSERVED: FactKind.INCIDENT_OBSERVED},
}


def completion_rules(task: Task, max_age_s: float) -> tuple[Rule, ...]:
    """Combine task criteria with the kernel's minimum evidence for the routine."""
    checks = COMPLETION_CHECKS[task.kind]
    views = set(task.goal.viewpoint_ids)
    for condition in task.completion_criteria:
        if condition.kind not in checks:
            raise AssignmentError(f"cannot check completion criterion {condition.id} "
                                  f"({condition.kind.value}) for {task.kind.value}")
        subject_ids = (task.id,)
        if condition.kind == CheckKind.TARGET_VERIFIED and task.goal.target_id is not None:
            subject_ids += (task.goal.target_id,)
        if condition.subject_id not in subject_ids:
            raise AssignmentError(f"completion criterion {condition.id} refers to "
                                  f"{condition.subject_id}, outside this task")
        if condition.kind == CheckKind.VIEWPOINTS_INSPECTED:
            views.update(condition.required_ids)

    rules = []
    for fact_kind in checks.values():
        if fact_kind == FactKind.VIEWS_DONE and not views:
            raise AssignmentError("task names no viewpoints, so its completion evidence is undefined")
        predicate = ViewsInclude(frozenset(views)) if fact_kind == FactKind.VIEWS_DONE else IsTrue()
        rule_id = {
            FactKind.VIEWS_DONE: "views",
            FactKind.TARGET_VERIFIED: "confirmation",
        }.get(fact_kind, "observation")
        rules.append(Rule(rule_id, FactKey(fact_kind, task.id), predicate, max_age_s, True))
    return tuple(rules)


class TaskScheduler:
    """Holds the task queue, the kernel ledger of attempts and an event log.

    `routines` is the supplied task-kind -> RoutineContract table. `limits`
    are the motion limits sent with every proposal (mock values in tests).
    `evidence_producers` names the one producer allowed to send each kind of
    completion evidence, for example views from search and confirmations
    from perception.
    """

    def __init__(self, run: str, map_ref: MapRef, routines: dict, limits: MotionLimits,
                 route_producer: str, evidence_producers: dict, pose_max_age_s: float = 1.0,
                 fact_max_age_s: float = 10.0, policy_duration_s: float = 20.0,
                 coordinator_epoch: str = "coordinator-1",
                 executor_boot: str = "mock-executor-boot") -> None:
        if not isinstance(run, str) or not run:
            raise AssignmentError("The scheduler needs a run ID")
        for value in (pose_max_age_s, fact_max_age_s, policy_duration_s):
            if not isfinite(value) or value <= 0:
                raise AssignmentError("Ages and durations must be positive seconds")
        self.run = run
        self.clock_id = f"simulation:{run}"
        self.map_ref = map_ref  # Update this when the mapping feature reports a new revision.
        self.routines = dict(routines)
        self.limits = limits
        self.route_producer = route_producer
        self.evidence_producers = dict(evidence_producers)  # FactKind -> its one producer.
        self.pose_max_age_s = pose_max_age_s
        self.fact_max_age_s = fact_max_age_s
        self.policy_duration_s = policy_duration_s
        self.coordinator_epoch = coordinator_epoch
        self.executor_boot = executor_boot
        self.store = FactStore(run, ())
        self.tasks: dict = {}  # Task ID -> TaskEntry.
        self.ledger: tuple = ()  # Kernel Execution records, one per attempt.
        self.events: list = []
        self.retry_after_stop: dict = {}  # Attempt ID -> True if the task may be retried.
        self.excluded_uavs: dict = {}  # Task ID -> {UAV ID: reason}; see exclude_uav.
        self.attempt_regions: dict = {}  # Attempt ID -> regions on its route and goal.

    def stamp(self, seconds: float) -> Stamp:
        return Stamp(seconds, self.clock_id)

    def log(self, now: float, event: str, **details) -> None:
        self.events.append({"time_s": now, "event": event, "run": self.run, **details})

    def active_attempt(self, task_id: str = None, uav_id: str = None) -> Execution | None:
        """The unresolved attempt that owns this task or UAV, if any."""
        for execution in self.ledger:
            key = execution.proposal.key
            if execution.phase in TERMINAL:
                continue
            if key.task == task_id or key.uav == uav_id:
                return execution
        return None

    # --- Task queue (TASK-R1) ---

    def add_task(self, task: Task, now: float) -> str:
        """Create or update a task by its stable ID. Returns and logs what happened.

        A newer `created.revision` replaces the stored copy but keeps the status
        and attempt count. A repeat of the same revision is ignored. Finished
        tasks stay finished. A task that has an unresolved attempt is not changed;
        cancel that attempt first.
        """
        if not isinstance(task, Task):
            raise AssignmentError("add_task needs a Task record")
        outcome = self._store_task(task)
        self.log(now, "task_" + outcome.split(":")[0], task=task.id, detail=outcome)
        return outcome

    def _store_task(self, task: Task) -> str:
        entry = self.tasks.get(task.id)
        if entry is None:
            self.tasks[task.id] = TaskEntry(replace(task, status=TaskStatus.PENDING))
            return "created"
        old = entry.task
        if old.status in FINISHED:
            return f"ignored: task is already {old.status.value}"
        if task.created.revision < old.created.revision:
            return f"ignored: older revision {task.created.revision} after {old.created.revision}"
        if task.created.revision == old.created.revision:
            if _keep_status(task, old) == old:
                return "ignored: duplicate"
            raise AssignmentError(
                f"Task {task.id} revision {task.created.revision} reused with different content")
        owner = self.active_attempt(task_id=task.id)
        if owner is not None:
            return f"ignored: unresolved attempt {owner.proposal.key.assignment}; cancel it first"
        entry.task = _keep_status(task, old)
        return "updated"

    # --- Eligibility (TASK-R2) ---

    def task_problem(self, entry: TaskEntry) -> str | None:
        """Why this task cannot be offered to any UAV now, or None."""
        task = entry.task
        if task.kind not in self.routines or task.kind not in ROLE_FOR_TASK:
            return f"no supplied routine for {task.kind.value}"
        if task.kind not in self.routines[task.kind].task_kinds:
            return f"routine {self.routines[task.kind].id} does not run {task.kind.value}"
        if task.ongoing_guards:
            return f"cannot monitor ongoing guard {task.ongoing_guards[0].condition.id} here"
        if task.failure_conditions:
            return f"cannot check failure condition {task.failure_conditions[0].id} here"
        try:
            completion_rules(task, self.policy_duration_s)
        except (AssignmentError, Refused) as error:
            return str(error)
        for condition in task.preconditions:
            if condition.kind not in CHECKED_PRECONDITIONS:
                return f"cannot check precondition {condition.id} ({condition.kind.value}) here"
        if entry.attempts >= task.max_attempts:
            return f"no attempts left ({entry.attempts} of {task.max_attempts} used)"
        return None

    def exclude_uav(self, task_id: str, uav_id: str, reason: str) -> None:
        """Never offer this task to this UAV, for example a reporter verifying its own sighting."""
        self.excluded_uavs.setdefault(task_id, {})[uav_id] = reason

    def needed_capabilities(self, task: Task) -> frozenset:
        extra = {c.capability for c in task.preconditions if c.kind == CheckKind.HAS_CAPABILITY}
        return task.required_capabilities | self.routines[task.kind].capabilities | extra

    def pair_problem(self, task: Task, uav, route: RouteResult | None,
                     constraints, now: float) -> str | None:
        """Why this UAV cannot take this task now, or None if the pair is eligible."""
        excluded = self.excluded_uavs.get(task.id, {}).get(uav.id)
        if excluded:
            return excluded
        problem = self._uav_problem(task, uav, now) or self._pose_problem(task, uav, now)
        if problem:
            return problem
        problem = self._route_problem(route, now)
        if problem:
            return problem
        return self._restriction_problem(_route_regions(task, route), uav.id, constraints, now)

    def _uav_problem(self, task: Task, uav, now: float) -> str | None:
        if uav.health != HealthStatus.OPERATIONAL:
            return f"health is {uav.health.value}"
        owner = self.active_attempt(uav_id=uav.id)
        if owner is not None:
            return f"UAV owns unresolved attempt {owner.proposal.key.assignment} ({owner.phase.value})"
        if uav.active_assignment_id is not None:
            return f"UAV reports active assignment {uav.active_assignment_id}"
        if uav.execution_state != ExecutionState.IDLE:
            return f"UAV execution state is {uav.execution_state.value}"
        if task.kind == TaskKind.INVESTIGATE_UAV and task.goal.target_id == uav.id:
            return "a UAV cannot investigate itself"
        missing = self.needed_capabilities(task) - uav.capabilities
        if missing:
            return "missing capability: " + ", ".join(sorted(c.value for c in missing))
        status_age = age(self.stamp(now), uav.last_status.observed_at)
        if status_age is None:
            return "UAV status time cannot be compared with the scheduler clock"
        if status_age > self.fact_max_age_s:
            return f"UAV status is {status_age:.1f} s old (limit {self.fact_max_age_s:.1f} s)"
        return None

    def _pose_problem(self, task: Task, uav, now: float) -> str | None:
        pose = uav.pose_estimate
        if pose is None:
            return "pose unknown"
        if pose.frame_id != self.map_ref.frame:
            return f"pose is in frame {pose.frame_id}, not {self.map_ref.frame}"
        limit = self.pose_max_age_s
        for condition in task.preconditions:
            if condition.kind == CheckKind.POSE_FRESH:
                limit = min(limit, condition.threshold)
        pose_age = age(self.stamp(now), pose.provenance.observed_at)
        if pose_age is None:
            return "pose time cannot be compared with the scheduler clock"
        if pose_age > limit:
            return f"pose is stale ({pose_age:.1f} s old, limit {limit:.1f} s)"
        return None

    def _route_problem(self, route: RouteResult | None, now: float) -> str | None:
        if route is None:
            return "no route result"
        if route.producer != self.route_producer:
            return f"route from unexpected producer {route.producer}"
        if route.map_ref != self.map_ref:
            return f"route is for map revision {route.map_ref.revision}, current is {self.map_ref.revision}"
        route_age = age(self.stamp(now), route.computed_at)
        if route_age is None or route_age > self.fact_max_age_s:
            return "route result is stale or its time cannot be compared"
        if route.valid is None:
            return "route unknown" + (f": {route.reason}" if route.reason else "")
        if route.valid is False:
            return "route blocked" + (f": {route.reason}" if route.reason else "")
        return None

    def _restriction_problem(self, regions, uav_id: str, constraints, now: float) -> str | None:
        """Check existing keep-out and reservation constraints on the goal and route regions."""
        for constraint in constraints:
            if constraint.region_id not in regions:
                continue
            if constraint.applies_to_uav_ids and uav_id not in constraint.applies_to_uav_ids:
                continue
            if constraint.kind not in (ConstraintKind.KEEP_OUT, ConstraintKind.REQUIRE_RESERVATION):
                continue
            active = self._constraint_active(constraint, now)
            if active is None:
                return f"restriction {constraint.id} time cannot be compared"
            if not active:
                continue
            if constraint.kind == ConstraintKind.KEEP_OUT:
                return f"keep-out {constraint.id} covers {constraint.region_id}"
            return f"region {constraint.region_id} needs a reservation, which this scheduler does not make"
        return None

    def _constraint_active(self, constraint, now: float) -> bool | None:
        """True if the constraint applies now, False if not, None if it uses another clock."""
        if constraint.valid_from.clock_id != self.clock_id:
            return None
        if constraint.valid_from.seconds > now:
            return False
        if constraint.valid_until is not None and constraint.valid_until.seconds <= now:
            return False
        return True

    # --- Choosing and proposing work (TASK-R3, TASK-R4) ---

    def schedule(self, uavs, routes, constraints, now: float, allowed_roles: dict = None,
                 limits_for: dict = None) -> list:
        """Offer every waiting task to every UAV, rank the eligible pairs and propose the best.

        Returns the new attempt IDs. Each decision and each deferral is logged
        with its reason. `allowed_roles` (UAV ID -> set of RoleKind) is optional;
        role_assignment.py uses it so a UAV is only offered tasks for its role.
        `limits_for` ((task ID, UAV ID) -> MotionLimits) lists pairs with checked
        role and motion limits. Omit it to use the scheduler's own limits.
        """
        uav_by_id = _by_id(uavs, "UAV")
        route_by_pair = {}
        for route in routes:
            pair = (route.task_id, route.uav_id)
            if pair in route_by_pair:
                raise AssignmentError(f"Two route results for {pair}")
            route_by_pair[pair] = route
        constraints = tuple(constraints)
        self._refresh_active_routes(route_by_pair, constraints, now)
        candidates, rejected = [], {}
        for task_id in sorted(self.tasks):
            entry = self.tasks[task_id]
            if entry.task.status not in WAITING:
                self._log_stopping(entry, now)
                continue
            problem = self.task_problem(entry)
            if problem:
                self._defer(entry, problem, {}, now)
                continue
            rejected[task_id] = {}
            for uav_id in sorted(uav_by_id):
                route = route_by_pair.get((task_id, uav_id))
                problem = (self.pair_problem(entry.task, uav_by_id[uav_id], route, constraints, now)
                           or _role_problem(entry.task, uav_id, allowed_roles))
                if problem is None and limits_for is not None and (task_id, uav_id) not in limits_for:
                    problem = "role or motion limits unavailable for this task"
                if problem:
                    rejected[task_id][uav_id] = problem
                else:
                    candidates.append(Candidate(task_id, uav_id, entry.task.priority,
                                                route.travel_cost_s))
        ranked = rank_assignments(candidates)
        chosen = pick_pairs(ranked)
        attempts = []
        for pick in chosen:
            others = [(c.uav_id, c.travel_cost_s) for c in ranked
                      if c.task_id == pick.task_id and c.uav_id != pick.uav_id]
            self.log(now, "allocation_decision", task=pick.task_id, uav=pick.uav_id,
                     priority=pick.priority, travel_cost_s=pick.travel_cost_s,
                     ordering="priority, travel cost, task ID, UAV ID",
                     other_eligible=others, not_eligible=rejected[pick.task_id])
            pair = (pick.task_id, pick.uav_id)
            attempt = self.dispatch(self.tasks[pick.task_id], uav_by_id[pick.uav_id],
                                    route_by_pair[pair], now, (limits_for or {}).get(pair))
            if attempt:
                attempts.append(attempt)
        picked_tasks = {c.task_id for c in chosen}
        for task_id, reasons in rejected.items():
            if task_id in picked_tasks:
                continue
            if any(c.task_id == task_id for c in candidates):
                reasons = dict(reasons, others="eligible UAVs went to higher-ranked tasks")
            self._defer(self.tasks[task_id], "no eligible UAV", reasons, now)
        return attempts

    def _refresh_active_routes(self, routes: dict, constraints, now: float) -> None:
        """Apply newer planner answers to the exact attempt that is using them."""
        for execution in self.ledger:
            if execution.phase not in (Phase.PROPOSED, Phase.ACCEPTED, Phase.APPLIED):
                continue
            proposal = execution.proposal
            key = proposal.key
            if proposal.map_ref != self.map_ref:
                self.cancel(key.assignment, "map changed", now)
                continue
            problem = self._restriction_problem(
                self.attempt_regions[key.assignment], key.uav, constraints, now)
            if problem:
                self.cancel(key.assignment, problem, now)
                continue

            route = routes.get((key.task, key.uav))
            if route is None or route.producer != self.route_producer or route.map_ref != self.map_ref:
                continue
            route_age = age(self.stamp(now), route.computed_at)
            if route_age is None or route_age > self.fact_max_age_s:
                continue
            fact_key = proposal.route_rule.key
            current = next(item.update.fact for item in self.store.current
                           if item.update.fact.key == fact_key)
            elapsed = age(route.computed_at, current.captured_at)
            if elapsed is None or (elapsed == 0 and route.valid is True):
                continue

            regions = _route_regions(self.tasks[key.task].task, route)
            problem = (self._route_problem(route, now)
                       or self._restriction_problem(regions, key.uav, constraints, now))
            self.publish(fact_key, BooleanValue(problem is None), route.producer,
                         route.computed_at, now, execution=key)
            if problem:
                self.cancel(key.assignment, problem, now)
            else:
                self.attempt_regions[key.assignment] = regions

    def _log_stopping(self, entry: TaskEntry, now: float) -> None:
        """Make it visible that a task is held because its attempt has not confirmed a stop."""
        owner = self.active_attempt(task_id=entry.task.id)
        if owner is not None and owner.phase == Phase.CANCEL_REQUESTED:
            self.log(now, "task_waiting", task=entry.task.id, attempt=owner.proposal.key.assignment,
                     reason="no retry until the stop is confirmed")

    def _defer(self, entry: TaskEntry, reason: str, uav_reasons: dict, now: float) -> None:
        entry.task = replace(entry.task, status=TaskStatus.BLOCKED)
        entry.reason = reason
        self.log(now, "task_deferred", task=entry.task.id, reason=reason, uavs=uav_reasons)

    def dispatch(self, entry: TaskEntry, uav, route: RouteResult, now: float,
                 limits: MotionLimits = None) -> str | None:
        """Reserve a new attempt through the kernel and publish its start facts.

        `limits` replaces the scheduler's default motion limits for this attempt.
        """
        task = entry.task
        routine = self.routines[task.kind]
        attempt_id = f"{task.id}/attempt-{entry.attempts + 1}"
        key = ExecutionKey(self.run, self.coordinator_epoch, self.executor_boot, uav.id,
                           task.id, attempt_id, 1, 1)
        capability_rule = Rule("capabilities", FactKey(FactKind.CAPABILITIES, uav.id),
                               HasCapabilities(self.needed_capabilities(task)),
                               self.fact_max_age_s, False)
        route_rule = Rule("route", FactKey(FactKind.ROUTE_VALID, task.id), IsTrue(),
                          self.fact_max_age_s, True)
        proposal = Proposal(key, ROLE_FOR_TASK[task.kind], task.kind, routine,
                            capability_rule, route_rule,
                            completion_rules(task, self.policy_duration_s), self.map_ref,
                            limits or self.limits, self.stamp(now),
                            self.stamp(now + self.policy_duration_s))
        old_store = self.store
        try:
            ledger = reserve_execution(self.ledger, proposal)
            # Copy the supplied status and route into the kernel's fact store, keeping their times.
            self.publish(capability_rule.key, CapabilitiesValue(frozenset(uav.capabilities)),
                         uav.last_status.producer, uav.last_status.observed_at, now)
            self.publish(route_rule.key, BooleanValue(True), route.producer, route.computed_at,
                         now, execution=key)
        except Refused as refusal:
            self.store = old_store
            self.log(now, "allocation_refused", task=task.id, uav=uav.id, reason=str(refusal))
            return None
        self.ledger = ledger
        self.attempt_regions[attempt_id] = _route_regions(task, route)
        entry.attempts += 1
        entry.task = replace(task, status=TaskStatus.ASSIGNED)
        entry.reason = f"proposed to {uav.id}"
        self.log(now, "assignment_proposed", task=task.id, uav=uav.id, attempt=attempt_id,
                 attempt_number=entry.attempts, max_attempts=task.max_attempts,
                 role=ROLE_FOR_TASK[task.kind].value, routine=routine.id,
                 travel_cost_s=route.travel_cost_s)
        return attempt_id

    # --- Feedback and completion evidence (TASK-R5, TASK-R6) ---

    def find_attempt(self, attempt_id: str) -> int | None:
        for index, execution in enumerate(self.ledger):
            if execution.proposal.key.assignment == attempt_id:
                return index
        return None

    def record_evidence(self, attempt_id: str, kind: FactKind, value, producer: str,
                        captured_at: float, now: float) -> str:
        """Store completion evidence for one attempt, if it comes from the right producer."""
        index = self.find_attempt(attempt_id)
        if index is None:
            return self._evidence_refused(now, attempt_id, kind, "unknown attempt")
        execution = self.ledger[index]
        if execution.phase in TERMINAL or execution.phase == Phase.RECONCILE:
            return self._evidence_refused(now, attempt_id, kind,
                                          f"attempt is {execution.phase.value}")
        proposal = execution.proposal
        if self.evidence_producers.get(kind) != producer:
            return self._evidence_refused(now, attempt_id, kind, f"{producer} may not send {kind.value}")
        if kind not in {rule.key.kind for rule in proposal.completion}:
            return self._evidence_refused(now, attempt_id, kind,
                                          f"{proposal.task_kind.value} does not use {kind.value}")
        try:
            self.publish(FactKey(kind, proposal.key.task), value, producer,
                         self.stamp(captured_at), now, execution=proposal.key)
        except Refused as refusal:
            return self._evidence_refused(now, attempt_id, kind, str(refusal))
        self.log(now, "evidence_recorded", attempt=attempt_id, kind=kind.value,
                 producer=producer, captured_at=captured_at)
        return "recorded"

    def _evidence_refused(self, now: float, attempt_id: str, kind: FactKind, reason: str) -> str:
        self.log(now, "evidence_refused", attempt=attempt_id, kind=kind.value, reason=reason)
        return "refused: " + reason

    def receive_report(self, report: Report, now: float) -> str:
        """Pass an executor report to the kernel. Returns and logs what happened.

        The kernel checks run, UAV, task, attempt, executor boot, policy version
        and report order. A wrong or late report leaves every attempt unchanged.
        A refused success is kept as a receipt and the attempt is asked to stop.
        """
        index = self.find_attempt(report.key.assignment)
        details = {"attempt": report.key.assignment, "kind": report.kind.value,
                   "sequence": report.sequence}
        if index is None:
            self.log(now, "report_refused", reason="unknown attempt", **details)
            return "refused: unknown attempt"
        execution = self.ledger[index]
        try:
            updated, refusal = receive_report(execution, report, self.store,
                                              self.stamp(now), self.map_ref)
        except Refused as error:
            self.log(now, "report_refused", reason=str(error), **details)
            return f"refused: {error}"
        if updated is execution:
            self.log(now, "report_duplicate", **details)
            return "ignored: duplicate"
        self._replace_attempt(index, updated)
        if refusal:
            self.log(now, "completion_refused", reason=refusal, **details)
            if updated.phase != Phase.CANCEL_REQUESTED:
                self.cancel(report.key.assignment, "success refused", now)
            return f"refused success: {refusal}"
        self.log(now, f"assignment_{updated.phase.value}", **details)
        self._update_task(updated, now)
        return updated.phase.value

    def _replace_attempt(self, index: int, execution: Execution) -> None:
        self.ledger = self.ledger[:index] + (execution,) + self.ledger[index + 1:]

    def _update_task(self, execution: Execution, now: float) -> None:
        """Keep the task status in step with its attempt's kernel phase."""
        entry = self.tasks[execution.proposal.key.task]
        phase = execution.phase
        if phase in (Phase.PROPOSED, Phase.ACCEPTED):
            status, reason = TaskStatus.ASSIGNED, f"{phase.value} by {execution.proposal.key.uav}"
        elif phase == Phase.APPLIED:
            status, reason = TaskStatus.RUNNING, f"running on {execution.proposal.key.uav}"
        elif phase == Phase.SUCCEEDED:
            rules = ", ".join(proof.rule.id for proof in execution.proof)
            status, reason = TaskStatus.COMPLETED, f"completion evidence accepted ({rules})"
        elif phase in (Phase.CANCELLED, Phase.FAILED, Phase.REJECTED):
            status, reason = self._after_stop(entry, execution)
            self.log(now, "task_" + status.value, task=entry.task.id, reason=reason)
        else:
            return
        entry.task = replace(entry.task, status=status)
        entry.reason = reason

    def _after_stop(self, entry: TaskEntry, execution: Execution) -> tuple:
        """Decide what a stopped attempt means for its task. Never declares success."""
        attempt = execution.proposal.key.assignment
        phase = execution.phase.value
        retry = self.retry_after_stop.pop(attempt, execution.phase != Phase.CANCELLED)
        if not retry:
            return TaskStatus.CANCELLED, f"{attempt} stopped ({phase}); no retry requested"
        used, limit = entry.attempts, entry.task.max_attempts
        if used < limit:
            return TaskStatus.PENDING, f"{attempt} {phase}; retry {used + 1} of {limit} may start"
        return TaskStatus.FAILED, f"exhausted: {attempt} {phase}, {used} of {limit} attempts used"

    # --- Cancellation (TASK-R7) ---

    def cancel(self, attempt_id: str, reason: str, now: float, retry: bool = True) -> str:
        """Ask the executor to stop an attempt. Ownership stays until it confirms quiescence.

        With `retry`, the task becomes pending again only after the stop is
        confirmed, and only if it has attempts left.
        """
        index = self.find_attempt(attempt_id)
        if index is None:
            return "refused: unknown attempt"
        execution = self.ledger[index]
        if execution.phase in TERMINAL:
            return f"ignored: already {execution.phase.value}"
        try:
            stopping = request_cancel(execution)
        except Refused as refusal:
            self.log(now, "cancel_refused", attempt=attempt_id, reason=str(refusal))
            return f"refused: {refusal}"
        self._replace_attempt(index, stopping)
        self.retry_after_stop[attempt_id] = retry
        entry = self.tasks[execution.proposal.key.task]
        entry.reason = f"waiting for {attempt_id} to confirm it stopped ({reason})"
        self.log(now, "cancellation_requested", attempt=attempt_id, reason=reason, retry=retry)
        return "cancel requested"

    def resolve_unreconciled(self, attempt_id: str, reason: str, now: float, retry: bool = True) -> str:
        """Close an out-of-contact attempt as failed on a recorded outside confirmation.

        Used when the UAV cannot report, for example after an operator confirms
        it is disabled. Only an attempt waiting for reconciliation can be closed
        this way. The task is offered again only if `retry` and attempts are left.
        """
        index = self.find_attempt(attempt_id)
        if index is None:
            return "refused: unknown attempt"
        execution = self.ledger[index]
        if execution.phase != Phase.RECONCILE:
            return f"refused: attempt is {execution.phase.value}, not waiting for reconciliation"
        stopped = replace(execution, phase=Phase.FAILED)
        self._replace_attempt(index, stopped)
        self.retry_after_stop[attempt_id] = retry
        self.log(now, "assignment_resolved_without_report", attempt=attempt_id, reason=reason)
        self._update_task(stopped, now)
        return "resolved"

    def withdraw(self, task_id: str, reason: str, now: float) -> str:
        """Stop offering a task that is no longer needed, for example a finished investigation.

        A waiting task is cancelled at once. A task with an unresolved attempt
        is asked to stop without retry and keeps its owner until it confirms.
        """
        entry = self.tasks.get(task_id)
        if entry is None:
            return "refused: unknown task"
        if entry.task.status in FINISHED:
            return f"ignored: already {entry.task.status.value}"
        owner = self.active_attempt(task_id=task_id)
        if owner is not None:
            return self.cancel(owner.proposal.key.assignment, reason, now, retry=False)
        entry.task = replace(entry.task, status=TaskStatus.CANCELLED)
        entry.reason = f"withdrawn: {reason}"
        self.log(now, "task_withdrawn", task=task_id, reason=reason)
        return "withdrawn"

    def summary(self) -> list:
        """Plain text lines for every task and every attempt that is not resolved."""
        lines = []
        for task_id in sorted(self.tasks):
            entry = self.tasks[task_id]
            lines.append(f"task {task_id}: {entry.task.status.value}, attempts "
                         f"{entry.attempts}/{entry.task.max_attempts}, {entry.reason}")
        for execution in self.ledger:
            key = execution.proposal.key
            status = ASSIGNMENT_STATUS_FOR_PHASE[execution.phase].value
            unresolved = "" if execution.phase in TERMINAL else " (unresolved)"
            lines.append(f"attempt {key.assignment} on {key.uav}: {status}{unresolved}")
        return lines

    def publish(self, key: FactKey, value, producer: str, captured_at: Stamp, now: float,
                execution: ExecutionKey | None = None) -> None:
        """Add one fact to the kernel store. The first producer for a key becomes its only writer."""
        stream = f"{key.kind.value}:{key.subject}"
        authority = next((a for a in self.store.authorities if a.key == key), None)
        if authority is None:
            authority = Authority(key, producer, "mock-boot", stream)
            self.store = replace(self.store, authorities=self.store.authorities + (authority,))
        sequence = 1 + sum(1 for item in self.store.journal
                           if item.update.stream_key == (authority.producer, authority.boot, stream))
        map_ref = None if key.kind == FactKind.CAPABILITIES else self.map_ref
        fact = Fact(f"{stream}:{sequence}", key, value, captured_at, map_ref, execution)
        update = Update(self.run, producer, authority.boot, stream, sequence, fact)
        self.store = reduce_update(self.store, update, self.stamp(now))


def _by_id(records, name: str) -> dict:
    result = {}
    for record in records:
        if record.id in result:
            raise AssignmentError(f"Duplicate {name} ID {record.id}")
        result[record.id] = record
    return result


def _route_regions(task: Task, route: RouteResult) -> frozenset:
    """The regions an attempt depends on: its route and its goal region."""
    regions = set(route.region_ids)
    if task.goal.region_id:
        regions.add(task.goal.region_id)
    return frozenset(regions)


def _role_problem(task: Task, uav_id: str, allowed_roles: dict | None) -> str | None:
    """Why this UAV's requested role does not fit the task, or None (also when no roles are given)."""
    if allowed_roles is None:
        return None
    allowed = allowed_roles.get(uav_id, frozenset())
    needed = ROLE_FOR_TASK[task.kind]
    if needed in allowed:
        return None
    names = ", ".join(sorted(role.value for role in allowed)) or "none"
    return f"task needs role {needed.value}; roles allowed for this UAV now: {names}"


def _keep_status(new: Task, old: Task) -> Task:
    """Copy the fields the scheduler maintains, so only supplied fields are compared."""
    return replace(new, status=old.status, result=old.result)
