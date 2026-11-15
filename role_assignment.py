"""Explorer/Finder role choice on top of the task scheduler.

Local Python only. The scheduler in task_assignment.py still picks which UAV
gets which task. This module only decides which kind of work each free UAV
should be offered next (Explorer or Finder), and why. See ROLE_ASSIGNMENT.md.
"""
from __future__ import annotations

from dataclasses import dataclass, field, replace
from math import isfinite

from coordination_kernel import TERMINAL, MotionLimits, Phase, Refused, compose_limits
from mission_models import (
    AltitudeBand, BehaviourProfile, Capability, ConstraintKind, EvidenceOrigin, ExecutionState,
    HealthStatus, RoleKind, RoleProfile, TaskKind,
)
from task_assignment import ROLE_FOR_TASK, WAITING


class RoleError(ValueError):
    """Bad role settings or an unsupported role."""


# The only roles with a supplied routine in this branch. Identifier and
# Localiser have no routine, so they are refused.
SUPPORTED_ROLES = frozenset({RoleKind.EXPLORER, RoleKind.FINDER})
EXPLORER_TASKS = frozenset({TaskKind.EXPLORE_FRONTIER})
FINDER_TASKS = frozenset({TaskKind.SEARCH_ROOM, TaskKind.VERIFY_TARGET})
MODES = ("fixed", "dynamic")

# Lab fixture values (phase1_sim.BEHAVIOUR_LIMITS), not flight tuning. Only the
# speed, altitude band and clearance reach the executor through MotionLimits;
# dwell, pose age and position spread are stored but not applied here.
_LAB_ALTITUDE = AltitudeBand(0.5, 1.5, "map")
LAB_BEHAVIOURS = {
    "explorer-survey": BehaviourProfile("explorer-survey", "frontier-survey", 0.6, _LAB_ALTITUDE,
                                        0.4, 0.0, 1.0, 0.5),
    "finder-inspection": BehaviourProfile("finder-inspection", "room-inspection", 0.3,
                                          _LAB_ALTITUDE, 0.4, 1.0, 1.0, 0.5),
    "finder-verification": BehaviourProfile("finder-verification", "detailed-inspection", 0.3,
                                            _LAB_ALTITUDE, 0.4, 1.0, 1.0, 0.5),
}
# The lab has separate routines for inspecting a room and verifying a target.
LAB_TASK_BEHAVIOURS = {("finder-inspection", TaskKind.VERIFY_TARGET): "finder-verification"}
LAB_ROLE_PROFILES = {
    RoleKind.EXPLORER: RoleProfile("explorer", RoleKind.EXPLORER, "survey reachable frontiers",
                                   frozenset({Capability.WAYPOINT_FLIGHT}), EXPLORER_TASKS,
                                   "explorer-survey"),
    RoleKind.FINDER: RoleProfile("finder", RoleKind.FINDER,
                                 "inspect surveyed rooms and verify supplied leads",
                                 frozenset({Capability.WAYPOINT_FLIGHT, Capability.RGB_INSPECTION,
                                            Capability.TARGET_DETECTION}),
                                 FINDER_TASKS, "finder-inspection"),
}


@dataclass(frozen=True)
class RoleRules:
    """Settings for choosing roles.

    `mode` is "fixed" (each UAV keeps the role in `fixed_roles`) or "dynamic"
    (roles follow the waiting work, see choose_dynamic_roles).
    `inspection_backlog` is how many room inspections must be waiting before a
    free UAV is switched to routine Finder work while frontiers remain.
    `reserve_explorer` keeps one UAV exploring while a reachable frontier is left.
    `switch_penalty_s` is a ranking preference only: it is added to travel cost
    when picking which UAV becomes Finder. It is not a flight delay.
    """
    mode: str = "dynamic"
    fixed_roles: dict = field(default_factory=dict)  # UAV ID -> RoleKind, fixed mode only.
    inspection_backlog: int = 2
    reserve_explorer: bool = True
    switch_penalty_s: float = 0.0

    def __post_init__(self) -> None:
        if self.mode not in MODES:
            raise RoleError(f"Role mode must be one of {MODES}, not {self.mode!r}")
        backlog = self.inspection_backlog
        if isinstance(backlog, bool) or not isinstance(backlog, int) or backlog < 1:
            raise RoleError("inspection_backlog must be a whole number of at least 1")
        if not isinstance(self.reserve_explorer, bool):
            raise RoleError("reserve_explorer must be True or False")
        penalty = self.switch_penalty_s
        if (isinstance(penalty, bool) or not isinstance(penalty, (int, float))
                or not isfinite(penalty) or penalty < 0):
            raise RoleError("switch_penalty_s must be a finite, nonnegative number of seconds")
        for uav_id, role in self.fixed_roles.items():
            if not isinstance(uav_id, str) or not uav_id:
                raise RoleError("fixed_roles needs UAV IDs as keys")
            if role not in SUPPORTED_ROLES:
                raise RoleError(f"fixed role for {uav_id} is unsupported: {role}")
        if self.mode == "fixed" and not self.fixed_roles:
            raise RoleError("fixed mode needs at least one entry in fixed_roles")


@dataclass(frozen=True)
class RoleInputs:
    """What the role rule may look at in one round. All counts are waiting, unowned tasks.

    `finder_cost_s` holds, for each free UAV that can reach a waiting Finder task,
    its lowest planner travel cost to one (seconds). `reachable_frontiers` counts
    waiting frontier tasks eligible for at least one free UAV.
    """
    free_uavs: tuple
    applied_roles: dict  # UAV ID -> RoleKind last applied by the executor.
    finder_cost_s: dict
    reachable_frontiers: int
    inspection_backlog: int
    verifications: int
    busy_explorers: int  # Explorer attempts that are proposed, accepted or running.
    frontier_uavs: frozenset[str]  # Free UAVs that can take at least one frontier.


@dataclass(frozen=True)
class RoleChoice:
    """The role asked for one free UAV in one round. `role` None means no work is offered."""
    uav_id: str
    role: RoleKind | None
    reason: str


def choose_roles(rules: RoleRules, inputs: RoleInputs) -> list:
    """Return one RoleChoice per free UAV, sorted by UAV ID."""
    if rules.mode == "fixed":
        return choose_fixed_roles(rules, inputs)
    return choose_dynamic_roles(rules, inputs)


def choose_fixed_roles(rules: RoleRules, inputs: RoleInputs) -> list:
    """Baseline: every UAV keeps its configured role, whatever work is waiting."""
    choices = []
    for uav_id in sorted(inputs.free_uavs):
        role = rules.fixed_roles.get(uav_id)
        if role is None:
            choices.append(RoleChoice(uav_id, None, "no fixed role configured for this UAV"))
        else:
            choices.append(RoleChoice(uav_id, role, f"fixed role {role.value} from configuration"))
    return choices


def inspections_enabled(rules: RoleRules, backlog: int, reachable_frontiers: int) -> bool:
    return rules.mode == "fixed" or backlog >= rules.inspection_backlog or not reachable_frontiers


def finder_work(rules: RoleRules, inputs: RoleInputs) -> tuple:
    """How many Finder tasks the dynamic rule will staff now, and why.

    Verification tasks always count. Room inspections count only when the
    backlog reaches the threshold, or when no reachable frontier is left (so
    the final inspections are not starved).
    """
    count = inputs.verifications
    backlog = inputs.inspection_backlog
    if backlog >= rules.inspection_backlog:
        return count + backlog, f"inspection backlog {backlog} reached threshold {rules.inspection_backlog}"
    if backlog and inputs.reachable_frontiers == 0:
        return count + backlog, f"no reachable frontier left; {backlog} inspection(s) waiting"
    if count:
        return count, f"{count} verification task(s) waiting"
    return 0, f"inspection backlog {backlog} is below threshold {rules.inspection_backlog}"


def explorers_to_keep(rules: RoleRules, inputs: RoleInputs) -> int:
    """1 if a free UAV must stay Explorer to keep exploration going, else 0."""
    if not rules.reserve_explorer or inputs.reachable_frontiers == 0:
        return 0
    return 0 if inputs.busy_explorers else 1


def finder_order(rules: RoleRules, inputs: RoleInputs) -> list:
    """Free UAVs that can reach Finder work, cheapest first.

    A UAV whose applied role is something other than Finder gets the switch
    penalty added. A UAV with no applied role yet is not switching.
    """
    def cost(uav_id: str) -> tuple:
        applied = inputs.applied_roles.get(uav_id)
        switching = applied is not None and applied != RoleKind.FINDER
        return (inputs.finder_cost_s[uav_id] + (rules.switch_penalty_s if switching else 0.0), uav_id)
    candidates = [uav_id for uav_id in inputs.free_uavs if uav_id in inputs.finder_cost_s]
    return sorted(candidates, key=cost)


def choose_dynamic_roles(rules: RoleRules, inputs: RoleInputs) -> list:
    """Dynamic rule: staff waiting Finder work, keep one Explorer if needed, rest explore.

    1. Count the Finder tasks to staff (finder_work).
    2. Allow at most (free UAVs - explorers_to_keep) Finders.
    3. Pick Finders in finder_order. Every other free UAV is asked to explore.
    """
    wanted, work_reason = finder_work(rules, inputs)
    keep = explorers_to_keep(rules, inputs)
    limit = max(0, len(inputs.free_uavs) - keep)
    finders = []
    available_explorers = set(inputs.frontier_uavs)
    for uav_id in finder_order(rules, inputs):
        if len(finders) >= min(wanted, limit):
            break
        if keep and available_explorers == {uav_id}:
            continue
        finders.append(uav_id)
        available_explorers.discard(uav_id)
    choices = []
    for uav_id in sorted(inputs.free_uavs):
        if uav_id in finders:
            choices.append(RoleChoice(uav_id, RoleKind.FINDER, work_reason))
        elif (wanted and keep and uav_id in inputs.finder_cost_s
              and available_explorers == {uav_id}):
            choices.append(RoleChoice(uav_id, RoleKind.EXPLORER,
                                      "kept as Explorer: a reachable frontier is left and no other UAV is exploring"))
        elif inputs.reachable_frontiers:
            choices.append(RoleChoice(uav_id, RoleKind.EXPLORER,
                                      f"{inputs.reachable_frontiers} reachable frontier(s); {work_reason}"))
        else:
            current = inputs.applied_roles.get(uav_id)
            if current not in SUPPORTED_ROLES:
                current = RoleKind.EXPLORER
            choices.append(RoleChoice(uav_id, current,
                                      "no reachable work for a new role; keeps its current role"))
    return choices


def role_behaviour(role: RoleKind, task_kind: TaskKind,
                   profiles: dict, behaviours: dict, routines: dict) -> BehaviourProfile:
    """Find the behaviour registered for this exact role and task."""
    if role not in SUPPORTED_ROLES or role not in profiles:
        raise RoleError(f"role {role.value} has no supported routine in this branch")
    profile = profiles[role]
    if profile.kind != role or task_kind not in profile.allowed_task_types:
        raise RoleError(f"profile {profile.id} does not allow {task_kind.value} as {role.value}")
    default_id = profile.default_behaviour_profile_id
    behaviour_id = LAB_TASK_BEHAVIOURS.get((default_id, task_kind), default_id)
    behaviour = behaviours.get(behaviour_id)
    if behaviour is None:
        raise RoleError(f"role {role.value} names unknown behaviour {behaviour_id}")
    routine = routines.get(task_kind)
    if routine is None or behaviour.routine_id != routine.id:
        raise RoleError(f"behaviour {behaviour.id} uses routine {behaviour.routine_id}, "
                        f"which does not match the routine for {task_kind.value}")
    return behaviour


def compose_role_limits(behaviour: BehaviourProfile, hard: MotionLimits, constraints,
                        uav_id: str, now, clock_id: str) -> MotionLimits:
    """Combine a behaviour with executor limits and active speed/altitude restrictions.

    Uses the kernel's compose_limits: the lower speed, the overlap of the
    altitude bands and the larger clearance. Regional speed or altitude
    limits, another clock or an empty overlap are refused, not guessed.
    Keep-out and reservation restrictions are checked by the scheduler.
    """
    requested = MotionLimits(behaviour.max_speed_mps, behaviour.altitude_band,
                             behaviour.obstacle_clearance_m)
    limits = _compose(requested, hard, "executor limits")
    return apply_motion_restrictions(limits, constraints, uav_id, now, clock_id)


def apply_motion_restrictions(limits: MotionLimits, constraints, uav_id: str,
                              now: float, clock_id: str) -> MotionLimits:
    """Tighten proposal limits using the restrictions on this UAV."""
    for constraint in sorted(constraints, key=lambda c: c.id):
        if constraint.kind not in (ConstraintKind.MAX_SPEED, ConstraintKind.ALTITUDE_BAND):
            continue
        if constraint.applies_to_uav_ids and uav_id not in constraint.applies_to_uav_ids:
            continue
        if not _constraint_active(constraint, now, clock_id):
            continue
        if constraint.region_id is not None:
            raise RoleError(f"restriction {constraint.id} is regional; "
                            "regional speed/altitude limits are not supported")
        if constraint.kind == ConstraintKind.MAX_SPEED:
            limits = replace(limits, max_speed_mps=min(limits.max_speed_mps, constraint.max_speed_mps))
        else:
            band = MotionLimits(limits.max_speed_mps, constraint.altitude_band,
                                limits.minimum_clearance_m)
            limits = _compose(limits, band, f"restriction {constraint.id}")
    return limits


def _compose(request: MotionLimits, hard: MotionLimits, source: str) -> MotionLimits:
    try:
        return compose_limits(request, hard)
    except Refused as refusal:
        raise RoleError(f"behaviour conflicts with {source}: {refusal}") from refusal


def _constraint_active(constraint, now: float, clock_id: str) -> bool:
    """True if the restriction applies now. Another clock or non-live origin is refused."""
    if constraint.provenance.origin != EvidenceOrigin.OPERATIONAL:
        raise RoleError(f"restriction {constraint.id} is evaluation-only data")
    if constraint.valid_from.clock_id != clock_id:
        raise RoleError(f"restriction {constraint.id} time cannot be compared")
    if constraint.valid_from.seconds > now:
        return False
    return constraint.valid_until is None or constraint.valid_until.seconds > now


@dataclass(frozen=True)
class RoleRequest:
    """A role sent to the executor with one proposed attempt. Not applied yet."""
    uav_id: str
    role: RoleKind
    previous_role: RoleKind | None
    task_id: str
    attempt_id: str
    reason: str
    requested_at_s: float


@dataclass(frozen=True)
class AppliedRole:
    """The role whose routine the executor last confirmed it applied."""
    role: RoleKind
    task_id: str
    attempt_id: str
    applied_at_s: float


class RoleAssigner:
    """Chooses roles for free UAVs, then lets the TaskScheduler pick the tasks.

    Requested and applied roles are kept apart. `requests` holds roles that
    were proposed with an attempt but not yet applied. `applied` changes only
    when a kernel-accepted APPLIED report arrives for that attempt. A UAV with
    an unresolved attempt (including one that was asked to stop but has not
    confirmed it) keeps its role until the attempt is terminal.
    """

    def __init__(self, scheduler, rules: RoleRules, profiles: dict = None,
                 behaviours: dict = None) -> None:
        if not isinstance(rules, RoleRules):
            raise RoleError("RoleAssigner needs RoleRules")
        self.scheduler = scheduler
        self.rules = rules
        self.profiles = dict(LAB_ROLE_PROFILES if profiles is None else profiles)
        self.behaviours = dict(LAB_BEHAVIOURS if behaviours is None else behaviours)
        # The scheduler's own limits are treated as the executor's hard limits.
        self.hard_limits = scheduler.limits
        self.applied: dict = {}   # UAV ID -> AppliedRole.
        self.requests: dict = {}  # Attempt ID -> RoleRequest still waiting for the executor.

    def log(self, now: float, event: str, **details) -> None:
        """Role events go into the scheduler's log so there is one timeline."""
        self.scheduler.log(now, event, **details)

    def applied_role(self, uav_id: str) -> RoleKind | None:
        entry = self.applied.get(uav_id)
        return entry.role if entry else None

    def requested_role(self, uav_id: str) -> RoleKind | None:
        for request in self.requests.values():
            if request.uav_id == uav_id:
                return request.role
        return None

    # --- One scheduling round (ROLE-R1 to ROLE-R3) ---

    def assign(self, uavs, routes, constraints, now: float) -> list:
        """Choose roles for free UAVs, then run one scheduler round. Returns new attempt IDs."""
        uavs = list(uavs)
        routes = list(routes)
        constraints = tuple(constraints)
        free = self.free_uavs(uavs, now)
        limits_for = self.eligible_work(free, routes, constraints, now)
        eligible_routes = [r for r in routes if (r.task_id, r.uav_id) in limits_for]
        inputs = self.role_inputs(free, eligible_routes)
        choices = choose_roles(self.rules, inputs)
        allowed, reasons = {}, {}
        for choice in choices:
            self.log(now, "role_choice", uav=choice.uav_id, mode=self.rules.mode,
                     role=choice.role.value if choice.role else None,
                     applied=_name(self.applied_role(choice.uav_id)), reason=choice.reason)
            allowed[choice.uav_id] = _allowed_with(choice.role)
            reasons[choice.uav_id] = choice.reason
        if not inspections_enabled(self.rules, inputs.inspection_backlog, inputs.reachable_frontiers):
            limits_for = {pair: limits for pair, limits in limits_for.items()
                          if self.scheduler.tasks[pair[0]].task.kind != TaskKind.SEARCH_ROOM}
        attempts = self.scheduler.schedule(uavs, routes, constraints, now, allowed, limits_for)
        for attempt_id in attempts:
            self._record_request(attempt_id, reasons, now)
        return attempts

    def eligible_work(self, free, routes, constraints, now: float) -> dict:
        """Get checked motion limits for each task/UAV pair that can be offered."""
        free_by_id = {uav.id: uav for uav in free}
        limits = {}
        for route in routes:
            uav = free_by_id.get(route.uav_id)
            entry = self.scheduler.tasks.get(route.task_id)
            if uav is None or entry is None or entry.task.status not in WAITING:
                continue
            task = entry.task
            if self.scheduler.task_problem(entry):
                continue
            role = ROLE_FOR_TASK[task.kind]
            if (self.rules.mode == "fixed" and role != RoleKind.INVESTIGATOR
                    and role != self.rules.fixed_roles.get(uav.id)):
                continue
            if self.scheduler.pair_problem(task, uav, route, constraints, now):
                continue
            try:
                limits[(task.id, uav.id)] = self.limits_for(task, role, uav, constraints, now)
            except RoleError as refusal:
                self.log(now, "role_refused", uav=uav.id, task=task.id, role=role.value,
                         reason=str(refusal))
        return limits

    def limits_for(self, task, role: RoleKind, uav, constraints, now: float) -> MotionLimits:
        if role == RoleKind.INVESTIGATOR:
            return apply_motion_restrictions(self.hard_limits, constraints, uav.id, now,
                                             self.scheduler.clock_id)
        behaviour = role_behaviour(role, task.kind, self.profiles, self.behaviours, self.scheduler.routines)
        missing = self.profiles[role].required_capabilities - uav.capabilities
        if missing:
            raise RoleError("role needs capabilities: " + ", ".join(sorted(c.value for c in missing)))
        return compose_role_limits(behaviour, self.hard_limits, constraints, uav.id, now,
                                   self.scheduler.clock_id)

    def free_uavs(self, uavs, now: float) -> tuple:
        """UAVs with no unresolved attempt. Busy ones are logged as held (task boundary rule)."""
        free = []
        for uav in sorted(uavs, key=lambda u: u.id):
            owner = self.scheduler.active_attempt(uav_id=uav.id)
            if owner is None:
                problem = _availability_problem(uav)
                if problem is None:
                    free.append(uav)
                else:
                    self.log(now, "role_held", uav=uav.id, applied=_name(self.applied_role(uav.id)),
                             reason=problem)
                continue
            key = owner.proposal.key
            self.log(now, "role_held", uav=uav.id, applied=_name(self.applied_role(uav.id)),
                     requested=_name(self.requested_role(uav.id)), attempt=key.assignment,
                     phase=owner.phase.value,
                     reason="role changes wait until this attempt is finished or confirmed stopped")
        return tuple(free)

    def role_inputs(self, free, eligible_routes) -> RoleInputs:
        """Count reachable work using the pairs that passed the scheduler and profile checks."""
        frontier_tasks, frontier_uavs, inspections, verifications = set(), set(), set(), set()
        for route in eligible_routes:
            kind = self.scheduler.tasks[route.task_id].task.kind
            if kind == TaskKind.EXPLORE_FRONTIER:
                frontier_tasks.add(route.task_id)
                frontier_uavs.add(route.uav_id)
            elif kind == TaskKind.SEARCH_ROOM:
                inspections.add(route.task_id)
            elif kind == TaskKind.VERIFY_TARGET:
                verifications.add(route.task_id)

        finder_tasks = verifications
        if inspections_enabled(self.rules, len(inspections), len(frontier_tasks)):
            finder_tasks = inspections | verifications
        costs = {}
        for route in eligible_routes:
            if route.task_id in finder_tasks:
                best = costs.get(route.uav_id, route.travel_cost_s)
                costs[route.uav_id] = min(best, route.travel_cost_s)

        busy_explorers = sum(1 for e in self.scheduler.ledger
                             if e.phase in (Phase.PROPOSED, Phase.ACCEPTED, Phase.APPLIED)
                             and e.proposal.role == RoleKind.EXPLORER)
        return RoleInputs(
            free_uavs=tuple(u.id for u in free),
            applied_roles={uav_id: entry.role for uav_id, entry in self.applied.items()},
            finder_cost_s=costs,
            reachable_frontiers=len(frontier_tasks),
            inspection_backlog=len(inspections),
            verifications=len(verifications),
            busy_explorers=busy_explorers,
            frontier_uavs=frozenset(frontier_uavs),
        )

    def _record_request(self, attempt_id: str, reasons: dict, now: float) -> None:
        execution = self.scheduler.ledger[self.scheduler.find_attempt(attempt_id)]
        key = execution.proposal.key
        previous = self.applied_role(key.uav)
        request = RoleRequest(key.uav, execution.proposal.role, previous, key.task, attempt_id,
                              reasons.get(key.uav, ""), now)
        self.requests[attempt_id] = request
        limits = execution.proposal.limits
        self.log(now, "role_requested", uav=key.uav, task=key.task, attempt=attempt_id,
                 role=request.role.value, applied=_name(previous),
                 change=previous != request.role, reason=request.reason,
                 max_speed_mps=limits.max_speed_mps,
                 altitude_m=(limits.altitude.minimum_m, limits.altitude.maximum_m))

    # --- Executor feedback (ROLE-R4) ---

    def receive_report(self, report, now: float) -> str:
        """Pass a report to the scheduler, then update the applied role only if it was applied."""
        index = self.scheduler.find_attempt(report.key.assignment)
        before = self.scheduler.ledger[index] if index is not None else None
        result = self.scheduler.receive_report(report, now)
        if before is not None:
            self._follow_attempt(before, self.scheduler.ledger[index], now)
        return result

    def _follow_attempt(self, before, after, now: float) -> None:
        key = after.proposal.key
        request = self.requests.get(key.assignment)
        if request is None:
            return
        if before.applied_at is None and after.applied_at is not None:
            del self.requests[key.assignment]
            previous = self.applied_role(key.uav)
            self.applied[key.uav] = AppliedRole(request.role, key.task, key.assignment, now)
            self.log(now, "role_applied", uav=key.uav, task=key.task, attempt=key.assignment,
                     role=request.role.value, previous=_name(previous),
                     change=previous != request.role, phase=after.phase.value,
                     reason=request.reason)
        elif after.phase in TERMINAL:
            del self.requests[key.assignment]
            self.log(now, "role_request_closed", uav=key.uav, task=key.task,
                     attempt=key.assignment, requested=request.role.value,
                     applied=_name(self.applied_role(key.uav)),
                     reason=f"attempt {after.phase.value} before the executor applied it")


def _availability_problem(uav) -> str | None:
    """Why a UAV without a ledger attempt still cannot take a new role, or None."""
    if uav.health != HealthStatus.OPERATIONAL:
        return f"not choosing a role: health is {uav.health.value}"
    if uav.active_assignment_id is not None:
        return f"not choosing a role: UAV reports active assignment {uav.active_assignment_id}"
    if uav.execution_state != ExecutionState.IDLE:
        return f"not choosing a role: UAV execution state is {uav.execution_state.value}"
    return None


def _allowed_with(role: RoleKind | None) -> frozenset:
    """Roles a UAV may be offered tasks for this round.

    Investigator tasks keep the scheduler's fixed table; choosing when to
    investigate belongs to the risk feature, so this module does not block them.
    """
    allowed = {RoleKind.INVESTIGATOR}
    if role is not None:
        allowed.add(role)
    return frozenset(allowed)


def _name(role: RoleKind | None) -> str | None:
    return role.value if role else None
