"""Explorer/Finder role choice on top of the task scheduler.

Local Python only. The scheduler in task_assignment.py still picks which UAV
gets which task. This module only decides which kind of work each free UAV
should be offered next (Explorer or Finder), and why. See ROLE_ASSIGNMENT.md.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from math import isfinite

from mission_models import RoleKind, TaskKind


class RoleError(ValueError):
    """Bad role settings or an unsupported role."""


# The only roles with a supplied routine in this branch. Identifier and
# Localiser have no routine, so they are refused.
SUPPORTED_ROLES = frozenset({RoleKind.EXPLORER, RoleKind.FINDER})
EXPLORER_TASKS = frozenset({TaskKind.EXPLORE_FRONTIER})
FINDER_TASKS = frozenset({TaskKind.SEARCH_ROOM, TaskKind.VERIFY_TARGET})
MODES = ("fixed", "dynamic")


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
    waiting frontier tasks with a valid route for at least one UAV.
    """
    free_uavs: tuple
    applied_roles: dict  # UAV ID -> RoleKind last applied by the executor.
    finder_cost_s: dict
    reachable_frontiers: int
    inspection_backlog: int
    verifications: int
    busy_explorers: int  # Unresolved Explorer attempts.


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
    finders = finder_order(rules, inputs)[:min(wanted, limit)]
    choices = []
    for uav_id in sorted(inputs.free_uavs):
        if uav_id in finders:
            choices.append(RoleChoice(uav_id, RoleKind.FINDER, work_reason))
        elif wanted and len(finders) < wanted and keep and uav_id in inputs.finder_cost_s:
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
