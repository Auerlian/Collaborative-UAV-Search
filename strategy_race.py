"""Race one strategy setting through a seeded mock search and score the result.

A race is the team's own TaskScheduler, RoleAssigner and RiskRegister running
against a mock executor on the four-room lab graph. Only the five supported
strategy settings change between strategies. Room layout, travel times, role
switch time, blocked doorways, lost contact and operator answers come from the
scenario fixture, so every strategy faces the same conditions.

Every UAV status, route, timing, report and operator answer here is a mock.
Nothing talks to ROS, Gazebo or a real UAV. See STRATEGY_RACE.md.
"""
from __future__ import annotations

from dataclasses import asdict, dataclass, replace
from random import Random
from statistics import mean
from threading import Event

from coordination_kernel import (
    BooleanValue, FactKind, MapRef, MotionLimits, Phase, Report, ReportKind, ViewsValue,
)
from mission_models import (
    AltitudeBand, Capability, CheckKind, Condition, ExecutionState, Goal, HealthStatus, Point3,
    PoseEstimate, Provenance, RoleKind, Stamp, Task, TaskKind, TaskStatus, UAV,
)
from risk_management import Clearance, OperatorConfirmation, RiskRegister, RiskReport, risk_id_for
from role_assignment import RoleAssigner, RoleRules
from task_assignment import LAB_ROUTINES, RouteResult, TaskScheduler

# Bump MODEL_VERSION when the mock mission, fixtures or scoring change, so old
# saved runs are not continued as if they were comparable.
MODEL_VERSION = "four-room-mock-v1"
OBJECTIVE = "inspect all four rooms with no unresolved incident; then least elapsed time; then fewest role changes"

# The only settings a strategy may change, with their allowed values.
GENES = {
    "inspection_backlog": (1, 2, 3, 4),
    "nearest_task_first": (False, True),
    "fixed_finder": (False, True),
    "reserve_explorer": (False, True),
    "switch_penalty_s": (0, 1, 3),
}

MAP = MapRef("race-map", 1, "map")
HARD_LIMITS = MotionLimits(0.6, AltitudeBand(0.5, 1.5, "map"), 0.4)  # Mock executor limits from the lab.
PLANNER = "mock-route-planner"
MAPPING = "mock-mapping"
OPERATOR = "mock-operator"
EVIDENCE = {FactKind.VIEWS_DONE: "mock-search", FactKind.FRONTIER_DONE: MAPPING}
INSPECTION = frozenset({Capability.WAYPOINT_FLIGHT, Capability.RGB_INSPECTION,
                        Capability.TARGET_DETECTION})
FLEET = ("uav-1", "uav-2", "uav-3")
ROOMS = ("hall", "gallery", "office", "store")
FIRST_FRONTIERS = ("hall", "gallery", "office")
REVEALS = {"hall": "store"}  # Surveying the hall reveals a frontier into the store.
FIXED_ROLES = {"uav-1": RoleKind.EXPLORER, "uav-2": RoleKind.FINDER, "uav-3": RoleKind.EXPLORER}

# Mock timings in seconds.
STEP_S = 0.5
WORK_S = {TaskKind.EXPLORE_FRONTIER: 2.0, TaskKind.SEARCH_ROOM: 3.0}
DEADLINE_S = 60.0


@dataclass(frozen=True)
class StrategySettings:
    """One strategy: a name and the five supported settings.

    `inspection_backlog`: waiting room inspections needed before a free UAV is
    switched to Finder while frontiers remain. `nearest_task_first`: True gives
    tasks of one kind equal priority, so the scheduler's travel-cost tiebreak
    picks the nearest; False keeps them in the order they were found.
    `fixed_finder`: uav-2 is always Finder and the others always Explorer.
    `reserve_explorer`: keep one UAV exploring while a frontier is reachable.
    `switch_penalty_s`: seconds added to travel cost when ranking a UAV that
    would have to change role. It is a ranking preference, not a flight delay.
    """
    name: str = "Dynamic roles"
    inspection_backlog: int = 2
    nearest_task_first: bool = False
    fixed_finder: bool = False
    reserve_explorer: bool = True
    switch_penalty_s: int = 1


FIXED_BASELINE = StrategySettings("Fixed roles", fixed_finder=True)
DYNAMIC_BASELINE = StrategySettings("Dynamic roles")


def parse_settings(data: dict) -> StrategySettings:
    """Check a settings dict from a file or a person. Unknown fields and values are refused."""
    if not isinstance(data, dict):
        raise ValueError("Strategy settings must be a JSON object")
    unknown = set(data) - set(GENES) - {"name"}
    if unknown:
        raise ValueError("Unsupported strategy fields: " + ", ".join(sorted(unknown)))
    name = data.get("name", "Custom")
    if not isinstance(name, str) or not name.strip() or len(name) > 80:
        raise ValueError("Strategy name must be text up to 80 characters")
    for key, allowed in GENES.items():
        if key not in data:
            continue
        value = data[key]
        # type() check so True is not accepted as 1 and 1 is not accepted as True.
        if type(value) is not type(allowed[0]) or value not in allowed:
            raise ValueError(f"{key} must be one of {list(allowed)}, not {value!r}")
    values = dict(data)
    values["name"] = name
    return replace(DYNAMIC_BASELINE, **values)


def genome(settings: StrategySettings) -> tuple:
    """The settings without the name. Two strategies with the same genome race the same.

    With fixed_finder the role rule ignores the backlog, Explorer reserve and
    switch penalty, so those are replaced by the defaults. This stops the
    search spending races on settings that cannot behave differently.
    """
    if settings.fixed_finder:
        settings = replace(DYNAMIC_BASELINE, nearest_task_first=settings.nearest_task_first,
                           fixed_finder=True)
    return tuple(getattr(settings, key) for key in GENES)


def role_rules(settings: StrategySettings) -> RoleRules:
    """Turn the settings into the role feature's own RoleRules."""
    if settings.fixed_finder:
        return RoleRules("fixed", dict(FIXED_ROLES))
    return RoleRules("dynamic", inspection_backlog=settings.inspection_backlog,
                     reserve_explorer=settings.reserve_explorer,
                     switch_penalty_s=float(settings.switch_penalty_s))


@dataclass(frozen=True)
class Scenario:
    """Fixture for one race. Times are simulation seconds; None means "never".

    `timing_seed` 0 keeps the base travel table. Any other value adds a
    repeatable 0-2 s to each UAV/room travel time.
    `blocked_door` is closed by a mock mapping report at `blocked_at_s` and
    cleared by fresh mapping evidence at `cleared_at_s`.
    `lost_uav` stops reporting at `lost_at_s` and talks again at
    `restored_at_s`. The mock operator confirms recovery at
    `operator_clears_at_s`; until then the incident is unresolved.
    `deadline_s` is the mock mission time limit (for example battery). A run
    still going at that time is timed_out.
    """
    name: str
    timing_seed: int = 0
    blocked_door: str | None = None
    blocked_at_s: float = 0.0
    cleared_at_s: float | None = None
    lost_uav: str | None = None
    lost_at_s: float = 0.0
    restored_at_s: float | None = None
    operator_clears_at_s: float | None = None
    deadline_s: float = DEADLINE_S

    @property
    def key(self) -> str:
        return f"{self.name}/{self.timing_seed}"


SCENARIOS = {
    "nominal": Scenario("nominal"),
    "blocked": Scenario("blocked", blocked_door="door-gallery", blocked_at_s=2.0, cleared_at_s=10.0),
    "offline": Scenario("offline", lost_uav="uav-2", lost_at_s=4.0, restored_at_s=7.0,
                        operator_clears_at_s=9.0),
    # Validation scenarios: different doors and UAVs from the development set.
    # The 31 s limit is a fixture value chosen so the example can show a lost
    # success. It is not a measured battery life.
    "store-blocked": Scenario("store-blocked", blocked_door="door-store", blocked_at_s=4.0,
                              cleared_at_s=16.0, deadline_s=31.0),
    "explorer-lost": Scenario("explorer-lost", lost_uav="uav-3", lost_at_s=3.0, restored_at_s=6.0,
                              operator_clears_at_s=12.0),
    # Diagnostic only: the operator never answers, so nobody can succeed.
    "unrecovered": Scenario("unrecovered", lost_uav="uav-1", lost_at_s=5.0),
}


def fixture(name: str, timing_seed: int) -> Scenario:
    if name not in SCENARIOS:
        raise ValueError(f"Unknown scenario {name!r}")
    return replace(SCENARIOS[name], timing_seed=timing_seed)


def travel_s(uav_id: str, room: str, timing_seed: int) -> float:
    """Mock planner cost: the role example's table plus a repeatable seeded extra."""
    base = 1.0 + (FLEET.index(uav_id) + ROOMS.index(room)) % 3
    if timing_seed == 0:
        return base
    # A string seed gives the same numbers on every machine and Python run.
    return base + Random(f"{timing_seed}:{uav_id}:{room}").randrange(3)
