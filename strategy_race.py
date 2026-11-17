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


class RaceMission:
    """One mock mission: steps the clock, plays the executor and the mock world."""

    def __init__(self, settings: StrategySettings, scenario: Scenario, switch_s: float) -> None:
        self.settings = settings
        self.scenario = scenario
        self.switch_s = switch_s
        run = f"race-{scenario.key}"
        self.scheduler = TaskScheduler(run, MAP, LAB_ROUTINES, HARD_LIMITS, PLANNER, EVIDENCE)
        self.assigner = RoleAssigner(self.scheduler, role_rules(settings))
        self.risks = RiskRegister(self.scheduler, authorised_operators=(OPERATOR,))
        self.due = []  # (time, attempt ID, report kind) the mock executor will send.
        self.sent = {}
        self.stopping = set()  # Attempts whose cancel answer is already planned.
        self.found = 0  # Tasks created so far, for the "order found" priority.
        self.lost_since = None  # Time the lost UAV stopped reporting, while it is out of contact.
        self.incident_id = None
        self.blocked_risk = None
        self.outcome = None
        self.ended_at_s = None
        for room in FIRST_FRONTIERS:
            self.add_task(TaskKind.EXPLORE_FRONTIER, room, 0.0)

    # --- Mock search producer ---
    def add_task(self, kind: TaskKind, room: str, now: float) -> None:
        task_id = ("frontier-" if kind == TaskKind.EXPLORE_FRONTIER else "search-") + room
        # nearest_task_first: equal priority, so the scheduler ranks by travel cost.
        # Otherwise the oldest task has the smallest number and goes first.
        priority = 1 if self.settings.nearest_task_first else self.found
        self.found += 1
        if kind == TaskKind.EXPLORE_FRONTIER:
            goal, needs = Goal(region_id=room), frozenset({Capability.WAYPOINT_FLIGHT})
            done = Condition(f"{task_id}-done", CheckKind.FRONTIER_DONE, task_id)
        else:
            goal, needs = Goal(region_id=room, viewpoint_ids=(f"{room}-view",)), INSPECTION
            done = Condition(f"{task_id}-views", CheckKind.VIEWPOINTS_INSPECTED, task_id,
                             required_ids=(f"{room}-view",))
        task = Task(id=task_id, kind=kind, goal=goal, priority=priority, required_capabilities=needs,
                    preconditions=(), ongoing_guards=(), completion_criteria=(done,),
                    created=Provenance("mock-search-planner", self.stamp(now), 1), max_attempts=3)
        self.scheduler.add_task(task, now)

    def stamp(self, seconds: float) -> Stamp:
        return self.scheduler.stamp(seconds)

    # --- Mock fleet and planner ---
    def fleet(self, now: float) -> list:
        uavs = []
        for uav_id in FLEET:
            seen, health = now, HealthStatus.OPERATIONAL
            if uav_id == self.scenario.lost_uav and self.lost_since is not None:
                seen, health = self.lost_since, HealthStatus.COMMUNICATION_LOST
            pose = PoseEstimate(Point3(0.0, 0.0, 1.0), (0.0, 0.0, 0.0, 1.0), "map",
                                Provenance("mock-localiser", self.stamp(seen), 1))
            uavs.append(UAV(uav_id, INSPECTION, health, ExecutionState.IDLE,
                            Provenance(f"mock-{uav_id}-status", self.stamp(seen), 1),
                            pose_estimate=pose))
        return uavs

    def routes(self, now: float) -> list:
        routes = []
        for task_id in sorted(self.scheduler.tasks):
            room = self.scheduler.tasks[task_id].task.goal.region_id
            for uav_id in FLEET:
                cost = travel_s(uav_id, room, self.scenario.timing_seed)
                routes.append(RouteResult(task_id, uav_id, True, cost, MAP, self.stamp(now), PLANNER,
                                          region_ids=(f"door-{room}",)))
        return routes

    # --- Mock world events from the fixture ---
    def apply_scenario(self, now: float) -> None:
        s = self.scenario
        if s.blocked_door and now == s.blocked_at_s:
            report = RiskReport("blocked_doorway", s.blocked_door, MAPPING, f"mock-scan:{now}",
                                self.stamp(now), "mock debris in doorway")
            self.blocked_risk = risk_id_for(report)
            self.risks.open_restriction(report, now)
        if self.blocked_risk and now == s.cleared_at_s:
            self.risks.clear_restriction(Clearance(self.blocked_risk, s.blocked_door, MAPPING,
                                                   f"mock-scan:{now}", self.stamp(now),
                                                   "mock doorway cells free"), now)
        if s.lost_uav and now == s.lost_at_s:
            self.lose_contact(now)
        if self.lost_since is not None and now == s.restored_at_s:
            self.lost_since = None
            self.risks.contact_restored(s.lost_uav, now)
        if self.incident_id and now == s.operator_clears_at_s:
            self.risks.confirm_by_operator(OperatorConfirmation(
                f"mock-op:{now}", OPERATOR, self.stamp(now), "mock: UAV checked and area clear",
                self.incident_id), now)

    def lose_contact(self, now: float) -> None:
        uav_id = self.scenario.lost_uav
        owner = self.scheduler.active_attempt(uav_id=uav_id)
        region = "base"
        if owner is not None:
            region = self.scheduler.tasks[owner.proposal.key.task].task.goal.region_id
        self.lost_since = now
        self.incident_id = self.risks.contact_lost(uav_id, region, now)
        # Reports the UAV had not sent yet are lost with the link.
        self.due = [item for item in self.due if self.uav_of(item[1]) != uav_id]

    def uav_of(self, attempt_id: str) -> str:
        return self.scheduler.ledger[self.scheduler.find_attempt(attempt_id)].proposal.key.uav

    # --- Mock executor ---
    def plan_reports(self, attempt_id: str, now: float) -> None:
        """Accept, apply after any role switch time, then succeed after travel and work."""
        execution = self.scheduler.ledger[self.scheduler.find_attempt(attempt_id)]
        key, kind = execution.proposal.key, execution.proposal.task_kind
        applied = self.assigner.applied_role(key.uav)
        switching = applied is not None and applied != execution.proposal.role
        start = now + STEP_S + (self.switch_s if switching else 0.0)
        room = self.scheduler.tasks[key.task].task.goal.region_id
        done = start + travel_s(key.uav, room, self.scenario.timing_seed) + WORK_S[kind]
        self.due += [(now + STEP_S, attempt_id, ReportKind.ACCEPTED),
                     (start, attempt_id, ReportKind.APPLIED),
                     (done, attempt_id, ReportKind.SUCCEEDED)]

    def answer_cancels(self, now: float) -> None:
        """A UAV in contact confirms a requested stop on the next step."""
        for execution in self.scheduler.ledger:
            attempt_id = execution.proposal.key.assignment
            if execution.phase != Phase.CANCEL_REQUESTED or attempt_id in self.stopping:
                continue
            if execution.proposal.key.uav == self.scenario.lost_uav and self.lost_since is not None:
                continue
            self.stopping.add(attempt_id)
            self.due = [item for item in self.due if item[1] != attempt_id]
            self.due.append((now + STEP_S, attempt_id, ReportKind.CANCELLED))

    def send(self, attempt_id: str, kind: ReportKind, now: float) -> None:
        execution = self.scheduler.ledger[self.scheduler.find_attempt(attempt_id)]
        if kind == ReportKind.SUCCEEDED:
            self.record_evidence(execution, now)
        self.sent[attempt_id] = self.sent.get(attempt_id, 0) + 1
        quiescent = kind in (ReportKind.SUCCEEDED, ReportKind.CANCELLED)
        report = Report(execution.proposal.key, self.sent[attempt_id], kind, self.stamp(now), quiescent)
        if self.assigner.receive_report(report, now) == "succeeded":
            self.after_success(execution.proposal.key.task, now)

    def record_evidence(self, execution, now: float) -> None:
        task = self.scheduler.tasks[execution.proposal.key.task].task
        attempt = execution.proposal.key.assignment
        if task.kind == TaskKind.EXPLORE_FRONTIER:
            self.scheduler.record_evidence(attempt, FactKind.FRONTIER_DONE, BooleanValue(True),
                                           MAPPING, now, now)
        else:
            self.scheduler.record_evidence(attempt, FactKind.VIEWS_DONE,
                                           ViewsValue(frozenset(task.goal.viewpoint_ids)),
                                           "mock-search", now, now)

    def after_success(self, task_id: str, now: float) -> None:
        """Mock search producer: a surveyed room becomes an inspection task."""
        task = self.scheduler.tasks[task_id].task
        if task.kind != TaskKind.EXPLORE_FRONTIER:
            return
        room = task.goal.region_id
        self.add_task(TaskKind.SEARCH_ROOM, room, now)
        if room in REVEALS:
            self.add_task(TaskKind.EXPLORE_FRONTIER, REVEALS[room], now)

    # --- Ending ---
    def inspected(self) -> int:
        return sum(1 for e in self.scheduler.tasks.values()
                   if e.task.kind == TaskKind.SEARCH_ROOM and e.task.status == TaskStatus.COMPLETED)

    def check_end(self, now: float) -> str | None:
        """completed needs every room inspected and no unresolved incident."""
        if any(e.task.status == TaskStatus.FAILED for e in self.scheduler.tasks.values()):
            return "failed"
        if self.inspected() == len(ROOMS) and not self.risks.unresolved_incident_ids():
            return "completed"
        if now >= self.scenario.deadline_s:
            return "timed_out"
        return None

    def run(self, cancel: Event | None = None) -> "RaceMission":
        now = 0.0
        while self.outcome is None:
            if cancel is not None and cancel.is_set():
                raise InterruptedError("race stopped")
            self.apply_scenario(now)
            self.answer_cancels(now)
            for item in sorted(i for i in self.due if i[0] <= now):
                self.due.remove(item)
                self.send(item[1], item[2], now)
            self.outcome = self.check_end(now)
            if self.outcome is None:
                for attempt_id in self.assigner.assign(self.fleet(now), self.routes(now),
                                                       self.risks.active_constraints(), now):
                    self.plan_reports(attempt_id, now)
                now += STEP_S
        self.ended_at_s = now
        self.risks.closeout_report(now)
        return self


def race_result(mission: RaceMission) -> dict:
    """The facts used for scoring, plus enough detail to explain them."""
    events = mission.scheduler.events
    applied = [e for e in events if e["event"] == "role_applied"]
    return {
        "scenario": mission.scenario.key,
        "outcome": mission.outcome,
        "elapsed_s": mission.ended_at_s,
        "inspected": mission.inspected(),
        "required": len(ROOMS),
        "unresolved_incidents": mission.risks.unresolved_incident_ids(),
        "role_changes": sum(1 for e in applied if e["previous"] and e["change"]),
        "attempts": len(mission.scheduler.ledger),
        "cancelled": sum(1 for e in events if e["event"] == "cancellation_requested"),
    }


def is_success(run: dict) -> bool:
    return run["outcome"] == "completed" and not run["unresolved_incidents"]


def race(settings: StrategySettings, scenario: Scenario, switch_s: float,
         cancel: Event | None = None) -> dict:
    return race_result(RaceMission(settings, scenario, switch_s).run(cancel))


def race_trace(settings: StrategySettings, scenario: Scenario, switch_s: float,
               cancel: Event | None = None) -> dict:
    """Keep the same race result and its event timeline for a generation replay."""
    mission = RaceMission(settings, scenario, switch_s).run(cancel)
    return {"strategy": asdict(settings), "result": race_result(mission),
            "events": mission.scheduler.events}


def evaluate(settings: StrategySettings, scenarios: list, switch_s: float,
             cancel: Event | None = None) -> dict:
    """Race one strategy on every scenario, in the given order, and summarise."""
    runs = [race(settings, scenario, switch_s, cancel) for scenario in scenarios]
    times = [run["elapsed_s"] for run in runs if is_success(run)]
    return {"strategy": asdict(settings), "runs": runs, "successes": len(times),
            "mean_elapsed_s": mean(times) if times else None,
            "role_changes": sum(run["role_changes"] for run in runs)}


def rank(score: dict) -> tuple:
    """Sort key, smaller is better: more successes, then less time, then fewer role changes.

    A run only counts as a success when it completed with no unresolved
    incident, so a fast run that failed, timed out or left an incident open
    can never beat a slower resolved one.
    """
    time = score["mean_elapsed_s"]
    return (-score["successes"], float("inf") if time is None else time, score["role_changes"])
