"""Fast mission simulation on a test map, with a mission control that assigns roles, risk profiles and tasks.

A fleet plan is mission control's policy:

- a library of risk profiles (flight behaviour + hazard tolerance): speed, wall/furniture clearance, observation
  dwell per viewpoint, the highest hazard level a drone will enter, and the battery share kept in reserve for the
  flight home. Profiles are ranked from cautious to bold by `boldness`;
- each drone's starting role and profile. An explorer peeks through unexplored doorways to reveal rooms; a finder
  searches rooms viewpoint by viewpoint (and enters unexplored rooms when nothing known is left); an investigator
  goes to crashed drones (an unresolved crash closes its room and is penalised);
- control rules that change roles and profiles during the mission (see ControlRules): hand explorers over to
  searching, send the nearest drone to a crash, let idle investigators search, escalate to a bolder profile when
  hazards block the remaining rooms late in the mission, switch to the most cautious profile on low battery, and
  stop entering a hazard level after a crash in it. Every decision is logged with its reason;
- a task policy: how strongly travel time counts when picking the next room, whether small rooms go first, and
  whether idle drones re-search rooms where a target may have been missed.

The model (all constants below, in seconds and metres):
- travel along the shortest open-door route at the drone's speed, slowing to DOOR_PASS_S through each doorway;
- a room search takes ceil(area / VIEW_AREA_M2) + furniture // 3 viewpoints, each `dwell` plus a short move;
- a target is seen with a probability that rises with dwell, falls with speed (motion blur), and for targets next
  to or hidden in furniture falls with clearance (the drone cannot get close enough);
- crashes: in hazard rooms at a rate that grows with level and speed; near furniture per viewpoint, growing with
  speed and clutter and falling with clearance; in doorways, growing with speed;
- battery: drain per second grows with speed squared; a drone heads home when its charge minus the reserve no
  longer covers the estimated flight home, and the real flight home can cost up to RETURN_NOISE more.

Everything a drone learns or changes (a revealed room, a finished search, a found target, a crash, a released
room) takes effect at the time it happens: other drones decide only on what has happened by their decision time.

Random outcomes are keyed by the event (map, target, visit, drone, room...), not drawn in sequence, so two plans
that do the same thing on the same map meet the same luck: comparisons between plans are fair.
"""
from __future__ import annotations

from dataclasses import asdict, dataclass, field
import hashlib
import heapq
import math

ROLES = ("explorer", "finder", "investigator")
DEADLINE_S = 900.0
BATTERY = 1200.0             # energy units; drain per second is 1 + 0.8 * speed^2
DOOR_PASS_S = 2.5
PEEK_S = 3.0
INVESTIGATE_S = 15.0
VIEW_AREA_M2 = 7.0
RETURN_NOISE = (0.9, 1.35)
MISSED_TARGET_S = 300.0      # score penalty per target not found by the deadline
LOST_DRONE_S = 300.0
UNRESOLVED_INCIDENT_S = 150.0
COVER_BASE = {"open": 0.97, "near": 0.85, "hidden": 0.6}

# Allowed gene ranges (low, high) for risk profiles and the fleet policy.
RISK_RANGES = {"speed_mps": (0.3, 1.2), "clearance_m": (0.15, 0.7), "dwell_s": (0.3, 4.0),
               "hazard_tolerance": (0, 3), "battery_reserve": (0.0, 0.4), "transit_mps": (0.3, 1.5)}
POLICY_RANGES = {"distance_weight": (0.0, 2.0), "small_room_first": (0.0, 2.0)}
RULE_RANGES = {"escalate_after": (0.2, 1.0), "max_escalations": (0, 3), "low_battery": (0.0, 0.5)}
CRASH_RESPONSES = ("dedicated", "nearest")
MAX_PROFILES = 3
ESCALATION_GAP_S = 30.0


@dataclass(frozen=True)
class RiskProfile:
    speed_mps: float            # searching: between viewpoints in a room (detection blur, furniture risk)
    clearance_m: float
    dwell_s: float
    hazard_tolerance: int
    battery_reserve: float
    transit_mps: float | None = None   # travelling between rooms, home, peeks, investigations (None: speed_mps)

    @property
    def travel_mps(self) -> float:
        """Speed between rooms: transit_mps, or speed_mps for profiles from before transit was evolved."""
        return self.speed_mps if self.transit_mps is None else self.transit_mps


def boldness(risk: RiskProfile) -> float:
    """0 (most cautious) to 1 (boldest): mean of speed, hazard tolerance, low clearance and low reserve."""
    r = RISK_RANGES

    def norm(name, value):
        lo, hi = r[name]
        return (value - lo) / (hi - lo)
    return (norm("speed_mps", risk.speed_mps) + norm("transit_mps", risk.travel_mps)
            + norm("hazard_tolerance", risk.hazard_tolerance)
            + 1 - norm("clearance_m", risk.clearance_m) + 1 - norm("battery_reserve", risk.battery_reserve)) / 5


@dataclass(frozen=True)
class DronePlan:
    role: str
    profile: int             # index into FleetPlan.profiles: the drone's starting risk profile


@dataclass(frozen=True)
class ControlRules:
    """How mission control changes roles and risk profiles during a mission."""
    explorer_handover: bool = True          # an explorer with no doorway left to explore becomes a finder
    crash_response: str = "dedicated"       # dedicated: only investigators go; nearest: the nearest drone goes
    idle_investigators_search: bool = True  # investigators search while no crash needs them (else they hover)
    escalate_after: float = 1.0             # share of the deadline after which hazards may be escalated (1 = never)
    max_escalations: int = 0                # how many times a drone may be moved to a bolder profile
    low_battery: float = 0.0                # battery share below which a drone goes to the most cautious profile
    crash_caution: bool = False             # after a crash in a hazard room, nobody enters that level again


@dataclass(frozen=True)
class FleetPolicy:
    distance_weight: float = 1.0
    small_room_first: float = 1.0
    research: bool = True


@dataclass(frozen=True)
class FleetPlan:
    drones: tuple
    profiles: tuple
    policy: FleetPolicy = FleetPolicy()
    rules: ControlRules = ControlRules()

    def __post_init__(self):
        if not 1 <= len(self.profiles) <= MAX_PROFILES:
            raise ValueError(f"a plan needs 1 to {MAX_PROFILES} risk profiles")
        for d in self.drones:
            if d.role not in ROLES:
                raise ValueError(f"unknown role {d.role!r}")
            if not 0 <= d.profile < len(self.profiles):
                raise ValueError("a drone's profile must be one of the plan's profiles")
        if self.rules.crash_response not in CRASH_RESPONSES:
            raise ValueError(f"crash_response must be one of {', '.join(CRASH_RESPONSES)}")

    def to_dict(self) -> dict:
        return {"drones": [asdict(d) for d in self.drones], "profiles": [asdict(p) for p in self.profiles],
                "policy": asdict(self.policy), "rules": asdict(self.rules)}

    @staticmethod
    def from_dict(data: dict) -> "FleetPlan":
        return FleetPlan(tuple(DronePlan(d["role"], int(d["profile"])) for d in data["drones"]),
                         tuple(RiskProfile(**p) for p in data["profiles"]),
                         FleetPolicy(**data.get("policy", {})), ControlRules(**data.get("rules", {})))


def fixed_plan(assignments, policy: FleetPolicy = FleetPolicy(), rules: ControlRules = ControlRules()) -> FleetPlan:
    """A plan from [(role, RiskProfile), ...] per drone: each distinct profile goes into the library once."""
    profiles = []
    drones = []
    for role, risk in assignments:
        if risk not in profiles:
            profiles.append(risk)
        drones.append(DronePlan(role, profiles.index(risk)))
    return FleetPlan(tuple(drones), tuple(profiles), policy, rules)


def chance(*key) -> float:
    """A uniform number in [0, 1) fixed by the key: the same event always gets the same draw."""
    digest = hashlib.blake2b(repr(key).encode(), digest_size=8).digest()
    return int.from_bytes(digest, "big") / 2 ** 64


def drain(speed: float) -> float:
    return 1.0 + 0.8 * speed * speed


def detection(cover: str, risk: RiskProfile) -> float:
    """Chance that one search of a room sees a target with this cover."""
    dwell = 1.0 - math.exp(-risk.dwell_s / 0.8)
    blur = 1.0 if risk.speed_mps <= 0.6 else math.exp(-(risk.speed_mps - 0.6) * 1.0)
    if cover == "near":
        reach = min(1.0, max(0.3, (0.8 - risk.clearance_m) / 0.5))
    elif cover == "hidden":
        reach = min(1.0, max(0.15, (0.6 - risk.clearance_m) / 0.4))
    else:
        reach = 1.0
    return COVER_BASE[cover] * dwell * blur * reach


def viewpoints(room) -> int:
    return math.ceil(room.area / VIEW_AREA_M2) + room.furniture // 3


def search_seconds(room, risk: RiskProfile) -> float:
    return viewpoints(room) * (risk.dwell_s + 2.0 / risk.speed_mps)


def hazard_rate(level: int, risk: RiskProfile, speed: float | None = None) -> float:
    """Crash rate per second inside a hazard room, at `speed` (default: the search speed)."""
    return level * 0.0012 * ((risk.speed_mps if speed is None else speed) / 0.5) ** 1.5


def clutter_crash(room, risk: RiskProfile) -> float:
    """Crash chance per viewpoint from furniture."""
    density = room.furniture / max(room.area, 1.0) * 10.0
    return 0.0008 * density * (risk.speed_mps / 0.5) * (0.35 / risk.clearance_m)


DOOR_SPEED_MPS = 0.3   # as deployed: every door is crossed slowly, whatever the transit speed


def door_crash(risk: RiskProfile) -> float:
    """Collision chance per doorway: doors are crossed at DOOR_SPEED_MPS, so transit speed does not raise it."""
    return 0.0008 * (min(risk.travel_mps, DOOR_SPEED_MPS) / 0.5) ** 2


@dataclass
class Drone:
    index: int
    role: str
    profile: int
    risk: RiskProfile
    room: int
    xy: tuple
    energy: float = BATTERY
    free_at: float = 0.0
    state: str = "flying"            # flying | landed | lost
    visits: dict = field(default_factory=dict)
    home_role: str = ""              # role to return to after a temporary investigation
    escalations: int = 0


