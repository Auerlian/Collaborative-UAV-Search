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


class Mission:
    """One simulated mission of a fleet plan on a test map."""

    def __init__(self, plan: FleetPlan, test_map, trace: bool = False):
        self.plan, self.map, self.trace_on = plan, test_map, trace
        m = test_map
        self.known = {m.start_room}
        self.searched = {m.start_room}          # no target is ever placed in the start room
        self.confidence = {m.start_room: 1.0}   # what the fleet believes: chance it would have seen a target
        self.reserved = {}                      # room -> drone index working there
        self.closed = {}                        # room -> incident index (a crash not yet investigated)
        self.found = {}                         # target index -> time
        self.incidents = []                     # {room, time, drone, resolved}
        self.visit_counts = {}                  # room -> searches started there
        self.drones = [Drone(i, p.role, p.profile, plan.profiles[p.profile], m.spawns[i % len(m.spawns)][2],
                             m.spawns[i % len(m.spawns)][:2], home_role=p.role)
                       for i, p in enumerate(plan.drones)]
        self.caution = None                     # hazard level nobody may enter after a crash (crash_caution)
        self.last_escalation = -math.inf
        self.decisions = {"role": 0, "profile": 0}
        self.ranked = sorted(range(len(plan.profiles)), key=lambda i: boldness(plan.profiles[i]))
        self.events = []
        self.paths = [[] for _ in self.drones]  # per drone: (t0, t1, [(x, y), ...], activity)
        self.effects = []                       # (time, sequence, function, args): applied when time is reached
        self.sequence = 0

    def at(self, t, fn, *args):
        """Make fn(*args) take effect at time t (other drones see it only from then on)."""
        heapq.heappush(self.effects, (t, self.sequence, fn, args))
        self.sequence += 1

    def apply_until(self, t):
        while self.effects and self.effects[0][0] <= t:
            _, _, fn, args = heapq.heappop(self.effects)
            fn(*args)

    # ---------- helpers ----------
    def log(self, t, kind, **data):
        if self.trace_on:
            self.events.append({"t": round(t, 2), "kind": kind, **data})

    def segment(self, drone, t0, t1, points, activity):
        if self.trace_on and t1 > t0:
            self.paths[drone.index].append({"t0": round(t0, 2), "t1": round(t1, 2),
                                            "points": [[round(x, 2), round(y, 2)] for x, y in points],
                                            "activity": activity})

    def route(self, a, b):
        metres, doors = self.map.route(a, b)
        return metres, doors

    def travel_seconds(self, drone, room):
        metres, doors = self.route(drone.room, room)
        if math.isinf(metres):
            return math.inf
        return metres / drone.risk.travel_mps + DOOR_PASS_S * len(doors)

    def door_points(self, doors):
        return [(self.map.doors[i].x, self.map.doors[i].y) for i in doors]

    def rooms_crossed(self, a, doors):
        """Rooms entered and left on the way along a door route: [(room, metres inside)]."""
        out, here = [], a
        for k in range(len(doors) - 1):
            d, n = self.map.doors[doors[k]], self.map.doors[doors[k + 1]]
            here = d.b if d.a == here else d.a
            out.append((here, math.dist((d.x, d.y), (n.x, n.y))))
        return out

    def tolerance(self, drone):
        """Hazard level the drone may enter now: its profile's, capped after a crash if crash_caution is on."""
        tol = drone.risk.hazard_tolerance
        return tol if self.caution is None else min(tol, self.caution)

    def reachable(self, drone, room):
        """Open-door route through known, open rooms whose hazard the drone can cross (tolerance + 1)."""
        _, doors = self.route(drone.room, room)
        rooms_on_way = set()
        for i in doors:
            d = self.map.doors[i]
            rooms_on_way.update((d.a, d.b))
        rooms_on_way.discard(drone.room)
        rooms_on_way.discard(room)
        tol = self.tolerance(drone)
        # Crossing a room is quick, so one level above the tolerance is allowed on the way (with its risk).
        return all(r in self.known and self.map.rooms[r].hazard <= tol + 1 and r not in self.closed for r in rooms_on_way)

    # ---------- flight with risk ----------
    def fly(self, drone, room, t, activity="travel", stop_at_door=False):
        """Fly to a room (or the last doorway before it). Returns the arrival time, or None if the drone crashed."""
        r = drone.risk
        metres, doors = self.route(drone.room, room)
        if stop_at_door and doors:
            last = self.map.doors[doors[-1]]
            target_xy = (last.x, last.y)
            metres -= math.dist((last.x, last.y), self.map.rooms[room].centre)
        else:
            target_xy = self.map.rooms[room].centre
        seconds = metres / r.travel_mps + DOOR_PASS_S * len(doors)
        points = [drone.xy] + self.door_points(doors) + ([] if stop_at_door and doors else [target_xy])
        for k, (crossed, metres_in) in enumerate(self.rooms_crossed(drone.room, doors)):
            level = self.map.rooms[crossed].hazard
            if level:
                inside = metres_in / r.travel_mps
                u = chance(self.map.seed, "cross", drone.index, crossed, drone.visits.get(("cross", crossed), 0))
                drone.visits[("cross", crossed)] = drone.visits.get(("cross", crossed), 0) + 1
                if u < 1.0 - math.exp(-hazard_rate(level, r, r.travel_mps) * inside):
                    crash_t = t + seconds * (k + 1.5) / (len(doors) + 1)
                    self.segment(drone, t, crash_t, points[:k + 2], activity)
                    self.crash(drone, crossed, crash_t, points[k + 1], "hazard on the way")
                    return None
        for k, i in enumerate(doors):
            if chance(self.map.seed, "door", drone.index, i, drone.visits.get(("door", i), 0)) < door_crash(r):
                drone.visits[("door", i)] = drone.visits.get(("door", i), 0) + 1
                d = self.map.doors[i]
                crash_t = t + seconds * (k + 1) / (len(doors) + 1)
                self.segment(drone, t, crash_t, points[:k + 2], activity)
                self.crash(drone, d.a if d.a != drone.room else d.b, crash_t, (d.x, d.y), "doorway collision")
                return None
            drone.visits[("door", i)] = drone.visits.get(("door", i), 0) + 1
        drone.energy -= seconds * drain(r.travel_mps)
        self.segment(drone, t, t + seconds, points, activity)
        drone.xy = target_xy
        if not (stop_at_door and doors):
            drone.room = room
        return t + seconds

    def crash(self, drone, room, t, xy, why):
        drone.state = "lost"
        drone.xy = xy
        self.at(t, self._crashed, drone.index, room, t, why)

    def _crashed(self, index, room, t, why):
        self.incidents.append({"room": room, "time": t, "drone": index, "resolved": None, "why": why,
                               "assigned": None})
        level = self.map.rooms[room].hazard
        if self.plan.rules.crash_caution and level:
            cap = level - 1
            if self.caution is None or cap < self.caution:
                self.caution = cap
                self.log(t, "control", drone=index, change="caution", to=cap,
                         why=f"crash in a hazard {level} room: nobody enters level {level} or above")
        self.closed[room] = len(self.incidents) - 1
        if self.reserved.get(room) == index:
            del self.reserved[room]
        self.log(t, "crash", drone=index, room=room, why=why)

    def _release(self, room, index):
        if self.reserved.get(room) == index:
            del self.reserved[room]

    def _found(self, ti, t, index, room):
        if ti not in self.found:
            self.found[ti] = t
            self.log(t, "found", drone=index, target=ti, room=room)

    def _searched(self, room, belief, t, index):
        self.confidence[room] = 1.0 - (1.0 - self.confidence.get(room, 0.0)) * (1.0 - belief)
        self.searched.add(room)
        self.log(t, "searched", drone=index, room=room, confidence=round(self.confidence[room], 3))

    # ---------- tasks ----------
    def search(self, drone, room, t):
        """Search a room viewpoint by viewpoint. Returns the end time, or None if the drone crashed."""
        r = drone.risk
        rm = self.map.rooms[room]
        visit = self.visit_counts.get(room, 0)
        self.visit_counts[room] = visit + 1
        n = viewpoints(rm)
        per_view = r.dwell_s + 2.0 / r.speed_mps
        duration = n * per_view
        crash_t = None
        if rm.hazard:
            # First crash time of a Poisson process, drawn from the keyed uniform number.
            u = chance(self.map.seed, "hazard", drone.index, room, visit)
            when = -math.log(max(1e-12, 1.0 - u)) / hazard_rate(rm.hazard, r)
            if when < duration:
                crash_t = when
        p_view = clutter_crash(rm, r)
        for k in range(n):
            if chance(self.map.seed, "clutter", drone.index, room, visit, k) < p_view:
                when = (k + 0.5) * per_view
                if crash_t is None or when < crash_t:
                    crash_t = when
                break
        end = duration if crash_t is None else crash_t
        cx, cy = rm.centre
        sweep = [(rm.x + rm.w * ((k % 3) + 0.5) / 3, rm.y + rm.h * ((k // 3 % 3) + 0.5) / 3) for k in range(n)]
        self.segment(drone, t, t + end, [drone.xy] + sweep[: max(1, int(n * end / duration))] + [(cx, cy)], "search")
        drone.energy -= end * drain(r.speed_mps)
        # Targets seen during the part of the search that was flown.
        done = end / duration
        for ti, target in enumerate(self.map.targets):
            if target.room != room or ti in self.found:
                continue
            seen_at = chance(self.map.seed, "when", ti, visit)
            if seen_at <= done and chance(self.map.seed, "see", ti, visit) < detection(target.cover, r):
                self.at(t + seen_at * duration, self._found, ti, t + seen_at * duration, drone.index, room)
        if crash_t is not None:
            self.crash(drone, room, t + crash_t, drone.xy, "hazard" if rm.hazard else "furniture collision")
            return None
        # The fleet's belief: how likely this room would have shown a target, by its likely cover.
        self.at(t + end, self._searched, room, detection("near", r), t + end, drone.index)
        return t + end

    def _resolved(self, k, t, index, room):
        incident = self.incidents[k]
        if incident["resolved"] is None:
            incident["resolved"] = t
            self.closed.pop(incident["room"], None)
            self.log(t, "resolved", drone=index, room=incident["room"])
        self._release(room, index)

    def reveal(self, room, t, drone):
        self.at(t, self._revealed, room, t, drone.index, drone.risk)

    def _revealed(self, room, t, index, risk):
        if room not in self.known:
            self.known.add(room)
            self.log(t, "revealed", drone=index, room=room, hazard=self.map.rooms[room].hazard)
            # A peek from the doorway sees open-floor targets.
            for ti, target in enumerate(self.map.targets):
                if target.room == room and ti not in self.found and target.cover == "open":
                    if chance(self.map.seed, "peek", ti) < 0.5 * detection("open", risk):
                        self._found(ti, t, index, room)

    def frontiers(self):
        """(known room, door, unknown room) for every open door from explored to unexplored space."""
        out = []
        for i, d in enumerate(self.map.doors):
            if d.blocked:
                continue
            for a, b in ((d.a, d.b), (d.b, d.a)):
                if a in self.known and b not in self.known and a not in self.closed:
                    out.append((a, i, b))
        return out

    def room_cost(self, drone, room):
        pol = self.plan.policy
        travel = self.travel_seconds(drone, room)
        search = search_seconds(self.map.rooms[room], drone.risk)
        return pol.distance_weight * travel + pol.small_room_first * search * 0.5

    def incident_options(self, drone):
        tol = self.tolerance(drone)
        return [(self.travel_seconds(drone, inc["room"]), k) for k, inc in enumerate(self.incidents)
                if inc["resolved"] is None and inc["assigned"] in (None, drone.index)
                and self.map.rooms[inc["room"]].hazard <= tol + 1 and self.reachable(drone, inc["room"])]

    def explore_options(self, drone):
        tol = self.tolerance(drone)
        return [(self.travel_seconds(drone, a), a, door, b) for a, door, b in self.frontiers()
                if b not in self.reserved and self.reachable(drone, a)
                and (a == drone.room or self.map.rooms[a].hazard <= tol + 1)]

    def choose(self, drone):
        """The drone's next task for its current role: (kind, room, extra), or None to hover or land."""
        tol = self.tolerance(drone)
        if drone.role == "investigator":
            open_incidents = self.incident_options(drone)
            if open_incidents:
                k = min(open_incidents)[1]
                self.incidents[k]["assigned"] = drone.index
                return ("investigate", self.incidents[k]["room"], k)
            if not self.plan.rules.idle_investigators_search:
                return None
        if drone.role == "explorer":
            options = self.explore_options(drone)
            if options:
                _, a, door, b = min(options)
                return ("peek", b, door)
            return None
        rooms = [room for room in self.known
                 if room not in self.searched and room not in self.reserved and room not in self.closed
                 and self.map.rooms[room].hazard <= tol and self.reachable(drone, room)]
        if rooms:
            return ("search", min(rooms, key=lambda room: self.room_cost(drone, room)), None)
        options = self.explore_options(drone)
        if options:
            return ("enter", min(options)[3], None)
        if self.plan.policy.research:
            again = [room for room in self.searched
                     if room != self.map.start_room and room not in self.reserved and room not in self.closed
                     and self.confidence.get(room, 0.0) < 0.95
                     and self.map.rooms[room].hazard <= tol and self.reachable(drone, room)]
            if again:
                return ("search", min(again, key=lambda room: (self.confidence[room], self.room_cost(drone, room))), None)
        return None

    # ---------- mission control ----------
    def set_role(self, drone, role, t, why):
        if drone.role != role:
            self.log(t, "control", drone=drone.index, change="role", **{"from": drone.role}, to=role, why=why)
            drone.role = role
            self.decisions["role"] += 1

    def set_profile(self, drone, profile, t, why):
        if drone.profile != profile:
            self.log(t, "control", drone=drone.index, change="profile", **{"from": drone.profile}, to=profile, why=why)
            drone.profile, drone.risk = profile, self.plan.profiles[profile]
            self.decisions["profile"] += 1

    def blocked_by_hazard(self):
        """Known, unsearched rooms (or unexplored rooms behind known doors) no flying drone may enter now."""
        flying = [d for d in self.drones if d.state == "flying"]
        best = max((self.tolerance(d) for d in flying), default=-1)
        rooms = [r for r in self.known if r not in self.searched and r not in self.closed
                 and self.map.rooms[r].hazard > best]
        return rooms

    def control(self, t):
        """Mission control: apply the rules to every flying drone before the next decision."""
        rules = self.plan.rules
        flying = [d for d in self.drones if d.state == "flying"]
        open_incidents = [k for k, inc in enumerate(self.incidents) if inc["resolved"] is None]
        for k in open_incidents:   # a drone sent to a crash that has since landed or crashed frees the job
            assigned = self.incidents[k]["assigned"]
            if assigned is not None and self.drones[assigned].state != "flying":
                self.incidents[k]["assigned"] = None
        # A crash with no investigator on the way: the nearest able drone becomes one (rule "nearest").
        if rules.crash_response == "nearest":
            for k in open_incidents:
                inc = self.incidents[k]
                if inc["assigned"] is not None or any(d.role == "investigator" for d in flying):
                    continue
                able = [d for d in flying if self.reachable(d, inc["room"])
                        and self.map.rooms[inc["room"]].hazard <= self.tolerance(d) + 1]
                if able:
                    d = min(able, key=lambda x: (self.travel_seconds(x, inc["room"]), x.index))
                    self.set_role(d, "investigator", t, f"nearest drone to the crash in {self.map.rooms[inc['room']].type}")
                    inc["assigned"] = d.index
        # Temporary investigators go back to their own role once no crash needs them.
        if not open_incidents:
            for d in flying:
                if d.role == "investigator" and d.home_role != "investigator":
                    self.set_role(d, d.home_role, t, "crash investigated")
        if rules.explorer_handover:
            for d in flying:
                if d.role == "explorer" and not self.explore_options(d) and not any(
                        r for r in self.reserved if r not in self.known):
                    self.set_role(d, "finder", t, "no doorway left to explore")
                    d.home_role = "finder"
        # Late in the mission, if hazards block the rooms left, move the fullest drone to a bolder profile.
        if (rules.max_escalations and t >= rules.escalate_after * DEADLINE_S
                and t - self.last_escalation >= ESCALATION_GAP_S and self.blocked_by_hazard()):
            bolder = [d for d in flying if d.escalations < rules.max_escalations
                      and self.ranked.index(d.profile) < len(self.ranked) - 1]
            if bolder:
                d = max(bolder, key=lambda x: (x.energy, -x.index))
                nxt = self.ranked[self.ranked.index(d.profile) + 1]
                d.escalations += 1
                self.last_escalation = t
                self.set_profile(d, nxt, t, "hazards block the rooms left: bolder profile")
        if rules.low_battery > 0:
            for d in flying:
                if d.energy / BATTERY < rules.low_battery and d.profile != self.ranked[0]:
                    self.set_profile(d, self.ranked[0], t, f"battery below {rules.low_battery:.0%}: most cautious profile")

    def must_go_home(self, drone, extra_seconds=0.0):
        r = drone.risk
        home = self.map.start_room
        estimate = (self.travel_seconds(drone, home) + extra_seconds) * drain(r.travel_mps)
        return drone.energy - estimate < r.battery_reserve * BATTERY + 0.02 * BATTERY

    def go_home(self, drone, t):
        r = drone.risk
        metres, doors = self.route(drone.room, self.map.start_room)
        planned = metres / r.travel_mps + DOOR_PASS_S * len(doors)
        lo, hi = RETURN_NOISE
        actual = planned * (lo + (hi - lo) * chance(self.map.seed, "return", drone.index, round(t)))
        cost = actual * drain(r.travel_mps)
        points = [drone.xy] + self.door_points(doors) + [self.map.spawns[drone.index % len(self.map.spawns)][:2]]
        if cost > drone.energy:
            share = drone.energy / cost
            self.segment(drone, t, t + actual * share, points, "return")
            self.crash(drone, drone.room, t + actual * share, points[-1], "battery empty")
            return
        drone.energy -= cost
        self.segment(drone, t, t + actual, points, "return")
        drone.xy, drone.room, drone.state = points[-1], self.map.start_room, "landed"
        self.log(t + actual, "landed", drone=drone.index, battery=round(drone.energy / BATTERY, 3))

    def step(self, drone):
        t = drone.free_at
        self.apply_until(t)
        self.control(t)
        if t >= DEADLINE_S or len(self.found) == len(self.map.targets):
            self.go_home(drone, t)
            return
        task = self.choose(drone)
        if task is None:
            # Nothing to do now. Hover and look again when something changes (a room revealed or released, a
            # crash to investigate), unless nothing more can happen: then land. Landing straight away left two
            # of three drones on the ground while the first one held the only open doorway.
            others = any(d.state == "flying" and d is not drone and d.free_at > t for d in self.drones)
            if (self.effects or others) and t < DEADLINE_S:
                wake = min(([self.effects[0][0]] if self.effects else []) +
                           [d.free_at for d in self.drones if d.state == "flying" and d is not drone and d.free_at > t])
                wait = min(max(wake - t, 1.0), 5.0)
                if self.must_go_home(drone, wait):
                    self.go_home(drone, t)
                    return
                drone.energy -= wait * drain(0.0)
                self.segment(drone, t, t + wait, [drone.xy, drone.xy], "wait")
                drone.free_at = t + wait
                return
            self.go_home(drone, t)
            return
        kind, room, extra = task
        work = {"search": search_seconds(self.map.rooms[room], drone.risk), "peek": PEEK_S,
                "investigate": INVESTIGATE_S, "enter": search_seconds(self.map.rooms[room], drone.risk)}[kind]
        if self.must_go_home(drone, self.travel_seconds(drone, room) + work):
            self.log(t, "battery_reserve", drone=drone.index, battery=round(drone.energy / BATTERY, 3))
            self.go_home(drone, t)
            return
        self.reserved[room] = drone.index
        self.log(t, "task", drone=drone.index, task=kind, room=room)
        if kind == "peek":
            arrive = self.fly(drone, room, t, "explore", stop_at_door=True)
            if arrive is None:
                return
            self.segment(drone, arrive, arrive + PEEK_S, [drone.xy, drone.xy], "peek")
            drone.energy -= PEEK_S * drain(drone.risk.speed_mps)
            self.reveal(room, arrive + PEEK_S, drone)
            self.at(arrive + PEEK_S, self._release, room, drone.index)
            drone.free_at = arrive + PEEK_S
        elif kind == "investigate":
            arrive = self.fly(drone, room, t, "to incident", stop_at_door=True)
            if arrive is None:
                return
            self.segment(drone, arrive, arrive + INVESTIGATE_S, [drone.xy, drone.xy], "investigate")
            drone.energy -= INVESTIGATE_S * drain(drone.risk.speed_mps)
            self.at(arrive + INVESTIGATE_S, self._resolved, extra, arrive + INVESTIGATE_S, drone.index, room)
            drone.free_at = arrive + INVESTIGATE_S
        else:
            stop = kind == "enter"
            arrive = self.fly(drone, room, t, "travel", stop_at_door=stop)
            if arrive is None:
                return
            if stop:
                self.reveal(room, arrive, drone)
                if self.map.rooms[room].hazard > self.tolerance(drone):
                    self.at(arrive, self._release, room, drone.index)
                    drone.free_at = arrive          # too dangerous for this drone: turn back
                    return
                arrive = self.fly(drone, room, arrive, "travel")
                if arrive is None:
                    return
            end = self.search(drone, room, arrive)
            if end is None:
                return
            self.at(end, self._release, room, drone.index)
            drone.free_at = end

    def run(self) -> dict:
        while True:
            active = [d for d in self.drones if d.state == "flying"]
            if not active:
                break
            self.step(min(active, key=lambda d: (d.free_at, d.index)))
        self.apply_until(math.inf)
        self.events.sort(key=lambda e: e["t"])
        return self.result()

    def result(self) -> dict:
        n = len(self.map.targets)
        times = sorted(self.found.values())
        all_found = len(times) == n and (not times or times[-1] <= DEADLINE_S)
        found_in_time = sum(1 for t in times if t <= DEADLINE_S)
        time_score = times[-1] if all_found and times else DEADLINE_S + MISSED_TARGET_S * (n - found_in_time)
        lost = sum(d.state == "lost" for d in self.drones)
        unresolved = sum(1 for inc in self.incidents if inc["resolved"] is None)
        searchable = [r.id for r in self.map.rooms if r.id != self.map.start_room]
        coverage = sum(1 for r in searchable if r in self.searched) / max(1, len(searchable))
        out = {"seed": self.map.seed, "score": round(time_score + LOST_DRONE_S * lost + UNRESOLVED_INCIDENT_S * unresolved, 2),
               "all_found": all_found, "targets": n, "found": found_in_time,
               "time_all_found": round(times[-1], 1) if all_found and times else None,
               "lost": lost, "incidents": len(self.incidents), "unresolved": unresolved,
               "coverage": round(coverage, 3), "success": all_found and lost == 0,
               "role_changes": self.decisions["role"], "profile_changes": self.decisions["profile"]}
        if self.trace_on:
            out["trace"] = {"events": self.events, "paths": self.paths,
                            "found": {str(k): round(v, 2) for k, v in self.found.items()}}
        return out


def simulate(plan: FleetPlan, test_map, trace: bool = False) -> dict:
    return Mission(plan, test_map, trace).run()


def evaluate(plan: FleetPlan, maps) -> dict:
    """Mean score (lower is better) and outcome rates of a plan over test maps."""
    runs = [simulate(plan, m) for m in maps]
    k = len(runs)
    return {"score": round(sum(r["score"] for r in runs) / k, 2),
            "success_rate": round(sum(r["success"] for r in runs) / k, 3),
            "found_rate": round(sum(r["found"] for r in runs) / max(1, sum(r["targets"] for r in runs)), 3),
            "lost_per_mission": round(sum(r["lost"] for r in runs) / k, 3),
            "unresolved_per_mission": round(sum(r["unresolved"] for r in runs) / k, 3),
            "mean_time_all_found": (round(sum(r["time_all_found"] for r in runs if r["all_found"])
                                          / max(1, sum(r["all_found"] for r in runs)), 1)),
            "coverage": round(sum(r["coverage"] for r in runs) / k, 3),
            "role_changes": round(sum(r["role_changes"] for r in runs) / k, 2),
            "profile_changes": round(sum(r["profile_changes"] for r in runs) / k, 2),
            "missions": k}
