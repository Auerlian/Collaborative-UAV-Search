"""Mission control for the Gazebo fleet: an evolved fleet plan (fleet_evolution) applied to the real mission.

room_mission_runner.MissionRunner flies the drones (PX4 navigators, door routes, Fan-style viewpoints, the team's
TaskScheduler for SEARCH_ROOM tasks). This module decides, as fleet_sim.Mission does in simulation:

- each drone's role (explorer, finder, investigator) and risk profile, starting from the plan and changed during the
  mission by the plan's control rules (crash response, explorer handover, idle investigators searching, escalation,
  low-battery safe mode, crash caution). Every decision is logged with its reason;
- which rooms a drone may take: hazard levels come from the evolution's test-map layer for this world's seed
  (fleet_testmaps), and are known only once a drone has revealed the room (a peek from the doorway or entering it);
- what happens in Gazebo that the generated world cannot produce by itself, both modelled exactly as in fleet_sim:
  injected failures in hazard rooms (keyed, so a plan meets the same odds as in evolution), and a battery that drains
  with flight time and speed, sending a drone home at its reserve.

What is applied physically: role tasks, speed (drone_flight max_speed_mps), observation dwell, room choice, flights
home. Clearance is not: drone_flight's obstacle inflation is fixed so doorways stay passable.
"""
from __future__ import annotations

from dataclasses import dataclass, field
import json
import math
from pathlib import Path

import fleet_sim as fs

APPLIED = ("role", "speed_mps", "dwell_s", "hazard_tolerance", "battery_reserve")
NOT_APPLIED = {"clearance_m": "drone_flight's obstacle inflation is fixed (0.72 m) so 1 m doorways stay passable"}


@dataclass
class DroneState:
    id: str
    role: str
    profile: int
    home_role: str
    energy: float = fs.BATTERY
    state: str = "flying"            # flying | returning (sent home at its reserve) | landed | lost
    escalations: int = 0
    region: int | None = None        # room the drone is in now
    inside_s: float = 0.0            # time inside the current hazard room
    crash_after_s: float = math.inf  # injected failure time for this visit
    visits: dict = field(default_factory=dict)


class DeployedControl:
    """Roles, risk profiles and rules of an evolved plan, applied to a live mission."""

    def __init__(self, plan: fs.FleetPlan, fleet, hazards: dict, start_regions: dict, seed: int,
                 simulated_failures: bool = True):
        if len(plan.drones) != len(fleet):
            raise ValueError(f"the plan is for {len(plan.drones)} drones, the fleet has {len(fleet)}")
        self.plan, self.seed, self.hazards = plan, seed, dict(hazards)
        # Off for a full map run: hazards still steer roles, entry and caution, but no drone is failed on a
        # dice roll (only real crashes, seen by the runner, and an empty battery take drones out).
        self.simulated_failures = simulated_failures
        self.drones = {uav: DroneState(uav, d.role, d.profile, d.role) for uav, d in zip(fleet, plan.drones)}
        self.revealed = set(start_regions.values())
        self.start = dict(start_regions)
        self.incidents = []          # {room, t, uav, why, assigned, resolved}
        self.caution = None
        self.last_escalation = -math.inf
        self.decisions = []          # {t, uav, change, from, to, why}
        self.ranked = sorted(range(len(plan.profiles)), key=lambda i: fs.boldness(plan.profiles[i]))

    @staticmethod
    def from_file(path: Path, fleet, grid):
        """Load a deployment (plan + hazard setting) written by mission_launchers for a generated-world map.

        Fan's GeneratedRegionMap numbers regions by generate_world room index, and fleet_testmaps keys hazards by
        the same index, seed and settings: the hazard layer is exactly the one the plan was evolved against."""
        import fleet_testmaps as ft
        data = json.loads(Path(path).read_text())
        test_map = ft.build(grid.seed, data["hazards"], grid.settings)
        hazards = {room.id: room.hazard for room in test_map.rooms if room.hazard}
        starts = {uav: int(grid.spawns[i % len(grid.spawns)].room) for i, uav in enumerate(fleet)}
        return DeployedControl(fs.FleetPlan.from_dict(data["plan"]), fleet, hazards, starts, int(grid.seed),
                               simulated_failures=bool(data.get("simulated_failures", True)))

    # ---------- what each drone is now ----------
    def risk(self, uav) -> fs.RiskProfile:
        return self.plan.profiles[self.drones[uav].profile]

    def role(self, uav) -> str:
        return self.drones[uav].role

    def active(self, uav) -> bool:
        """Still in the air under mission control (searching, on a job, or returning home)."""
        return self.drones[uav].state in ("flying", "returning")

    def working(self, uav) -> bool:
        """May take rooms and jobs: flying and not sent home."""
        return self.drones[uav].state == "flying"

    def returning(self, uav, t):
        """Sent home at the battery reserve: no more rooms or jobs, whatever happens on the way."""
        if self.drones[uav].state == "flying":
            self.drones[uav].state = "returning"
            self.log(t, uav, "returning", None, None,
                     f"battery reserve reached ({self.drones[uav].energy / fs.BATTERY:.0%})")

    def tolerance(self, uav) -> int:
        tol = self.risk(uav).hazard_tolerance
        return tol if self.caution is None else min(tol, self.caution)

    def hazard(self, room) -> int:
        return self.hazards.get(room, 0)

    def closed(self, room) -> bool:
        return any(i["room"] == room and i["resolved"] is None for i in self.incidents)

    def may_search(self, uav, room) -> bool:
        """A finder may take a room it may enter: unrevealed (it reveals it on arrival) or within its tolerance."""
        if not self.working(uav) or self.closed(room):
            return False
        role = self.role(uav)
        if role == "explorer" or (role == "investigator" and (not self.plan.rules.idle_investigators_search
                                                             or self.open_incidents_for(uav))):
            return False
        return room not in self.revealed or self.hazard(room) <= self.tolerance(uav)

    def allowed_after_reveal(self, uav, room) -> bool:
        return self.hazard(room) <= self.tolerance(uav)

    def open_incidents_for(self, uav):
        return [k for k, i in enumerate(self.incidents) if i["resolved"] is None and i["assigned"] in (None, uav)
                and self.hazard(i["room"]) <= self.tolerance(uav) + 1]

    # ---------- events from the live mission ----------
    def log(self, t, uav, change, frm, to, why):
        self.decisions.append({"t": round(t, 1), "uav": uav, "change": change, "from": frm, "to": to, "why": why})

    def reveal(self, room, t, uav):
        if room is not None and room not in self.revealed:
            self.revealed.add(room)
            self.log(t, uav, "revealed", None, room, f"hazard level {self.hazard(room)}")

    def set_role(self, uav, role, t, why):
        d = self.drones[uav]
        if d.role != role:
            self.log(t, uav, "role", d.role, role, why)
            d.role = role

    def set_profile(self, uav, profile, t, why):
        d = self.drones[uav]
        if d.profile != profile:
            self.log(t, uav, "profile", d.profile, profile, why)
            d.profile = profile

    def fly(self, uav, region, dt, speed, t):
        """Account dt seconds of flight: battery drain, and injected hazard failures while inside a hazard room.

        Returns a failure reason if the drone has just failed, else None."""
        d = self.drones[uav]
        if d.state not in ("flying", "returning"):
            return None
        d.energy -= dt * fs.drain(min(speed, self.risk(uav).speed_mps))
        if region != d.region:
            d.region, d.inside_s, d.crash_after_s = region, 0.0, math.inf
            level = self.hazard(region) if region is not None else 0
            if level and self.simulated_failures:
                visit = d.visits.get(region, 0)
                d.visits[region] = visit + 1
                u = fs.chance(self.seed, "hazard", uav, region, visit)
                d.crash_after_s = -math.log(max(1e-12, 1.0 - u)) / fs.hazard_rate(level, self.risk(uav))
        if d.crash_after_s < math.inf:
            d.inside_s += dt
            if d.inside_s >= d.crash_after_s:
                self.fail(uav, region, t, f"injected failure in a hazard {self.hazard(region)} room")
                return "injected hazard failure"
        if d.energy <= 0:
            self.fail(uav, region, t, "battery empty")
            return "battery empty"
        return None

    def fail(self, uav, room, t, why):
        d = self.drones[uav]
        d.state = "lost"
        self.incidents.append({"room": room, "t": round(t, 1), "uav": uav, "why": why, "assigned": None, "resolved": None})
        self.log(t, uav, "failed", None, room, why)
        level = self.hazard(room)
        if self.plan.rules.crash_caution and level and (self.caution is None or level - 1 < self.caution):
            self.caution = level - 1
            self.log(t, uav, "caution", None, level - 1, f"failure in a hazard {level} room: nobody enters level {level} or above")

    def resolved(self, k, t, uav, why="failed drone investigated"):
        if self.incidents[k]["resolved"] is None:
            self.incidents[k]["resolved"] = round(t, 1)
            self.log(t, uav, "resolved", None, self.incidents[k]["room"], why)
        # Back to its own role straight away: otherwise the scheduler can hand it a room while it is still
        # labelled investigator, and the hand-back never happens.
        d = self.drones[uav]
        if d.role == "investigator" and d.home_role != "investigator" and not self.open_incidents_for(uav):
            self.set_role(uav, d.home_role, t, "failed drone investigated")

    def landed(self, uav, t, where="home"):
        self.drones[uav].state = "landed"
        self.log(t, uav, "landed", None, None, f"{where}, battery {self.drones[uav].energy / fs.BATTERY:.0%}")

    def must_go_home(self, uav, seconds_home, seconds_task=0.0) -> bool:
        r = self.risk(uav)
        estimate = (seconds_home + seconds_task) * fs.drain(r.speed_mps)
        return self.drones[uav].energy - estimate < r.battery_reserve * fs.BATTERY + 0.02 * fs.BATTERY

    # ---------- rules (as fleet_sim.Mission.control) ----------
    def control(self, t, idle, distance, frontier_left, blocked_by_hazard):
        """Apply the plan's rules. idle(uav): no task in hand; distance(uav, room): seconds to fly there;
        frontier_left(uav): unrevealed rooms it can reach; blocked_by_hazard(): rooms nobody may enter now."""
        rules = self.plan.rules
        flying = [u for u, d in self.drones.items() if d.state == "flying"]
        for inc in self.incidents:
            if inc["resolved"] is None and inc["assigned"] is not None and self.drones[inc["assigned"]].state != "flying":
                inc["assigned"] = None
        open_incidents = [i for i in self.incidents if i["resolved"] is None]
        if rules.crash_response == "nearest":
            for inc in open_incidents:
                if inc["assigned"] is not None or any(self.role(u) == "investigator" for u in flying):
                    continue
                able = [u for u in flying if idle(u) and self.hazard(inc["room"]) <= self.tolerance(u) + 1]
                if able:
                    u = min(able, key=lambda x: (distance(x, inc["room"]), x))
                    self.set_role(u, "investigator", t, "nearest drone to the failed drone")
                    inc["assigned"] = u
        if not open_incidents:
            for u in flying:
                d = self.drones[u]
                if d.role == "investigator" and d.home_role != "investigator" and idle(u):
                    self.set_role(u, d.home_role, t, "failed drone investigated")
        if rules.explorer_handover:
            for u in flying:
                if self.role(u) == "explorer" and idle(u) and not frontier_left(u):
                    self.set_role(u, "finder", t, "no doorway left to explore")
                    self.drones[u].home_role = "finder"
        if (rules.max_escalations and t >= rules.escalate_after * fs.DEADLINE_S
                and t - self.last_escalation >= fs.ESCALATION_GAP_S and blocked_by_hazard()):
            bolder = [u for u in flying if idle(u) and self.drones[u].escalations < rules.max_escalations
                      and self.ranked.index(self.drones[u].profile) < len(self.ranked) - 1]
            if bolder:
                u = max(bolder, key=lambda x: (self.drones[x].energy, x))
                self.drones[u].escalations += 1
                self.last_escalation = t
                self.set_profile(u, self.ranked[self.ranked.index(self.drones[u].profile) + 1], t,
                                 "hazards block the rooms left: bolder profile")
        if rules.low_battery > 0:
            for u in flying:
                if self.drones[u].energy / fs.BATTERY < rules.low_battery and self.drones[u].profile != self.ranked[0]:
                    self.set_profile(u, self.ranked[0], t, f"battery below {rules.low_battery:.0%}: most cautious profile")

    def record(self) -> dict:
        names = {}
        order = self.ranked
        labels = ["Cautious", "Balanced", "Bold"] if len(order) == 3 else ["Cautious", "Bold"] if len(order) == 2 else ["Profile"]
        for rank, index in enumerate(order):
            names[index] = labels[rank]
        return {"plan": self.plan.to_dict(), "profile_names": {str(k): v for k, v in names.items()},
                "applied": list(APPLIED), "not_applied": NOT_APPLIED,
                "drones": {u: {"role": d.role, "profile": d.profile, "profile_name": names[d.profile],
                               "battery": round(max(0.0, d.energy) / fs.BATTERY, 3), "state": d.state,
                               "region": d.region} for u, d in self.drones.items()},
                "hazards": {str(k): v for k, v in sorted(self.hazards.items())},
                "revealed": sorted(self.revealed), "incidents": self.incidents, "decisions": self.decisions[-200:],
                "caution": self.caution}
