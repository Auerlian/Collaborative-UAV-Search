"""Exploration mission: the fleet explores and searches a building it knows nothing about, from its own SLAM map.

What the drones know at the start: how many targets are hidden, and where each of them took off. Nothing else
(no rooms, size or layout). Each drone repeatedly takes the best goal for its role from the explored map
(exploration.ExploreMap):
    explore   fly to a frontier (seen-empty space next to unknown space): the lidar maps what lies beyond
    search    fly to the viewpoint whose camera sees the most floor not yet searched, and hover there
    investigate / home   mission control's jobs (a failed drone; the battery reserve; the end of the mission)
Every drone searches as it goes: floor its camera sees while flying slowly or hovering is marked searched.
The chameleon detector's boxes (mission_target_detector.py) are placed on the floor and confirmed by
target_map.TargetMap. The mission ends when all the hidden targets are confirmed: the drones fly home and land.
In full search mode it goes on until no frontier and no floor worth a viewpoint is left.

With a deployed fleet plan (fleet_deploy.DeployedControl) mission control keeps its job: roles (explorers take
frontiers, finders search, investigators fly to failed drones), each risk profile's speeds and dwell, the battery
reserve, and hazards. Hazard levels belong to the simulated environment: a drone learns a room's level when it
enters it (`environment.region_at`, used for nothing else), and afterwards keeps out if it is above its tolerance.

No ROS here: the transport is room_mission_node.RosTransport (tests use a simulator).
"""
from __future__ import annotations

from dataclasses import dataclass, field
import json
import math
from pathlib import Path
import time

import exploration as ex
import room_mission as rm
from room_mission_runner import CrashWatch, leg_time_limit, POSE_MAX_AGE_S, REJECT_RETRIES, RETRY_DELAY_S
from target_map import TargetMap

ALTITUDE_M = rm.SEARCH_ALTITUDE_M
TAKEOFF_BELOW_M = 0.9
SEARCH_SPEED_MPS = 0.5         # cap while exploring and searching: the camera must see what it flies past ...
COVER_MAX_SPEED_MPS = 0.6      # ... and floor counts as searched only below this speed
DOOR_SPEED_MPS = 0.3
HOME_SPEED_MPS = 0.8
DWELL_S = 3.0                  # hover at a search viewpoint (without a deployed plan)
ABORTS = 2
DECIDE_EVERY_S = 2.0
GOAL_SPACING_M = 2.0           # teammates' goals closer than this are not taken
BLACKLIST_S = 60.0             # a goal that kept failing is not offered to that drone again for this long
NOTHING_LEFT_S = 20.0          # no goal for any drone this long (sim): everything reachable is explored and searched
INVESTIGATE_STANDOFF_M = 1.5
VERIFY_RANGE_M = (1.8, 3.2)    # a target sighted but not confirmed is looked at again from this far ...
VERIFY_TRIES = 2               # ... from somewhere else, at most this many times
TARGET_MIN_VIEW_M2 = 2.0       # hunting targets: smaller views wait (Gazebo run 032640 spent minutes on 1-3 m^2 ones)
INVESTIGATE_HOVER_S = 6.0
APPROACH_M = 6.0               # a frontier no drone can reach is looked at once from the reachable place nearest it
HOME_RETRY_S = 30.0            # no route home: keep trying this long (the map fills in), then go as near as possible
IDLE_NOTE_S = 10.0             # a drone with nothing it can reach this long says why (and the planner's map is saved)
DUMPS_MAX = 40
PASS_LOOKAHEAD_M = 4.0         # a single-file stretch this far ahead on the route is reserved before flying towards it
PASS_APART_M = 1.2             # another drone's reserved stretch or position this close to ours: wait
PASS_WAIT_S = 60.0             # waited this long for a passage: give the goal up
FRONTIER_SAME_M = 1.0
CRASH_KEEP_M = ex.CRASH_M
COMPASS = ['east', 'north-east', 'north', 'north-west', 'west', 'south-west', 'south', 'south-east']


@dataclass
class Goal:
    id: str
    kind: str                  # takeoff | explore | search | verify | investigate | home
    xy: tuple
    yaw: float | None = None
    title: str = ''
    incident: int | None = None
    target: int | None = None
    started: float = 0.0
    gain: float = 0.0
    frontier: tuple | None = None    # approach: the frontier it looks at


@dataclass
class XDrone:
    id: str
    goal: Goal | None = None
    points: list = field(default_factory=list)
    narrow: list = field(default_factory=list)
    single: list = field(default_factory=list)
    passage: tuple | None = None                      # (last leg index, polyline) of the single-file stretch it holds
    pass_wait: float | None = None
    leg: int = 0
    in_flight: bool = False
    rejects: int = 0
    aborts: int = 0
    wait_until: float = 0.0
    hover_until: float = 0.0
    sent_at: float = 0.0
    leg_limit: float = math.inf
    zone: tuple = (0, 'open')                         # the risk zone it is in (level, kind)
    leg_speed: float | None = None                    # what mission control allows on its current leg ...
    altitude: float = ALTITUDE_M                      # ... and the height it flies it at
    leg_kinds: list = field(default_factory=list)
    lock: tuple | None = None
    decided_at: float = -1e9
    blacklist: list = field(default_factory=list)     # [(xy, until)]
    home: tuple | None = None
    last_xyz: tuple | None = None
    last_t: float | None = None
    speed: float = 0.0
    crashed: str | None = None
    airborne: bool = False
    tilted_since: float | None = None
    low_since: float | None = None
    landed: bool = False
    done: bool = False                                # home and landed, or out of the mission
    idle_since: float | None = None
    idle_noted: bool = False
    home_since: float | None = None                   # first failed route home


class ExploreRunner:
    def __init__(self, fleet, transport, *, run_id: str, out_dir: Path | None = None, clock=time.monotonic,
                 targets_total: int, full_search: bool = False, mission_control=None, environment=None):
        self.transport, self.run_id, self.out_dir, self.clock = transport, run_id, out_dir, clock
        self.t0 = clock()
        self.mc, self.env = mission_control, environment
        if self.mc is not None:
            # Risk comes from what the drones map (exploration.ExploreMap.risk), not from invented hazard rooms: the
            # fleet plan keeps its roles and risk profiles, and a profile's tolerance now sets how carefully a drone
            # flies in the mapped zones and whether it may go near a crash site.
            self.mc.hazards = {}
        self.targets_total, self.full_search = int(targets_total), bool(full_search)
        self.map = ex.ExploreMap()
        self.targets = TargetMap(None, [])            # camera set by set_camera (from the drone model)
        self.drones = {u: XDrone(u) for u in fleet}
        self.locks = rm.DoorLocks()
        self.notes, self.history = [], []             # history: finished goals, for Mission Control
        self.phase = 'search'                         # search -> home (all found, or nothing left) -> done
        self.finished = False
        self.nothing_since = None
        self.counter = 0
        self.incident_xy = {}
        self.verify_tries = {}                        # target id -> verification flights so far
        self.approached = []                          # frontiers looked at from closer (unreachable at the time)
        self.approach_points = []                     # ... and the places they were looked at from
        self.dumps = 0
        self.note(f'exploration mission: {self.targets_total} hidden targets to find; nothing else is known '
                  f'about the building{" (full search: every reachable space)" if self.full_search else ""}')

    # ----- inputs from ROS (any thread) -----
    def set_camera(self, camera: dict) -> None:
        self.targets = TargetMap(camera, [])

    def on_octomap(self, cells_xyz) -> None:
        drones = []
        for u in self.drones:
            pose = self.transport.pose(u)
            if pose is not None:
                drones.append(tuple(map(float, pose[0][:2])))
        self.map.set_occupied(cells_xyz, drones=drones)
        if self.targets.fx:
            step = 0.05
            self.targets.set_occupancy([(round(x / step), round(y / step), round(z / step)) for x, y, z in cells_xyz])

    def on_scan(self, origin_xy, points_xyz) -> None:
        self.map.add_scan(origin_xy, points_xyz)

    def on_detections(self, uav: str, stamp: float, pose, boxes, width: int, height: int) -> None:
        drone = self.drones.get(uav)
        if drone is None or drone.crashed or pose is None or not self.targets.fx:
            return
        before = self.targets.summary()['found_count']
        for box in boxes:
            # Only on floor the drones have seen to be empty: a box through an unmapped outer wall was placed
            # 2 m outside the building (Gazebo run 023706).
            self.targets.add(uav, stamp, pose, box, width, height, accept=self.map.near_free)
        after = self.targets.summary()['found_count']
        if after > before:
            found = self.targets.summary()['found'][-1]
            self.note(f'{uav} confirmed target {after} of {self.targets_total} at '
                      f'({found["xy"][0]:.1f}, {found["xy"][1]:.1f})')

    # ----- time and notes -----
    def now(self) -> float:
        return round(self.clock() - self.t0, 3)

    def note(self, text: str) -> None:
        self.notes.append({'t': self.now(), 'note': text})

    # ----- one control step -----
    def tick(self) -> None:
        if self.finished:
            self.write_record()
            return
        now = self.clock() - self.t0
        poses = {u: self.transport.pose(u) for u in self.drones}
        self._check_crashes(now, poses)
        self._sense(now, poses)
        if self.mc is not None:
            self._mission_control(now, poses)
        self._phase(now)
        for drone in self.drones.values():
            if drone.done or drone.crashed:
                continue
            self._advance(drone, now, poses[drone.id])
        if self.phase != 'done' and all(d.done or d.crashed for d in self.drones.values()):
            self.phase = 'done'
            self.finished = True
            found = self.targets.summary()['found_count']
            self.note(f'mission finished: {found} of {self.targets_total} targets found; '
                      f'{self.map.stats()["searched_m2"]} m^2 searched')
        self.write_record()

    def _check_crashes(self, now, poses):
        for drone in self.drones.values():
            if drone.crashed or drone.landed:
                continue
            pose = poses[drone.id]
            z = float(pose[0][2]) if pose is not None and pose[3] <= POSE_MAX_AGE_S else None
            tilt = self.transport.tilt_deg(drone.id) if hasattr(self.transport, 'tilt_deg') else None
            why = CrashWatch.check(drone, now, tilt, z)
            if why is None:
                continue
            drone.crashed = why
            self.note(f'{drone.id} crashed: {why}')
            if pose is not None:
                self._crash_site(drone, pose[0][:2])
            if self.mc is not None and self.mc.active(drone.id):
                k = len(self.mc.incidents)
                self.mc.fail(drone.id, self._region(pose[0]) if pose else None, now, f'crashed in Gazebo: {why}')
                if pose is not None:
                    self.incident_xy[k] = tuple(map(float, pose[0][:2]))
            self._drop(drone, 'crashed', failed=True)
            self._land(drone)

    def _sense(self, now, poses):
        """Where drones fly is empty; the floor their cameras see while slow is searched."""
        for drone in self.drones.values():
            pose = poses[drone.id]
            if pose is None or pose[3] > POSE_MAX_AGE_S or drone.crashed:
                continue
            xyz, quat = pose[0], pose[1]
            if drone.home is None:
                drone.home = (float(xyz[0]), float(xyz[1]))
            prev = drone.last_xyz
            if prev is not None and drone.last_t is not None and now > drone.last_t:
                drone.speed = math.dist(xyz[:2], prev[:2]) / (now - drone.last_t)
            drone.last_xyz, drone.last_t = tuple(map(float, xyz)), now
            if float(xyz[2]) < 0.6:
                continue
            drone.airborne = True
            drone.zone = self.map.risk_at(xyz[:2])
            self.map.add_body(xyz[:2])
            if prev is not None and prev[2] >= 0.6:
                self.map.add_track(prev[:2], xyz[:2])
            fresh = self.transport.camera_age(drone.id) <= 2.0 if hasattr(self.transport, 'camera_age') else True
            if fresh and drone.speed <= COVER_MAX_SPEED_MPS and 0.8 <= float(xyz[2]) <= 1.6:
                self.map.add_view(xyz[:2], yaw_of(quat))

    def _phase(self, now):
        if self.phase != 'search':
            return
        found = self.targets.summary()['found_count']
        if not self.full_search and found >= self.targets_total:
            self.note(f'all {self.targets_total} targets found: every drone returns to base')
            self._go_home_all()
            return
        idle = [d for d in self.drones.values() if not d.crashed and not d.done and d.goal is None]
        working = [d for d in self.drones.values() if not d.crashed and not d.done and d.goal is not None]
        pending = [t for t in self.targets.candidates() if self.verify_tries.get(t['id'], 0) < VERIFY_TRIES]
        if idle and not working and not pending and all(d.airborne for d in idle):
            self.nothing_since = now if self.nothing_since is None else self.nothing_since
            if now - self.nothing_since >= NOTHING_LEFT_S:
                stats = self.map.stats()
                left = len(self.map.frontiers())
                self.note(f'nothing left to explore or search ({stats["explored_m2"]} m^2 explored, '
                          f'{stats["searched_m2"]} m^2 searched'
                          + (f'; {left} frontiers no drone can reach' if left else '') + '): every drone returns to base')
                self._dump('nothing-left', None)
                self._go_home_all()
        else:
            self.nothing_since = None

    def _go_home_all(self):
        self.phase = 'home'
        for drone in self.drones.values():
            if not drone.crashed and not drone.done and (drone.goal is None or drone.goal.kind != 'home'):
                self._drop(drone, 'returning to base')

    # ----- mission control -----
    def _crash_site(self, drone, xy):
        self.map.add_incident(xy)
        self.note(f'crash site marked at ({float(xy[0]):.1f}, {float(xy[1]):.1f}): a high-risk zone; the others slow '
                  f'down there, and drones with a cautious profile keep {CRASH_KEEP_M} m away')

    def _region(self, xyz):
        return self.env.region_at(xyz[:2]) if self.env is not None else None

    def _mission_control(self, now, poses):
        mc = self.mc
        for drone in self.drones.values():
            pose = poses[drone.id]
            if pose is None or not mc.active(drone.id):
                continue
            region = self._region(pose[0])
            dt = 0.0 if getattr(drone, 'mc_t', None) is None else max(0.0, now - drone.mc_t)
            drone.mc_t = now
            failure = mc.fly(drone.id, region, dt, drone.speed, now)
            if failure:
                self.note(f'mission control: {drone.id} failed ({failure})')
                k = len(mc.incidents) - 1
                self.incident_xy[k] = tuple(map(float, pose[0][:2]))
                drone.crashed = failure
                self._crash_site(drone, pose[0][:2])
                self._drop(drone, failure, failed=True)
                self._land(drone)
                continue
            if region is not None and region not in mc.revealed:
                mc.reveal(region, now, drone.id)
                level = mc.hazard(region)
                if level:
                    self.note(f'{drone.id} found a hazard {level} area')
                if not mc.allowed_after_reveal(drone.id, region) and drone.goal is not None and drone.goal.kind != 'home':
                    self.note(f'{drone.id}: hazard {level} is above its tolerance {mc.tolerance(drone.id)}; turning back')
                    self._drop(drone, 'hazard above tolerance', blacklist=True)
        fronts = self.map.frontiers()
        mc.control(now, lambda u: self.drones[u].goal is None, self._seconds_to_room, lambda u: fronts, lambda: [])
        for drone in self.drones.values():
            if not mc.active(drone.id) or (drone.goal is not None and drone.goal.kind == 'home'):
                continue
            pose = poses[drone.id]
            if pose is None or now - getattr(drone, 'battery_t', -1e9) < DECIDE_EVERY_S:
                continue
            drone.battery_t = now
            if mc.drones[drone.id].state == 'flying' and mc.must_go_home(drone.id, self._seconds_home(drone, pose)):
                self.note(f'mission control: {drone.id} reached its battery reserve; flying home')
                mc.returning(drone.id, now)
                self._drop(drone, 'battery reserve')

    def _seconds_to_room(self, uav, room):
        pose = self.transport.pose(uav)
        if pose is None:
            return math.inf
        k = next((k for k, i in enumerate(self.mc.incidents) if i['room'] == room and k in self.incident_xy), None)
        target = self.incident_xy[k] if k is not None else None
        if target is None:
            return math.inf
        return math.dist(pose[0][:2], target) / SEARCH_SPEED_MPS

    def _seconds_home(self, drone, pose):
        if drone.home is None:
            return 0.0
        return 1.4 * math.dist(pose[0][:2], drone.home) / HOME_SPEED_MPS + 20.0

    # ----- choosing goals -----
    def _role(self, uav) -> str:
        return self.mc.role(uav) if self.mc is not None else 'finder'

    def _speed(self, uav, kind) -> float:
        if kind == 'home':
            cap = HOME_SPEED_MPS
        else:
            cap = SEARCH_SPEED_MPS
        if self.mc is None:
            return cap
        risk = self.mc.risk(uav)
        return min(cap, float(risk.travel_mps if kind in ('home', 'investigate') else risk.speed_mps) or cap)

    def _dwell(self, uav) -> float:
        return float(self.mc.risk(uav).dwell_s) if self.mc is not None else DWELL_S

    def _excluded(self, drone, now):
        drone.blacklist = [(xy, until) for xy, until in drone.blacklist if until > now]
        others = [d.goal.xy for d in self.drones.values() if d is not drone and d.goal is not None]

        def exclude(xy):
            if any(math.dist(xy, b) < 1.0 for b, _ in drone.blacklist):
                return True
            if any(math.dist(xy, o) < GOAL_SPACING_M for o in others):
                return True
            if self.map.near_incident(xy) and (self.mc is None or self.mc.tolerance(drone.id) < 2):
                return True                            # keep away from where a drone went down
            if self.mc is not None and self.env is not None:
                room = self.env.region_at(xy)
                if room is not None and room in self.mc.revealed and not self.mc.allowed_after_reveal(drone.id, room):
                    return True
            return False
        return exclude

    def _choose(self, drone, now, pose):
        xyz = pose[0]
        if float(xyz[2]) < TAKEOFF_BELOW_M and not drone.airborne:
            return Goal(self._id('takeoff'), 'takeoff', (float(xyz[0]), float(xyz[1])), title='Take off')
        if self.phase == 'home' or (self.mc is not None and self.mc.drones[drone.id].state == 'returning'):
            if drone.home is None:
                return None
            if drone.home_since is not None and now - drone.home_since >= HOME_RETRY_S:
                return self._home_nearest(drone, xyz)
            return Goal(self._id('home'), 'home', drone.home, title='Return to base')
        with self.map.lock:      # choose on one version of the map
            return self._choose_on_map(drone, now, xyz)

    def _choose_on_map(self, drone, now, xyz):
        field = self.map.costs_from(xyz[:2])
        if field is None:
            return None
        role = self._role(drone.id)
        if self.mc is not None and role == 'investigator':
            for k in self.mc.open_incidents_for(drone.id):
                if k in self.incident_xy:
                    self.mc.incidents[k]['assigned'] = drone.id
                    spot = self._standoff(field, self.incident_xy[k])
                    if spot is not None:
                        return Goal(self._id('investigate'), 'investigate', spot,
                                    title=f'Investigate {self.mc.incidents[k]["uav"]}', incident=k)
        exclude = self._excluded(drone, now)
        speed = self._speed(drone.id, 'search')
        options = []
        verify = self._verify_goal(drone, field, exclude, speed)
        if verify is not None:
            options.append(verify)
        if role != 'investigator' or (self.mc is not None and self.mc.plan.rules.idle_investigators_search):
            for f in self.map.frontiers():
                c = self.map.cell(f['xy'])
                if not self.map.inside(c) or not math.isfinite(field[0][c]) or exclude(f['xy']):
                    continue
                gain = min(f['cells'], 40) * ex.RES * 3.0          # m^2 the lidar is likely to open up
                # Hunting targets, unseen space matters most: the drones cannot find what they have not mapped.
                weight = 2.0 if role == 'explorer' else (1.0 if self.full_search else 1.5)
                score = gain / (field[0][c] / speed + 5.0) * weight
                options.append((score, Goal(self._id('explore'), 'explore', f['xy'],
                                            title=f'Explore {self._compass(f["xy"])} frontier', gain=gain)))
        if role != 'explorer' and (self.mc is None or self.mc.working(drone.id)):
            claimed = [(d.goal.xy, d.goal.yaw) for d in self.drones.values()
                       if d is not drone and d.goal is not None and d.goal.kind == 'search']
            view = self.map.best_view(field, claimed=claimed, exclude=exclude, speed=speed, dwell=self._dwell(drone.id),
                                      min_gain=ex.MIN_GAIN_M2 if self.full_search else TARGET_MIN_VIEW_M2)
            if view is not None:
                xy, yaw, gain, cost = view
                score = gain / (cost / speed + self._dwell(drone.id) + 5.0) * (2.0 if role == 'finder' else 1.0)
                options.append((score, Goal(self._id('search'), 'search', xy, yaw,
                                            title=f'Search {self._compass(xy)} floor', gain=gain)))
        if not options:
            if role == 'investigator' and not (self.mc is not None and self.mc.plan.rules.idle_investigators_search):
                return None
            return self._approach_goal(drone, field, exclude)
        return max(options, key=lambda o: o[0])[1]

    def _home_nearest(self, drone, xyz):
        """Still no route home: fly to the reachable place nearest home and land there (or land here)."""
        with self.map.lock:
            field = self.map.costs_from(xyz[:2])
            others = [d.goal.xy for d in self.drones.values() if d is not drone and d.goal is not None]
            others += [d.last_xyz[:2] for d in self.drones.values() if d is not drone and d.landed and d.last_xyz]
            near = self.map.nearest_reachable(field, drone.home, avoid=others) if field is not None else None
        here = math.dist(xyz[:2], drone.home)
        if near is None or near[1] > here - 1.0:
            return Goal(self._id('home'), 'home', (float(xyz[0]), float(xyz[1])),
                        title=f'Land here: no route home ({self.map.why})')
        return Goal(self._id('home'), 'home', near[0], title=f'Return as near base as it can ({near[1]:.1f} m away)')

    def _advance(self, drone, now, pose):
        if self.mc is not None and not self.mc.active(drone.id) and self.mc.drones[drone.id].state != 'landed':
            return
        if drone.in_flight:
            outcome = self._outcome(drone, now)
            if outcome is not None:
                drone.in_flight = False
                self._leg_done(drone, outcome, now)
            return
        if now < drone.wait_until or pose is None or pose[3] > POSE_MAX_AGE_S:
            return
        if drone.goal is None:
            if now - drone.decided_at < DECIDE_EVERY_S:
                return
            drone.decided_at = now
            goal = self._choose(drone, now, pose)
            if goal is None:
                self._idle(drone, now, pose)
                return
            drone.idle_since, drone.idle_noted = None, False
            self._start(drone, goal, now, pose)
            return
        if drone.hover_until:
            if now >= drone.hover_until:
                self._goal_done(drone, now)
            return
        if drone.leg >= len(drone.points):
            self._arrived(drone, now)
            return
        self._send(drone, now, pose)

    def _idle(self, drone, now, pose):
        """Say once why a drone has had nothing to do for IDLE_NOTE_S, and save the planner's map."""
        if self.phase != 'search' or not drone.airborne:
            return
        drone.idle_since = now if drone.idle_since is None else drone.idle_since
        if drone.idle_noted or now - drone.idle_since < IDLE_NOTE_S:
            return
        drone.idle_noted = True
        with self.map.lock:
            field = self.map.costs_from(pose[0][:2])
            fronts = self.map.frontiers()
            reach = 0 if field is None else sum(
                1 for f in fronts if self.map.inside(c := self.map.cell(f['xy'])) and math.isfinite(field[0][c]))
            why = self.map.why if field is None else ''
        self.note(f'{drone.id}: nothing it can reach to explore or search ({len(fronts)} frontiers, {reach} reachable'
                  + (f'; {why}' if why else '') + ')')
        self._dump('idle', drone, pose)

    def _dump(self, tag, drone, pose=None, goal=None):
        """Save the planner's map when it could not route (out_dir/planner/*.npz) for working out why."""
        if self.out_dir is None or self.dumps >= DUMPS_MAX:
            return
        self.dumps += 1
        folder = self.out_dir / 'planner'
        folder.mkdir(parents=True, exist_ok=True)
        extra = {'drones': [[*(d.last_xyz or (math.nan,) * 3)[:2]] for d in self.drones.values()],
                 'homes': [list(d.home or (math.nan, math.nan)) for d in self.drones.values()]}
        if pose is not None:
            extra['start'] = [float(v) for v in pose[0][:2]]
        if goal is not None:
            extra['goal'] = list(goal.xy)
        name = f'{int(self.now() * 1000):08d}-{tag}' + (f'-{drone.id}' if drone is not None else '')
        try:
            self.map.dump(folder / f'{name}.npz', **extra)
        except OSError as err:
            self.note(f'could not save the planner map: {err}')

    def _start(self, drone, goal, now, pose):
        goal.started = now
        drone.goal, drone.rejects, drone.aborts, drone.hover_until = goal, 0, 0, 0.0
        if goal.kind == 'takeoff':
            drone.points, drone.narrow = [goal.xy], [False]
        elif not self._plan(drone, pose):
            if goal.kind == 'home':
                if drone.home_since is None:
                    drone.home_since = now
                    self.note(f'{drone.id}: no route home yet ({self.map.why}); trying again as the map fills in')
                    self._dump('no-route-home', drone, pose, goal)
                    drone.goal = None
                    return
                if now - drone.home_since < HOME_RETRY_S:
                    drone.goal = None
                    return
                self.note(f'{drone.id}: still no route home ({self.map.why}); landing where it is')
                drone.goal = None
                self._finish_home(drone, now, where='landed where it was: no route home')
                return
            self.note(f'{drone.id}: {goal.title.lower()} skipped: no route ({self.map.why})')
            self._dump('no-route', drone, pose, goal)
            drone.blacklist.append((goal.xy, now + BLACKLIST_S))
            if goal.kind == 'approach':
                self.approached.append(goal.frontier)
            drone.goal = None
            return
        self.note(f'{drone.id}: {goal.title.lower()} at ({goal.xy[0]:.1f}, {goal.xy[1]:.1f})'
                  + (f', {goal.gain:.1f} m^2' if goal.gain else ''))

    def _plan(self, drone, pose) -> bool:
        """Route from the drone to its goal on the map seen so far (replanned after every leg)."""
        goal = drone.goal
        with self.map.lock:      # cost field and route on the same map (a scan may grow it in between)
            field = self.map.costs_from(pose[0][:2])
            route = self.map.route(field, goal.xy) if field is not None else None
        if route is None:
            return False
        drone.points, drone.narrow, drone.leg = list(route.points), list(route.narrow), 0
        drone.single = list(route.single or [False] * len(drone.points))
        if not drone.points:
            drone.points, drone.narrow, drone.single = [goal.xy], [False], [False]
        return True

    def _stretch(self, drone, pose):
        """The single-file stretch on the route starting within PASS_LOOKAHEAD_M: (last leg, polyline) or None."""
        here = (float(pose[0][0]), float(pose[0][1]))
        prev, along = here, 0.0
        for k in range(drone.leg, len(drone.points)):
            if drone.single[k] if k < len(drone.single) else False:
                line = [prev]
                j = k
                while j < len(drone.points) and j < len(drone.single) and drone.single[j]:
                    line.append(tuple(drone.points[j]))
                    j += 1
                return j - 1, line
            along += math.dist(prev, drone.points[k])
            if along > PASS_LOOKAHEAD_M:
                return None
            prev = tuple(drone.points[k])
        return None

    def _passage_clear(self, drone, line, positions=True):
        """The teammate in the way of this single-file stretch, or None. positions: a teammate hovering on it counts
        (not for a drone already inside: it should leave, not wait there)."""
        mine = _samples(line)
        for other in self.drones.values():
            if other is drone or other.crashed or other.done or not other.airborne:
                continue
            if other.passage is not None and _apart(mine, _samples(other.passage[1])) < PASS_APART_M:
                return other.id
            if positions and other.last_xyz is not None and _apart(mine, [other.last_xyz[:2]]) < PASS_APART_M:
                return other.id
        return None

