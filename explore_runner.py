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

