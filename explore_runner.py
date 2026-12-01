"""Assign one task at a time using the map and sightings the drones share.

The mission chooses where to go. The flight interface moves the drone and reports the result.
"""
from __future__ import annotations

from dataclasses import dataclass, field
import json
import math
from pathlib import Path
import time

import exploration as ex
import room_mission as rm
from mission_flight import CrashWatch, leg_time_limit, POSE_MAX_AGE_S, REJECT_RETRIES, RETRY_DELAY_S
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
TEAM_APART_M = 1.5             # ... nor a goal this close to where a flying teammate is now (small-building run,
                               # 1 Dec: a goal 0.4 m from a hovering teammate; when both set off, one flew through the
                               # other's spot, and both went down)
PROGRESS_CHECK_S = 1.0
PROGRESS_MIN_M = 0.12          # cumulative progress towards the active waypoint
PROGRESS_MISSES = 3            # consecutive checks without enough progress
# A task a drone could not finish is skipped by that drone until it finishes another one; it takes the next best
# task at once, and the skipped one stays open to the others (no time-based blocking).
NOTHING_LEFT_S = 20.0          # no goal for any drone this long (sim): everything reachable is explored and searched
CHECK_STANDOFF_M = 1.5
VERIFY_RANGE_M = (1.8, 3.2)    # a target sighted but not confirmed is looked at again from this far ...
VERIFY_TRIES = 2               # ... from somewhere else, at most this many times
TARGET_MIN_VIEW_M2 = 2.0       # hunting targets: smaller views wait (Gazebo run 032640 spent minutes on 1-3 m^2 ones)
OBSERVE_S = 3.0
FINISH_LOOKING_S = 2.0         # If they're already looking, give them their last second.
SWITCH_GAIN_S = 3.0            # A small shortcut isn't worth turning a teammate around.
ROLE_PREFERENCE = 0.65        # Preferred work looks closer, but any drone can help.
EXPLORE_DEPTH_M = 3.0          # each metre of reachable frontier stands for this much unseen floor (a room behind a
                               # door is often more): explore work and search work are both compared in m^2
MIN_EXPLORERS = 1              # while a frontier is reachable, a fleet of 2+ keeps at least this many explorers
EXPLORERS_ONLY_EXPLORE = True  # an explorer searches only when it has no frontier to go to (with the 0.65 preference
                               # alone, a search view 1 m away beat a doorway frontier 2 m away: nobody left the room)
TASK_PRIORITY = {'check': 100, 'confirm': 80, 'search': 50, 'explore': 50, 'home': 0}
ROLE_TASK = {'explorer': 'explore', 'searcher': 'search'}
APPROACH_M = 6.0               # a frontier no drone can reach is looked at once from the reachable place nearest it
HOME_RETRY_S = 30.0            # no route home: keep trying this long (the map fills in), then go as near as possible
IDLE_NOTE_S = 10.0             # a drone with nothing it can reach this long says why (and the planner's map is saved)
DUMPS_MAX = 40
PASS_LOOKAHEAD_M = 4.0         # a single-file stretch this far ahead on the route is reserved before flying towards it
PASS_APART_M = 1.2             # another drone's reserved stretch or position this close to ours: wait
YIELD_RADIUS_M = 1.5           # pull aside nearby; keep the task
YIELD_RECHECK_S = 1.0
PASS_WAIT_S = 60.0             # waited this long for a passage: give the goal up
COMPASS = ['east', 'north-east', 'north', 'north-west', 'west', 'south-west', 'south', 'south-east']


@dataclass
class Goal:
    id: str
    kind: str                  # takeoff is a flight step; the rest are mission tasks
    xy: tuple
    yaw: float | None = None
    title: str = ''
    incident: str | None = None
    target: int | None = None
    started: float = 0.0
    gain: float = 0.0
    frontier: tuple | None = None    # an Explore task may look at a frontier from closer


@dataclass
class XDrone:
    id: str
    role: str = 'standard'
    switch_to: Goal | None = None
    cancel_requested: bool = False
    observing_since: float | None = None
    goal: Goal | None = None
    points: list = field(default_factory=list)
    narrow: list = field(default_factory=list)
    single: list = field(default_factory=list)
    passage: tuple | None = None                      # (last leg index, polyline) of the single-file stretch it holds
    pass_wait: float | None = None
    waiting_for: str | None = None                    # the teammate it is waiting on for a passage
    leg: int = 0
    in_flight: bool = False
    rejects: int = 0
    aborts: int = 0
    wait_until: float = 0.0
    hover_until: float = 0.0
    sent_at: float = 0.0
    leg_limit: float = math.inf
    progress_at: float = 0.0
    progress_distance: float = math.inf
    progress_misses: int = 0
    cancelling_blocked: bool = False
    zone: tuple = (0, 'open')                         # the risk zone it is in (level, kind)
    leg_speed: float | None = None                    # what mission control allows on its current leg ...
    altitude: float = ALTITUDE_M                      # ... and the height it flies it at
    leg_kinds: list = field(default_factory=list)
    yield_to: tuple | None = None
    sent_xy: tuple | None = None
    decided_at: float = -1e9
    skipped: list = field(default_factory=list)       # [xy] of tasks it could not finish (until it finishes one)
    call_back: bool = False                           # just finished or gave up a task: ask for the next one
    free_since: float = 0.0                           # when it last became free (idle drones are served oldest first)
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
                 targets_total: int, full_search: bool = False):
        self.transport, self.run_id, self.out_dir, self.clock = transport, run_id, out_dir, clock
        self.t0 = clock()
        self.targets_total, self.full_search = int(targets_total), bool(full_search)
        self.map = ex.ExploreMap()
        self.targets = TargetMap(None, [])            # camera set by set_camera (from the drone model)
        roles = ('explorer', 'standard', 'searcher') if len(fleet) == 3 else ('standard',) * len(fleet)
        self.drones = {u: XDrone(u, role) for u, role in zip(fleet, roles)}
        self.explore_share = 0.5
        self.next_assignment = 0.0
        self.tasks: dict[str, Goal] = {}
        self.waiting_tasks: dict[str, Goal] = {}
        self.checked: dict[str, str] = {}
        self.blocked: dict[str, str] = {}
        self.incident_xy: dict[str, tuple] = {}
        self.notes, self.history = [], []             # history: finished goals, for Mission Control
        self.phase = 'search'                         # search -> home (all found, or nothing left) -> done
        self.finished = False
        self.nothing_since = None
        self.verify_tries = {}                        # target id -> verification flights so far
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
        for drone in self.drones.values():
            if drone.done or drone.crashed:
                continue
            self._advance(drone, now, poses[drone.id])
        if now >= self.next_assignment:
            self.next_assignment = now + DECIDE_EVERY_S
            self._assign_tasks(now, poses)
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
            if z is not None:
                self.incident_xy[drone.id] = tuple(map(float, pose[0][:2]))
                self.map.add_incident(self.incident_xy[drone.id])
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

    def _speed(self, kind):
        return HOME_SPEED_MPS if kind == 'home' else SEARCH_SPEED_MPS

    def _excluded(self, drone, now, *, check=False, owner=None):
        others = [d.goal.xy for d in self.drones.values() if d is not drone and d is not owner and d.goal is not None]
        mates = [d.last_xyz[:2] for d in self._flying_mates(drone)]

        def exclude(xy):
            if any(math.dist(xy, b) < 1.0 for b in drone.skipped):
                return True
            if any(math.dist(xy, o) < GOAL_SPACING_M for o in others):
                return True
            if any(math.dist(xy, m) < TEAM_APART_M for m in mates):
                return True
            if not check and self.map.near_incident(xy):
                return True
            return False
        return exclude

    def _assign_tasks(self, now, poses):
        """Choose for the fleet, then claim each task before choosing again."""
        ready = [d for d in self.drones.values() if d.airborne and not d.crashed and not d.done
                 and poses[d.id] is not None and poses[d.id][3] <= POSE_MAX_AGE_S]
        if not ready:
            return
        all_found = not self.full_search and self.targets.summary()['found_count'] >= self.targets_total
        with self.map.lock:
            fields = {d.id: self.map.costs_from(poses[d.id][0][:2]) for d in ready}
            frontiers = self.map.frontiers()
            self._set_roles(ready, fields, frontiers)
            self.tasks = {f['id']: Goal(f['id'], 'explore', f['xy'], title=f'Explore {self._compass(f["xy"])} frontier')
                          for f in frontiers}
            self.tasks.update(self.waiting_tasks)
            self.blocked = {task_id: reason for task_id, reason in self.blocked.items()
                            if task_id in self.waiting_tasks}
            for f in frontiers:
                if not any(field is not None and math.isfinite(field[0][self.map.cell(f['xy'])])
                           for field in fields.values()):
                    self.blocked[f['id']] = 'No safe route yet'
            for uav, xy in self.incident_xy.items():
                if uav not in self.checked:
                    task_id = f'check-{uav}'
                    self.tasks[task_id] = Goal(task_id, 'check', xy, title=f'Check {uav}', incident=uav)
                    self.blocked[task_id] = 'No safe observation point yet'
            if not all_found:
                for target in self.targets.candidates():
                    if self.verify_tries.get(target['id'], 0) < VERIFY_TRIES:
                        task_id = f'confirm-{target["id"]}'
                        self.tasks[task_id] = Goal(task_id, 'confirm', target['xy'],
                                                   title='Confirm target', target=target['id'])
                        self.blocked[task_id] = 'No safe second view yet'
            for drone in self.drones.values():
                for task in (drone.goal, drone.switch_to):
                    if task is not None and task.kind != 'takeoff':
                        self.tasks[task.id] = task
            # Keep Check ahead of Confirm, even when someone's already flying a different leg.
            for kind in ('check', 'confirm'):
                if kind == 'confirm' and all_found:
                    continue
                while True:
                    choices = []
                    for drone in ready:
                        field = fields[drone.id]
                        if field is None or not self._can_switch(drone, kind, now):
                            continue
                        task = (self._check_task(drone, field, now) if kind == 'check'
                                else self._confirm_task(drone, field, self._excluded(drone, now)))
                        if task is not None:
                            cost = field[0][self.map.cell(task.xy)]
                            # If arrival times are close, leave the drone doing observation work alone.
                            if drone.goal and drone.goal.kind in ('check', 'confirm'):
                                cost += SWITCH_GAIN_S * SEARCH_SPEED_MPS
                            choices.append((cost, drone.id, drone, task))
                    if not choices:
                        break
                    _, _, drone, task = min(choices)
                    self._switch_task(drone, task, now, poses[drone.id])
                    ready.remove(drone)
            did_work = False
            for drone in sorted(ready, key=lambda d: (d.goal is not None, d.free_since)):
                field = fields[drone.id]
                if all_found or field is None or not self._can_switch(drone, 'search', now):
                    continue
                task = self._ordinary_task(drone, field, now)
                if task is None:
                    task = self._take_over_search(drone, field, fields, now)
                    if task is None:
                        continue
                else:
                    self._switch_task(drone, task, now, poses[drone.id])
                did_work = True
            if did_work:
                self.nothing_since = None
                self.phase = 'search'
            working = any((d.goal is not None and d.goal.kind not in ('home', 'takeoff'))
                          or (d.switch_to is not None and d.switch_to.kind != 'home')
                          for d in self.drones.values())
            fleet_is_up = all(d.airborne or d.crashed for d in self.drones.values())
            if working and not all_found:
                self.nothing_since = None
            elif self.nothing_since is None:
                self.nothing_since = now
            no_work_left = self.nothing_since is not None and now - self.nothing_since >= NOTHING_LEFT_S
            go_home = all_found or (working and fleet_is_up) or no_work_left
            if not go_home:
                return
            if all_found or not working:
                if self.phase != 'home':
                    left = len(frontiers)
                    reason = (f'all {self.targets_total} targets found' if all_found
                              else 'nothing left to explore or search'
                              + (f'; {left} frontiers no drone can reach' if left else ''))
                    self.note(f'{reason}: returning to base')
                    self.phase = 'home'
            for drone in ready:
                if drone.home is None or not self._can_switch(drone, 'home', now, all_found):
                    continue
                goal = Goal(f'home-{drone.id}', 'home', drone.home, title='Return to base')
                if drone.home_since is not None and now - drone.home_since >= HOME_RETRY_S:
                    goal = self._home_nearest(drone, poses[drone.id][0])
                self._switch_task(drone, goal, now, poses[drone.id])

    def _can_switch(self, drone, kind, now, all_found=False):
        if (drone.switch_to or drone.cancel_requested or drone.yield_to is not None or now < drone.wait_until
                or (drone.goal is not None and any(d.switch_to is drone.goal for d in self.drones.values()))):
            return False
        if drone.goal is None:
            return True
        current = drone.goal.kind
        if current == 'takeoff' or drone.passage:
            return False   # Finish crossing before giving up the passage.
        if current in ('check', 'confirm') and drone.observing_since is not None:
            if now - drone.observing_since > FINISH_LOOKING_S:
                return False
        if all_found and current in ('search', 'explore', 'confirm'):
            return True
        return TASK_PRIORITY[kind] > TASK_PRIORITY[current] or kind == current == 'check'

    def _claimed(self, task_id):
        return any(task is not None and task.id == task_id for drone in self.drones.values()
                   for task in (drone.goal, drone.switch_to))

    def _set_roles(self, ready, fields, frontiers):
        """
        Split the fleet between exploring and searching by the work left, both in m^2 of floor: unseen floor behind
        the reachable frontiers (EXPLORE_DEPTH_M per metre of frontier) against seen floor not yet searched. A big
        start room has far more floor to search than frontier to explore, but rooms are only found by exploring: while
        any frontier is reachable, a fleet of 2+ keeps MIN_EXPLORERS explorers (and a fleet of 3+ keeps a searcher
        while there is floor to search).
        """
        reachable = [f for f in frontiers if any(field is not None and math.isfinite(field[0][self.map.cell(f['xy'])])
                                                 for field in fields.values())]
        explore_m2 = sum(f.get('cells', ex.FRONTIER_MIN_CELLS) * ex.RES for f in reachable) * EXPLORE_DEPTH_M
        stats = self.map.stats()
        search_m2 = max(0.0, stats['explored_m2'] - stats['searched_m2'])
        total = explore_m2 + search_m2
        self.explore_share = explore_m2 / total if total else 0.5
        available = [d for d in ready if not any(task and task.kind == 'check'
                                                 for task in (d.goal, d.switch_to))]
        size = len(available)
        views = math.ceil(search_m2 / TARGET_MIN_VIEW_M2)
        # Round halves down, so an even split leaves a standard drone in the middle.
        explorers = min(math.ceil(self.explore_share * size - 0.5), len(reachable))
        if reachable and size >= 2:
            explorers = max(explorers, MIN_EXPLORERS)
        if views and size >= 3:
            explorers = min(explorers, size - 1)
        searchers = min(math.ceil((1 - self.explore_share) * size - 0.5), views, size - explorers)
        if views and size >= 3:
            searchers = max(searchers, 1)
        roles = ['explorer'] * explorers + ['searcher'] * searchers
        roles += ['standard'] * (size - len(roles))
        # Keep existing roles where they fit the new mix.
        for drone in available:
            if drone.role in roles:
                roles.remove(drone.role)
            else:
                drone.role = ''
        for drone in available:
            if not drone.role:
                drone.role = roles.pop(0)

    def _next_task(self, drone, now, pose) -> bool:
        """
        The drone has just finished a task or given one up and calls back for the next one: its next best task from
        where it is now, straight away. Tasks it skipped are left out unless nothing else is left. Check and Confirm
        are still handed out fleet-wide every decision, to the nearest drone.
        """
        if self.phase != 'search' or self.finished or pose is None or pose[3] > POSE_MAX_AGE_S:
            return False
        if not self.full_search and self.targets.summary()['found_count'] >= self.targets_total:
            return False
        with self.map.lock:
            field = self.map.costs_from(pose[0][:2])
            if field is None:
                return False
            # The frontier tasks are rebuilt every decision; refresh them now so the answer is current.
            frontiers = self.map.frontiers()
            ids = {f['id'] for f in frontiers}
            for task_id in [t for t, task in self.tasks.items()
                            if task.kind == 'explore' and t not in ids and not self._claimed(t)]:
                del self.tasks[task_id]
            for f in frontiers:
                self.tasks.setdefault(f['id'], Goal(f['id'], 'explore', f['xy'],
                                                    title=f'Explore {self._compass(f["xy"])} frontier'))
            task = self._ordinary_task(drone, field, now)
            if task is None and drone.skipped:
                drone.skipped.clear()            # nothing else it can do: try the skipped tasks again
                task = self._ordinary_task(drone, field, now)
        if task is None:
            return False
        self._switch_task(drone, task, now, pose)
        return True

    def _ordinary_task(self, drone, field, now):
        exclude = self._excluded(drone, now)
        choices = []
        for task in self.tasks.values():
            if task.kind not in ('search', 'explore') or self._claimed(task.id) or exclude(task.xy):
                continue
            cell = self.map.cell(task.xy)
            if self.map.inside(cell) and math.isfinite(field[0][cell]):
                choices.append((field[0][cell], task))
        claimed = [(d.goal.xy, d.goal.yaw) for d in self.drones.values() if d is not drone
                   and d.goal and d.goal.kind == 'search']
        view = self.map.best_view(field, claimed=claimed, exclude=exclude, speed=SEARCH_SPEED_MPS, dwell=DWELL_S,
                                  min_gain=ex.MIN_GAIN_M2 if self.full_search else TARGET_MIN_VIEW_M2)
        if view is not None:
            xy, yaw, gain, cost = view
            x, y = self.map.cell(xy) + self.map.k0
            task = Goal(f'search-{x}-{y}-{round(yaw, 2)}', 'search', xy, yaw,
                        title=f'Search {self._compass(xy)} floor', gain=gain)
            if not self._claimed(task.id):
                choices.append((cost, task))
        if not choices:
            return self._approach_goal(drone, field, exclude)
        if drone.role == 'explorer' and EXPLORERS_ONLY_EXPLORE:
            explore = [c for c in choices if c[1].kind == 'explore']
            if explore:
                choices = explore
            else:
                approach = self._approach_goal(drone, field, exclude)    # a frontier seen only through a door
                if approach is not None:
                    return approach

        def preference(choice):
            cost, task = choice
            if ROLE_TASK.get(drone.role) == task.kind:
                cost *= ROLE_PREFERENCE
            if drone.role == 'searcher' and self.map.risk_at(task.xy)[0] >= 3:
                cost += SWITCH_GAIN_S * SEARCH_SPEED_MPS
            return cost, task.id
        return min(choices, key=preference)[1]

    def _check_task(self, drone, field, now):
        exclude = self._excluded(drone, now, check=True)
        for uav, xy in self.incident_xy.items():
            task_id = f'check-{uav}'
            if uav in self.checked or self._claimed(task_id):
                continue
            spot = self._standoff(field, xy, exclude=exclude)
            if spot is not None:
                yaw = math.atan2(xy[1] - spot[1], xy[0] - spot[0])
                return Goal(task_id, 'check', spot, yaw, title=f'Check {uav}', incident=uav)
        return None

    def _switch_task(self, drone, task, now, pose):
        self.tasks[task.id] = task
        self.waiting_tasks.pop(task.id, None)
        self.blocked.pop(task.id, None)
        if drone.goal is not None and drone.in_flight:
            drone.switch_to = task
            return
        if drone.goal is not None:
            self._return_task(drone, now)
        if task.kind == 'check':
            drone.role = 'standard'
        self._start(drone, task, now, pose)

    def _take_over_search(self, drone, field, fields, now):
        if drone.goal is not None:
            return None
        for other in self.drones.values():
            task = other.goal
            if (other is drone or other.id not in fields or fields[other.id] is None or not task
                    or task.kind != 'search' or other.switch_to or other.passage
                    or other.observing_since is not None or other.cancelling_blocked
                    or any(d.switch_to is task for d in self.drones.values())
                    or self._excluded(drone, now, owner=other)(task.xy)):
                continue
            cell = self.map.cell(task.xy)
            if field[0][cell] + SWITCH_GAIN_S * SEARCH_SPEED_MPS < fields[other.id][0][cell]:
                # The new drone waits for the old action to stop before taking ownership.
                drone.switch_to = task
                return task
        return None

    def _home_nearest(self, drone, xyz):
        """Still no route home: fly to the reachable place nearest home and land there (or land here)."""
        with self.map.lock:
            field = self.map.costs_from(xyz[:2])
            others = [d.goal.xy for d in self.drones.values() if d is not drone and d.goal is not None]
            others += [d.last_xyz[:2] for d in self.drones.values() if d is not drone and d.landed and d.last_xyz]
            near = self.map.nearest_reachable(field, drone.home, avoid=others) if field is not None else None
        here = math.dist(xyz[:2], drone.home)
        if near is None or near[1] > here - 1.0:
            return Goal(f'home-{drone.id}', 'home', (float(xyz[0]), float(xyz[1])),
                        title=f'Land here: no route home ({self.map.why})')
        return Goal(f'home-{drone.id}', 'home', near[0], title=f'Return as near base as it can ({near[1]:.1f} m away)')

    def _approach_goal(self, drone, field, exclude):
        """A frontier no drone can reach (a room seen only through a door, say): look at it from the nearest reachable
        safe place that can see it, once, and never from the same place twice. The lidar sees it better from there,
        and the map may open it. Gazebo run 132024: the nearest place in a straight line was the other side of a
        wall; drones flew back to it again and again and saw nothing new."""
        best = None
        for f in self.map.frontiers():
            c = self.map.cell(f['xy'])
            if self.map.inside(c) and math.isfinite(field[0][c]):
                continue
            if self._claimed(f['id']):
                continue
            near = self.map.viewpoint_for(field, f['xy'], APPROACH_M, avoid=self.approach_points)
            if near is None or exclude(near[0]):
                continue
            cost = field[0][self.map.cell(near[0])]
            if best is None or cost < best[0]:
                best = (cost, f, near[0])
        if best is None:
            return None
        _, f, xy = best
        yaw = math.atan2(f['xy'][1] - xy[1], f['xy'][0] - xy[0])
        return Goal(f['id'], 'explore', xy, yaw, title=f'Look at the {self._compass(f["xy"])} frontier '
                    'from closer (no route to it yet)', frontier=tuple(f['xy']))

    def _confirm_task(self, drone, field, exclude):
        """Look again at a sighted target from a new place, VERIFY_RANGE_M away and at least
        VIEW_APART_M from where it was seen, facing it with line of sight on the map."""
        from target_map import VIEW_APART_M
        best = None
        for t in self.targets.candidates():
            if self._claimed(f'confirm-{t["id"]}') or self.verify_tries.get(t['id'], 0) >= VERIFY_TRIES:
                continue
            for r in VERIFY_RANGE_M:
                for k in range(16):
                    a = k * math.pi / 8
                    p = (t['xy'][0] + r * math.cos(a), t['xy'][1] + r * math.sin(a))
                    c = self.map.cell(p)
                    if (not self.map.inside(c) or not math.isfinite(field[0][c]) or exclude(p)
                            or not self.map.safe()[c] or self.map.derived()['clearance'][c] < ex.VIEW_CLEARANCE_M
                            or any(math.dist(p, v) < VIEW_APART_M for v in t['views'])
                            or not self.targets.line_of_sight((p[0], p[1], ALTITUDE_M), t['xy'])
                            or not self._seen_clear(p, t['xy'])):
                        continue
                    cost = field[0][c]
                    if best is None or cost < best[0]:
                        yaw = math.atan2(t['xy'][1] - p[1], t['xy'][0] - p[0])
                        best = (cost, t, p, yaw)
        if best is None:
            return None
        cost, t, p, yaw = best
        return Goal(f'confirm-{t["id"]}', 'confirm', p, yaw, title=f'Verify target at ({t["xy"][0]:.1f}, {t["xy"][1]:.1f})',
                    target=t['id'])

    def _seen_clear(self, a, b) -> bool:
        """The view from a to (just short of) b crosses only cells the drones have seen to be empty. Mapped walls are
        not enough: small-building run, 1 Dec, both real sightings were verified from the far side of walls not yet
        mapped, never seen again, and dropped (0/3 targets)."""
        free = self.map.derived()['free']
        length = math.dist(a, b)
        steps = int(max(0.0, length - 0.45) / ex.RES)            # the target itself may be mapped: stop short of it
        for k in range(1, steps + 1):
            f = k * ex.RES / length
            c = self.map.cell((a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f))
            if not self.map.inside(c) or not free[c]:
                return False
        return True

    def _standoff(self, field, xy, exclude=None):
        """A reachable place CHECK_STANDOFF_M from xy, or the nearest reachable one."""
        best = None
        for r in (CHECK_STANDOFF_M, 1.0, 2.0, 2.5):
            for k in range(16):
                p = (xy[0] + r * math.cos(k * math.pi / 8), xy[1] + r * math.sin(k * math.pi / 8))
                c = self.map.cell(p)
                if (self.map.inside(c) and math.isfinite(field[0][c]) and self.map.safe()[c]
                        and (exclude is None or not exclude(p))
                        and (best is None or field[0][c] < best[0])):
                    best = (field[0][c], p)
            if best:
                return best[1]
        return None

    def _compass(self, xy) -> str:
        homes = [d.home for d in self.drones.values() if d.home]
        if not homes:
            return ''
        cx, cy = sum(h[0] for h in homes) / len(homes), sum(h[1] for h in homes) / len(homes)
        a = math.atan2(xy[1] - cy, xy[0] - cx)
        return COMPASS[int(round(a / (math.pi / 4))) % 8]

    # ----- flying a goal -----
    def _advance(self, drone, now, pose):
        another_drone_wants_this_task = drone.goal is not None and any(
            d is not drone and d.switch_to is drone.goal for d in self.drones.values())
        if drone.in_flight:
            outcome = self._outcome(drone, now)
            if outcome is None:
                if drone.switch_to or another_drone_wants_this_task:
                    self._cancel_leg(drone)
                elif not drone.cancelling_blocked:
                    if drone.yield_to is None:
                        self._check_progress(drone, now, pose)
                return
            drone.in_flight = False
            drone.cancel_requested = False
            if drone.yield_to is not None:
                drone.yield_to = None
                if pose is not None and pose[3] <= POSE_MAX_AGE_S and not self._plan(drone, pose):
                    self._fail_goal(drone, now, f'route lost while yielding: {self.map.why}')
                drone.wait_until = now + YIELD_RECHECK_S
            elif drone.switch_to or another_drone_wants_this_task:
                self._return_task(drone, now)
            elif drone.cancelling_blocked:
                if outcome == 'SUCCEEDED':
                    self._leg_done(drone, outcome, now)
                else:
                    self._fail_goal(drone, now, 'no progress; returned to backlog')
                drone.cancelling_blocked = False
            else:
                self._leg_done(drone, outcome, now)
            return
        if another_drone_wants_this_task:
            self._return_task(drone, now)
            return
        if now < drone.wait_until or pose is None or pose[3] > POSE_MAX_AGE_S:
            return
        if drone.switch_to is not None:
            task = drone.switch_to
            if any(d.goal is task for d in self.drones.values()):
                return
            drone.switch_to = None
            self._switch_task(drone, task, now, pose)
            return
        if drone.goal is None:
            if not drone.airborne and now - drone.decided_at >= DECIDE_EVERY_S:
                drone.decided_at = now
                goal = Goal(f'takeoff-{drone.id}', 'takeoff', tuple(pose[0][:2]), title='Take off')
                self._start(drone, goal, now, pose)
            elif drone.airborne:
                if drone.call_back:
                    drone.call_back = False
                    if self._next_task(drone, now, pose):
                        return
                self._idle(drone, now, pose)
            return
        if drone.hover_until:
            if now >= drone.hover_until:
                self._goal_done(drone, now)
            return
        if drone.leg >= len(drone.points):
            self._arrived(drone, now)
            return
        self._send(drone, now, pose)

    def _return_task(self, drone, now):
        task = drone.goal
        if task.kind == 'search':
            self.waiting_tasks[task.id] = task
        self._history(drone, task, 'pending', now)
        self._release(drone)

    def _cancel_leg(self, drone):
        if not drone.cancel_requested and hasattr(self.transport, 'cancel'):
            drone.cancel_requested = self.transport.cancel(drone.id) is not False
        return drone.cancel_requested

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
        self.waiting_tasks.pop(goal.id, None)
        goal.started = now
        drone.goal, drone.rejects, drone.aborts = goal, 0, 0
        drone.hover_until, drone.observing_since = 0.0, None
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
            self._dump('no-route', drone, pose, goal)
            self._fail_goal(drone, now, f'no route: {self.map.why}')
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

    def _passage_clear(self, drone, line):
        """Find the teammate using this stretch, even if it is hovering between tasks."""
        mine = _samples(line)
        for other in self.drones.values():
            if other is drone:
                continue
            if other.passage is not None and _apart(mine, _samples(other.passage[1])) < PASS_APART_M:
                return other.id
            if other.airborne and other.last_xyz is not None and _apart(mine, [other.last_xyz[:2]]) < PASS_APART_M:
                return other.id
        return None

    def _flying_mates(self, drone) -> list:
        return [d for d in self.drones.values() if d is not drone and d.airborne and not d.crashed and not d.done
                and d.last_xyz is not None]

    def _wait_for(self, drone, blocker, now, pose, keep_clear):
        """Pull aside if there is a clear spot. Otherwise wait here and check again."""
        other = self.drones[blocker]
        if drone.pass_wait is None:
            drone.pass_wait = now
            self.note(f'{drone.id}: waiting for {blocker} to clear the route')
        drone.waiting_for = blocker
        if drone.passage is None and (other.waiting_for != drone.id or not self._goes_first(drone, other)):
            spot = self.map.waiting_spot(tuple(pose[0][:2]), keep_clear,
                                         radius=YIELD_RADIUS_M, gap=PASS_APART_M)
            if spot is not None:
                drone.yield_to = spot
                self.note(f'{drone.id}: yielding to {blocker} at a low-risk spot')
                self._fly_leg(drone, now, pose, spot, None, DOOR_SPEED_MPS)
                return
        if now - drone.pass_wait > PASS_WAIT_S and drone.passage is None:
            self._fail_goal(drone, now, f'{blocker} kept the route blocked')
            return
        drone.wait_until = now + YIELD_RECHECK_S

    def _active_line(self, drone):
        if drone.passage is not None:
            return _samples(drone.passage[1])
        if drone.in_flight and drone.sent_xy is not None and drone.last_xyz is not None:
            return _samples((drone.last_xyz[:2], drone.sent_xy))
        return [drone.last_xyz[:2]] if drone.last_xyz is not None else []

    def _teammate_in_the_way(self, drone, here, point):
        """Check the whole next leg, including a teammate holding position."""
        leg = _samples((here, point))[1:]
        for other in self._flying_mates(drone):
            line = self._active_line(other)
            if not line:
                continue
            if all(math.dist(q, p) + 1e-6 >= min(PASS_APART_M, math.dist(here, p)) for q in leg for p in line):
                continue             # already close is OK only when the new leg moves us apart
            return other
        return None

    @staticmethod
    def _goes_first(drone, other) -> bool:
        """Of two drones each waiting for the other to clear a passage, the one that has waited longest keeps its
        goal (then the lower id); the other gives its goal up and moves on, which clears the way."""
        mine = drone.pass_wait if drone.pass_wait is not None else float('inf')
        theirs = other.pass_wait if other.pass_wait is not None else float('inf')
        return (mine, drone.id) < (theirs, other.id)

    def _send(self, drone, now, pose):
        here = tuple(pose[0][:2])
        point = drone.points[drone.leg]
        takeoff = drone.goal.kind == 'takeoff'
        stretch = None if takeoff else self._stretch(drone, pose)

        # The reservation follows the whole crossing, including replans midway through.
        self._clear_passage(drone, pose)
        if stretch is not None and drone.passage is None:
            blocker = self._passage_clear(drone, stretch[1])
            if blocker is not None:
                keep_clear = self._active_line(self.drones[blocker]) + _samples(stretch[1])[1:]
                self._wait_for(drone, blocker, now, pose, keep_clear)
                return
        if not takeoff:
            other = self._teammate_in_the_way(drone, here, point)
            if other is not None:
                self._wait_for(drone, other.id, now, pose, self._active_line(other))
                return
        if stretch is not None and drone.passage is None:
            drone.passage = stretch
        drone.pass_wait, drone.waiting_for = None, None
        yaw = drone.goal.yaw if drone.leg == len(drone.points) - 1 else None
        speed = DOOR_SPEED_MPS if drone.narrow[drone.leg] else self._speed(drone.goal.kind)
        self._fly_leg(drone, now, pose, point, yaw, speed)

    def _clear_passage(self, drone, pose):
        if drone.passage is None or drone.in_flight or pose is None or pose[3] > POSE_MAX_AGE_S:
            return
        # A result, timeout or task change alone doesn't mean the opening is empty.
        here = tuple(pose[0][:2])
        if math.dist(here, drone.passage[1][-1]) <= 0.25 or _apart([here], _samples(drone.passage[1])) > PASS_APART_M:
            drone.passage = None

    def _fly_leg(self, drone, now, pose, point, yaw, speed):
        zone = self.map.risk_along(pose[0][:2], point)
        if zone['speed'] is not None:
            speed = min(speed, zone['speed'])
        altitude = ALTITUDE_M
        drone.leg_speed, drone.altitude, drone.leg_kinds = round(speed, 2), altitude, zone['kinds']
        drone.sent_xy = tuple(point)
        xyz = (*drone.sent_xy, altitude)
        drone.sent_at, drone.leg_limit = now, leg_time_limit(pose[0], xyz)
        if float(pose[0][2]) < TAKEOFF_BELOW_M:
            drone.leg_limit += 30.0
        self.transport.send_goal(drone.id, xyz, yaw, True, max_speed=speed)
        drone.in_flight = True
        drone.progress_at = now
        drone.progress_distance = math.dist(pose[0], xyz)
        drone.progress_misses = 0
        drone.cancelling_blocked = False

    def _check_progress(self, drone, now, pose):
        """Cancel a stalled search leg; wait for its result before reassigning work."""
        if drone.goal.kind in ('takeoff', 'home') or now - drone.progress_at < PROGRESS_CHECK_S:
            return
        if pose is None or pose[3] > POSE_MAX_AGE_S:
            return  # Missing pose is not evidence that the drone has stopped.
        drone.progress_at = now
        x, y = drone.points[drone.leg]
        distance = math.dist(pose[0], (x, y, drone.altitude))
        if drone.progress_distance - distance >= PROGRESS_MIN_M:
            drone.progress_distance, drone.progress_misses = distance, 0
            return
        drone.progress_misses += 1
        if drone.progress_misses < PROGRESS_MISSES:
            return
        if not self._cancel_leg(drone):
            return  # Goal acceptance may still be pending; try again without issuing a new goal.
        drone.cancelling_blocked = True
        self.note(f'{drone.id}: no waypoint progress for {PROGRESS_MISSES} checks; cancelling before reassignment')

    def _outcome(self, drone, now):
        outcome = self.transport.goal_result(drone.id)
        if (outcome is None and not drone.cancel_requested and now - drone.sent_at > drone.leg_limit
                and self._cancel_leg(drone)):
            self.note(f'{drone.id}: leg over its {drone.leg_limit:.0f} s limit; waiting for cancellation')
        return outcome

    def _leg_done(self, drone, outcome, now):
        if drone.goal is None:
            return
        if outcome == 'SUCCEEDED':
            self._clear_passage(drone, self.transport.pose(drone.id))
            drone.rejects = drone.aborts = 0
            drone.leg += 1
            if drone.leg < len(drone.points) and drone.goal.kind != 'takeoff':
                pose = self.transport.pose(drone.id)
                if pose is not None and not self._plan(drone, pose):   # replan with the map seen on the way
                    self._dump('no-route-any-more', drone, pose, drone.goal)
                    if drone.goal.kind == 'home':
                        drone.home_since = now if drone.home_since is None else drone.home_since
                        self.note(f'{drone.id}: route home lost ({self.map.why}); trying again')
                        self._release(drone)
                        return
                    self._fail_goal(drone, now, f'no route any more: {self.map.why}')
            return
        if outcome == 'REJECTED' and drone.rejects < REJECT_RETRIES:
            drone.rejects += 1
            drone.wait_until = now + RETRY_DELAY_S
            return
        if outcome == 'ABORTED' and drone.aborts < ABORTS:
            drone.aborts += 1
            drone.wait_until = now + RETRY_DELAY_S
            return
        if drone.goal.kind == 'home':
            self._finish_home(drone, now, where='landed where it was: the flight home kept failing')
            return
        self._fail_goal(drone, now, f'leg {outcome.lower()}')

    def _arrived(self, drone, now):
        goal = drone.goal
        if goal.kind in ('search', 'confirm', 'check'):
            drone.observing_since = now
            drone.hover_until = now + (DWELL_S if goal.kind == 'search' else OBSERVE_S)
            return
        if goal.kind == 'explore':
            if goal.frontier is None:
                self.map.visited_frontiers.append(goal.xy)
            else:
                self.approach_points.append(goal.xy)
        if goal.kind == 'home':
            off = math.dist(goal.xy, drone.home) if drone.home is not None else 0.0
            self._finish_home(drone, now, where='home' if off < 0.5 else (
                f'landed {off:.1f} m from base: no route the rest of the way' if goal.title.startswith('Return')
                else 'landed where it was: no route home'))
            return
        self._goal_done(drone, now)

    def _goal_done(self, drone, now):
        goal = drone.goal
        if goal.kind == 'confirm' and goal.target is not None:
            self.verify_tries[goal.target] = self.verify_tries.get(goal.target, 0) + 1
            confirmed = any(t['id'] == goal.target and t['confirmed'] for t in self.targets.targets)
            if not confirmed and self.verify_tries[goal.target] >= VERIFY_TRIES:
                t = next(t for t in self.targets.targets if t['id'] == goal.target)
                self.note(f'{drone.id}: the sighting at ({t["xy"][0]:.1f}, {t["xy"][1]:.1f}) was not seen again; '
                          'not counted as a target')
        if goal.kind == 'check':
            self.checked[goal.incident] = 'crashed'       # in the sim a downed drone is never relaunched
            self.note(f'{drone.id} checked {goal.incident}: crashed; not relaunched')
        self._history(drone, goal, 'completed', now)
        self._release(drone)
        drone.decided_at = -1e9
        drone.skipped.clear()          # finished something: what it skipped before may work from here
        drone.call_back = True

    def _fail_goal(self, drone, now, why):
        goal = drone.goal
        self.note(f'{drone.id}: {goal.title.lower()} dropped ({why}); switching to its next best task')
        drone.skipped.append(goal.xy)
        # Another drone may still have a way in: the task stays open to the others.
        self.blocked[goal.id] = why
        if goal.kind == 'search':
            self.waiting_tasks[goal.id] = goal
        self._history(drone, goal, 'blocked', now)
        self._release(drone)
        drone.call_back = True

    def _finish_home(self, drone, now, where='home'):
        if drone.goal is not None:
            self._history(drone, drone.goal, 'completed' if where == 'home' else 'failed', now)
        self._release(drone)
        self.note(f'{drone.id} {"is home" if where == "home" else where}; landing')
        self._land(drone)
        drone.done = True

    def _drop(self, drone, why, failed=False, blacklist=False):
        """Stop the drone's goal now (a new one is chosen next decision)."""
        if drone.goal is not None:
            if blacklist:
                drone.skipped.append(drone.goal.xy)
            self._history(drone, drone.goal, 'failed' if failed else 'cancelled', self.now())
        if hasattr(self.transport, 'cancel'):
            self.transport.cancel(drone.id)
        self._release(drone)
        drone.switch_to = None
        drone.decided_at = -1e9

    def _release(self, drone):
        drone.yield_to, drone.sent_xy = None, None
        drone.goal, drone.points, drone.narrow, drone.leg = None, [], [], 0
        drone.single, drone.pass_wait, drone.waiting_for = [], None, None
        self._clear_passage(drone, self.transport.pose(drone.id))
        drone.in_flight, drone.hover_until = False, 0.0
        drone.cancel_requested, drone.cancelling_blocked = False, False
        drone.observing_since = None
        drone.wait_until = 0.0
        drone.free_since = self.now()

    def _land(self, drone):
        if hasattr(self.transport, 'land') and not drone.landed:
            self.transport.land(drone.id)
            drone.landed = True

    def _history(self, drone, goal, status, now):
        self.history.append({'task': goal.id, 'kind': goal.kind, 'title': goal.title, 'label': goal.title,
                             'status': status, 'uav': drone.id, 't': round(now, 1),
                             'xy': [round(goal.xy[0], 2), round(goal.xy[1], 2)]})

    # ----- record -----
    def summary(self) -> dict:
        tasks = [dict(h, uav=None) for h in self.history[-12:]]
        for drone in self.drones.values():
            if drone.goal is not None:
                g = drone.goal
                tasks.append({'task': g.id, 'kind': g.kind, 'title': g.title, 'label': g.title, 'status': 'running',
                              'uav': drone.id, 'xy': [round(g.xy[0], 2), round(g.xy[1], 2)]})
        for task in self.tasks.values():
            if any(d.goal is not None and d.goal.id == task.id for d in self.drones.values()):
                continue
            incoming = next((d.id for d in self.drones.values() if d.switch_to is task), None)
            why = self.blocked.get(task.id)
            tasks.append({'task': task.id, 'kind': task.kind, 'title': task.title, 'label': task.title,
                          'status': 'waiting' if incoming else 'blocked' if why else 'pending',
                          'uav': incoming, 'reason': why, 'xy': [round(v, 2) for v in task.xy]})
        drones = {}
        for drone in self.drones.values():
            pose = self.transport.pose(drone.id)
            drones[drone.id] = {'role': drone.role, 'task': drone.goal.id if drone.goal else None,
                                'job': drone.goal.kind if drone.goal else None, 'goal': drone.goal.title if drone.goal else None,
                                'leg': drone.leg, 'legs': len(drone.points),
                                'xyz': [round(v, 2) for v in pose[0]] if pose else None,
                                'pose_age_s': round(pose[3], 2) if pose else None, 'crashed': drone.crashed,
                                'waiting_for': drone.waiting_for, 'yielding': drone.yield_to is not None,
                                'landed': drone.landed, 'airborne': drone.airborne, 'zone': drone.zone[1], 'zone_level': drone.zone[0],
                                'leg_speed': drone.leg_speed if drone.goal else None,
                                'altitude': drone.altitude if drone.goal else None, 'leg_zones': drone.leg_kinds}
        targets = self.targets.summary()
        targets['total'] = self.targets_total
        return {'run_id': self.run_id, 'mode': 'explore', 'full_search': self.full_search, 'phase': self.phase,
                't': self.now(), 'finished': self.finished, 'tasks': tasks, 'drones': drones,
                'explore_share': round(self.explore_share, 2), 'incident_checks': dict(self.checked),
                'notes': self.notes[-40:], 'targets': targets, 'explore': self.map.stats(),
                'frontiers': len(self.map.frontiers()), 'risk': self.map.risk_stats()}

    def write_record(self) -> None:
        if self.out_dir is None:
            return
        self.out_dir.mkdir(parents=True, exist_ok=True)
        record = self.summary()
        record['notes'] = self.notes                  # all of them (the live summary keeps the last 40)
        tmp = self.out_dir / 'mission.json.tmp'
        tmp.write_text(json.dumps(record, indent=1, default=str))
        tmp.replace(self.out_dir / 'mission.json')
        now = self.now()
        if now - getattr(self, '_snap_t', -1e9) >= 2.0:
            self._snap_t = now
            snap = json.dumps({**self.map.snapshot(), 't': now}, separators=(',', ':'))
            tmp = self.out_dir / 'explore.json.tmp'
            tmp.write_text(snap)
            tmp.replace(self.out_dir / 'explore.json')


def _samples(line, step: float = 0.2) -> list:
    out = [tuple(line[0])]
    for a, b in zip(line, line[1:]):
        n = max(1, int(math.ceil(math.dist(a, b) / step)))
        out += [(a[0] + (b[0] - a[0]) * t / n, a[1] + (b[1] - a[1]) * t / n) for t in range(1, n + 1)]
    return out


def _apart(a, b) -> float:
    return min(math.dist(p, q) for p in a for q in b)


def yaw_of(q) -> float:
    x, y, z, w = q
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
