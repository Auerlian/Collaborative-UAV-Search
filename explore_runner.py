"""Assign one task at a time using the map and sightings the drones share.

The mission chooses where to go. The flight interface moves the drone and reports the result.
"""
from __future__ import annotations

from dataclasses import dataclass, field
import json
import math
from pathlib import Path
import time

import numpy as np
from scipy import ndimage

import exploration as ex
import task_allocation as ta
import room_mission as rm
from mission_flight import CrashWatch, leg_time_limit, POSE_MAX_AGE_S, REJECT_RETRIES, RETRY_DELAY_S
from target_map import TargetMap

ALTITUDE_M = rm.SEARCH_ALTITUDE_M
CLIMB_TOL_M = 0.1              # below a raised leg's altitude by more than this: climb in place before flying it
TAKEOFF_BELOW_M = 0.9
SEARCH_SPEED_MPS = 0.5         # cap while exploring and searching: the camera must see what it flies past ...
COVER_MAX_SPEED_MPS = 1.0      # ... and floor counts as searched only below this speed (was 0.6, but drone_flight
                               # ignores max_speed and flies 0.76 m/s on a 1 m goal, faster on longer ones: floor
                               # was searched only while hovering at viewpoints, never on the way)
TRAVEL_MPS = 1.0               # average speed when scoring viewpoints (stops at every waypoint included)
CAMERA_FRESH_S = 4.0           # wall seconds since the last camera frame (2 Hz sim at 0.2x real time = one per 2.5 s;
                               # 2.0 s skipped a fifth of the time on a CPU-only machine)
DOOR_SPEED_MPS = 0.3
HOME_SPEED_MPS = 0.8
DWELL_S = 3.0                  # hover at a search viewpoint (without a deployed plan)
ABORTS = 2
DECIDE_EVERY_S = 2.0
GOAL_SPACING_M = 2.0           # teammates' goals closer than this are not taken
TEAM_APART_M = 1.5             # ... nor a goal this close to where a flying teammate is now (small-building run,
                               # 1 Dec: a goal 0.4 m from a hovering teammate; when both set off, one flew through the
                               # other's spot, and both went down)
RESTART_WINDOW_S = 20.0        # the same task started RESTART_MAX times within this (sim) without finishing ...
RESTART_MAX = 3                # ... is skipped by that drone
LOC_WINDOW_S = 4.0             # kidnap watch: over this long (sim) ... (PX4 takes a GPS jump in gradually: 1.7 m of a
                               # 3.4 m kidnap within 2.4 s, Gazebo 2 Dec 09:36; 1 s windows never crossed the line)
LOC_JUMP_M = 1.5               # ... PX4 says it moved this much further than SLAM does: it was moved, SLAM did not see it
RELOC_TOL_M = 1.0              # SLAM has relocalised when it is where PX4's movement puts it, within this ...
RELOC_HOLD_S = 3.0             # ... for this long (sim): one agreeing sample could be SLAM passing through
RELOC_TIMEOUT_S = 180.0        # not relocalised after this long (sim): unresolved, and it stays on the ground
SLAM_RUNAWAY_M = 3.0           # SLAM says it moved this much further than PX4 does within LOC_WINDOW_S: SLAM has
                               # diverged (seed 111, 5 Dec: FAST-LIO ran to 99 m off within 13 s). Larger than a loop
                               # closure's correction, so those do not land a drone
ALIGN_HISTORY_S = 60.0         # healthy SLAM/PX4 samples kept to fit the rotation between their frames ...
ALIGN_MIN_PATH_M = 2.0         # ... from at least this much travel; else only distances can be compared
ALIGN_MAX_RESIDUAL_M = 0.5     # ... and only if SLAM and PX4 agree this well once rotated
POSE_LOST_S = 20.0            # wall seconds without a SLAM pose while flying: counted as down (backup to CrashWatch)
PROGRESS_CHECK_S = 1.0
PROGRESS_MIN_M = 0.12          # cumulative progress towards the active waypoint
PROGRESS_MISSES = 3            # consecutive checks without enough progress
HEARTBEAT_STILL_MPS = 0.08     # near-stationary, allowing for pose noise
HEARTBEAT_STILL_S = 6.0        # simulation seconds before checking a stalled flight
HEARTBEAT_MAX_RETRIES = 2      # per task, never issue concurrent flight goals
HEARTBEAT_HEALTH_WAIT_S = 20.0 # simulation seconds to recover health after cancellation
PROGRESS_ARRIVED_M = 0.35      # this close to the waypoint the drone is turning or settling: not checked (drone_flight
                               # turns in place at 20 deg/s, so a 90 deg turn took 4.5 s and the 3 s check cancelled
                               # search legs at their viewpoint: 13 "no progress" drops in 2 min, Gazebo 1 Dec 16:19)
NEAR_WAYPOINT_M = 0.1          # already within the flight controller's 0.15 m per-axis arrival tolerance
# A task a drone could not finish is skipped by that drone until it finishes another one; it takes the next best
# task at once, and the skipped one stays open to the others (no time-based blocking).
STALL_END_S = 180.0            # no new floor mapped or searched (STALL_GAIN_M2) and no target found this long (sim):
STALL_GAIN_M2 = 2.0            # ... the mission ends and the drones fly home
NOTHING_LEFT_S = 20.0          # no goal for any drone this long (sim): everything reachable is explored and searched
RECHECK_MAX_ATTEMPTS = 6       # bounded fleet-wide second look, including failed or blocked attempts
RECHECK_LIMIT_S = 120.0        # simulation seconds; wait for a safe passage before changing a flight
CHECK_STANDOFF_M = 1.5
VERIFY_RANGE_M = (1.2, 1.8, 3.2)   # a target sighted but not confirmed is looked at once from this close, facing it
                               # (from where it was seen most clearly, when that is close enough, _confirm_task) ...
VERIFY_TRIES = 1               # ... and that one look decides it (target_map.VERIFY_CONFIRM_SIGHTINGS), as a person checks
VERIFY_WAIT_S = 60.0           # a verify (or crash check) is never dropped for traffic: after this long waiting it tries
                               # another view of the same target (teammates' run, 5 Dec: dropped after 8-10 s, 3 times)
TARGET_MIN_VIEW_M2 = 2.0       # hunting targets: smaller views wait (Gazebo run 032640 spent minutes on 1-3 m^2 ones)
OBSERVE_S = 3.0
VERIFY_FRAMES = 3              # a verify look lasts until the detector has returned this many frames taken at the point
VERIFY_LOOK_MAX_S = 20.0       # ... or this long (sim); it ends at once when the target is confirmed. The detector runs
                               # 3 frames/s of wall time across three cameras, about 0.2 frames per sim second each at
                               # the sim's 0.2x: a 5 s look got 1 frame (live seed 131 hard, 5 Dec)
VERIFY_LATE_S = 2.5            # frames taken this long after a look still count while the drone is at its verify point
VERIFY_NEAR_M = 0.8            # ... (within this): the detector's frames come late and bunched (live seed 131 hard,
                               # 5 Dec: none in the 5 s look, three at 0.9 just after it, from the verify point)
VERIFY_JUDGE_S = 5.0           # a look is judged this long after it ends, once those frames' results are in (5 Dec: a
                               # frame taken 0.1 s after the look was judged "not seen" saw the target at 2.8 m)
VERIFY_SETTLE_S = 1.0          # frames that end a look (VERIFY_FRAMES) are taken this long after arriving, facing the
VERIFY_FACING_DEG = 20.0       # candidate to within this: on a faster machine (a higher real-time factor) the detector
                               # returns ~1.5 frames per sim second per drone instead of ~0.2, and three frames came back
                               # while the drone was still turning to face it: the look ended with none of it in view
VERIFY_AGAIN_MAX = 1           # a candidate written off by its look but sighted again gets this many more looks
FINISH_LOOKING_S = 2.0         # If they're already looking, give them their last second.
SWITCH_GAIN_S = 3.0            # A small shortcut isn't worth turning a teammate around.
ROLE_PREFERENCE = 0.65        # Preferred work looks closer, but any drone can help.
EXPLORE_DEPTH_M = 3.0          # each metre of frontier stands for this much unseen floor (a room behind a
                               # door is often more): explore work and search work are both compared in m^2
EXPLORE_WEIGHT = 2.0           # unseen floor counts double: rooms are only found by exploring, and seen floor waits
UNREACHED_SHARE = 0.5          # a frontier with no route yet still counts this much (an explorer looks at it from
                               # closer; Gazebo run 1 Dec 16:19: every frontier was behind a doorway the planner
                               # could not route through yet, so the explore share was 0 and all 3 drones searched)
EXPLORE_VALUE = 0.6            # an explore task is worth this share of the unseen floor behind it (m^2): what the drone
                               # sees well on the way; the rest becomes search work
MAX_PATCHES = 12               # search patches scored per decision (the largest)
MAX_FURNITURE_TASKS = 4        # pieces of furniture (map features) with the most unseen top or legroom scored per decision
FURNITURE_MIN_M2 = 0.3         # ... at least this much of it unseen
PATCH_MIN_GAIN_M2 = 0.3        # a patch's viewpoint must show at least this much of it
KEEP_UNKNOWN_M2 = 1000.0       # the value given to a drone's own task that came with none
FRAGMENT_MERGE_M = 2.5         # frontier fragments this close (goal to goal, chained) are one explore task
FRAGMENT_MIN_SHARE = 0.35      # a frontier fragment is worth at least this share of its region's unseen floor
TASK_MATCH_M = 1.5             # an explore region keeps its id while one of its goals stays within this
MIN_EXPLORERS = 1              # while any frontier is left, a fleet of 2+ keeps at least this many explorers
ROLE_LEAN = 0.3                # explore share above 0.8 (or below 0.2): half the standard drones specialise too
EXPLORERS_ONLY_EXPLORE = True  # an explorer searches only when it has no frontier to go to (with the 0.65 preference
                               # alone, a search view 1 m away beat a doorway frontier 2 m away: nobody left the room)
TASK_PRIORITY = {'check': 100, 'confirm': 80, 'search': 50, 'explore': 50, 'home': 0}
ROLE_TASK = {'explorer': 'explore', 'searcher': 'search'}
APPROACH_M = 6.0               # a frontier no drone can reach is looked at from the reachable place nearest it ...
APPROACH_AGAIN_M2 = 15.0       # ... and from the same place again only once this much more floor has been mapped
APPROACH_AGAIN_S = 60.0        # ... and this long (sim) has passed (5 m^2 alone: the same spot came straight back while
                               # the map grew, Gazebo run 2 Dec 01:25)
LAND_APART_M = 1.0             # a landing spot this close to a landed teammate is taken
HOME_BLOCKED_MAX = 3           # a flight home given up this many times: land where it is
HOME_RETRY_S = 30.0            # no route home: keep trying this long (the map fills in), then go as near as possible
IDLE_NOTE_S = 10.0             # a drone with nothing it can reach this long says why (and the planner's map is saved)
DUMPS_MAX = 40
MAP_SAVE_S = 60.0              # the planner's map is also saved this often (planner/*-map.npz), to check doorways after a run
PASS_LOOKAHEAD_M = 4.0         # a single-file stretch this far ahead on the route is reserved before flying towards it
PASS_APART_M = 1.2             # another drone's reserved stretch or position this close to ours: wait
YIELD_RADIUS_M = 1.5           # pull aside nearby; keep the task
MAKE_WAY_M = 2.5               # a drone with no task moves this far at most to clear a teammate's route
YIELD_RECHECK_S = 1.0
PASS_WAIT_MOVING_S = 30.0      # ... or this long if the teammate in the way is moving (it clears the way soon)
MOVING_MPS = 0.08              # a teammate flying at least this fast counts as moving
TIMING_FRESH_S = 1.0           # a teammate's position this recent (sim s) lets its timing decide a crossing
ARRIVE_MPS = (0.3, 1.0)        # this drone reaches a point along its leg at these speeds (slowest, fastest)
SPEED_SPREAD = 0.4             # a teammate keeps within this share of its measured speed
TIMING_MARGIN_S = 1.0          # ... and the two must be this far apart in time at every close place
PASS_WAIT_S = 8.0              # waited this long (sim) for a teammate to clear the way: switch to the next best task
                               # and leave this one to the others (was 60 s; Gazebo run 1 Dec 16:19: drone3 waited
                               # behind drone2 for most of a minute while drone2 hovered over a search view)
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
    recheck: bool = False            # second-look search, not evidence of detector confirmation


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
    wait_context: dict | None = None                  # recorded geometry behind the most recent wait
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
    heartbeat_still_since: float | None = None
    heartbeat_cancel: bool = False
    heartbeat_pending_since: float | None = None
    heartbeat_retries: int = 0
    zone: tuple = (0, 'open')                         # the risk zone it is in (level, kind)
    leg_speed: float | None = None                    # what mission control allows on its current leg ...
    altitude: float = ALTITUDE_M                      # ... and the height it flies it at
    leg_kinds: list = field(default_factory=list)
    yield_to: tuple | None = None
    yielded: bool = False           # pulled aside once already while waiting for this passage
    sent_xy: tuple | None = None
    leg_start_xy: tuple | None = None
    climbing: bool = False          # the leg sent is a climb in place before a leg over low furniture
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
    home_blocked: int = 0                             # times its flight home was given up (blocked, no progress)
    reroute: str | None = None                        # a teammate went down near its route ('replan') or goal ('drop')
    starts: list = field(default_factory=list)        # [(kind, x, y), t] of recent task starts (restart-loop guard)
    recalled: bool = False                            # sent home from Mission Control: no tasks until launched again
    power_cut_at: float | None = None                 # Mission Control cut its power (crash test): when
    loc_samples: list = field(default_factory=list)   # [(t, SLAM xy, PX4 (east, north, resets m))]: kidnap watch
    loc_lost: dict | None = None                      # its localisation was lost: cause, state, evidence (_lose_localisation)
    loc_history: list = field(default_factory=list)   # healthy [(t, SLAM xy, PX4 xy)]: the frames' rotation (_fit_rotation)


class ExploreRunner:
    def __init__(self, fleet, transport, *, run_id: str, out_dir: Path | None = None, clock=time.monotonic,
                 targets_total: int, full_search: bool = False):
        self.transport, self.run_id, self.out_dir, self.clock = transport, run_id, out_dir, clock
        self.t0 = clock()
        self.targets_total, self.full_search = int(targets_total), bool(full_search)
        self.map = ex.ExploreMap()
        self.targets = TargetMap(None, [], verify_confirms=True)   # camera set by set_camera (the drone model)
        roles = ('explorer', 'standard', 'searcher') if len(fleet) == 3 else ('standard',) * len(fleet)
        self.drones = {u: XDrone(u, role) for u, role in zip(fleet, roles)}
        self.explore_share = 0.5
        self.work_m2 = {'explore': 0.0, 'search': 0.0}   # the work behind explore_share (for Mission Control)
        self.next_assignment = 0.0
        self.tasks: dict[str, Goal] = {}
        self.waiting_tasks: dict[str, Goal] = {}
        self.checked: dict[str, str] = {}
        self.blocked: dict[str, str] = {}
        self.incident_xy: dict[str, tuple] = {}
        self.notes, self.history = [], []             # history: finished goals, for Mission Control
        self.phase = 'search'                         # search -> home (nothing left) or landing (all found) -> done
        self.finished = False
        self.stopped_t = None                         # all targets found: the mission time it stopped at
        self.land_all = False                         # ... and every drone is to land where it is (next tick)
        self.nothing_since = None
        self.recheck_started = None
        self.recheck_finished = False
        self.recheck_attempted = set()
        self.last_coverage_frame = {}  # per-UAV acquisition time; reject duplicate or old frames
        self.stall_mark, self.stall_since = None, 0.0    # (explored + searched m^2, found) and when it last grew
        self.verify_tries = {}                        # target id -> verification flights so far
        self.verify_looks = {}                        # drone id -> [[start, end or None, target, point, frames, yaw]]
        self.verify_pending = []                      # [(target id, drone id, look end)]: judged VERIFY_LATE_S later
        self.verify_failed = {}                       # target id -> when its look was judged "not seen"
        self.verify_again = {}                        # target id -> extra looks given after it was sighted again
        self.done_views = set()                       # search viewpoints already flown and looked from
        self._layout_cache, self._layout_warned = (None, None), False     # rooms (mission_risk), per map version
        self._task_ids, self._next_task_id = [], 0    # stable ids of explore regions while the map grows
        self.allocation = []                          # the last fleet assignment: utility and factors per drone
        self.approach_points = []                     # ... and the places they were looked at from
        self.dumps = 0
        self.next_map_save = MAP_SAVE_S
        self.note(f'exploration mission: {self.targets_total} hidden targets to find; nothing else is known '
                  f'about the building{" (full search: every reachable space)" if self.full_search else ""}')

    # ----- inputs from ROS (any thread) -----
    def set_camera(self, camera: dict) -> None:
        self.targets = TargetMap(camera, [], verify_confirms=True)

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
        """origin_xy: the lidar's (x, y), or (x, y, z) so the map knows the rays' heights (low furniture flown over)."""
        self.map.add_scan(origin_xy, points_xyz)

    def on_detections(self, uav: str, stamp: float, pose, boxes, width: int, height: int) -> None:
        drone = self.drones.get(uav)
        if drone is None or drone.crashed or not self.targets.fx:
            return
        if self.phase != 'search':          # all found (or nothing left): a sighting on the way home is not a 4th of 3
            return
        # At a verify point, hovering and facing the candidate: its sightings confirm (one look, close by).
        verifying = self._in_verify_look(uav, stamp, pose)
        context = {'job': drone.goal.kind if drone.goal else None, 'speed': round(drone.speed, 2)}
        if drone.loc_lost is not None and not drone.loc_lost.get('relocalised'):
            for box in boxes:                   # its pose is wrong: kept out of the shared targets
                self.targets.decide(uav, stamp, 'drone localisation lost', context,
                                    conf=float(box.get('confidence', 0.0)))
            return
        if pose is not None:
            self._count_look_frame(uav, stamp, pose)
        if pose is None:                    # no navigation pose within target_map.POSE_MATCH_S of the image
            for box in boxes:
                self.targets.decide(uav, stamp, 'no pose at the image time', context,
                                    conf=float(box.get('confidence', 0.0)))
            return
        # The detector publishes even empty frames, stamped at acquisition; pose is matched to that stamp.
        # Calibration freshness is not image evidence. A repeated or older frame adds no new heading.
        if (math.isfinite(stamp) and stamp > 0 and stamp > self.last_coverage_frame.get(uav, -math.inf)
                and width > 0 and height > 0 and 0.8 <= float(pose[2]) <= 1.6):
            self.last_coverage_frame[uav] = stamp
            self.map.add_view(pose[:2], pose[3], record_heading=True, mark_searched=False)
        before = self.targets.summary()['found_count']
        for box in boxes:
            # Only on floor the drones have seen to be empty: a box through an unmapped outer wall was placed
            # 2 m outside the building (Gazebo run 023706).
            # On floor the drones have seen to be empty, or on a furniture top they have mapped (a target on a bed).
            hit = self.targets.add(uav, stamp, pose, box, width, height, context=context,
                                   heights=self.map.surface_heights, verifying=verifying,
                                   accept=lambda xy: self.map.near_free(xy) or self.map.on_furniture(xy))
            # Written off by its look, but seen again since: one more look (the look may have missed it).
            if (hit is not None and not hit['confirmed'] and hit['id'] in self.verify_failed
                    and stamp - self.t0 > self.verify_failed[hit['id']]
                    and self.verify_again.get(hit['id'], 0) < VERIFY_AGAIN_MAX):
                self.verify_again[hit['id']] = self.verify_again.get(hit['id'], 0) + 1
                self.verify_tries[hit['id']] = 0
                del self.verify_failed[hit['id']]
                self.note(f'{uav}: sighted the target at ({hit["xy"][0]:.1f}, {hit["xy"][1]:.1f}) again after its verify '
                          'look; it gets another look')
        after = self.targets.summary()['found_count']
        if after > before:
            # The list is in sighting order, not confirmation order: name the one confirmed just now.
            found = max(self.targets.summary()['found'], key=lambda t: t.get('confirmed_t') or 0.0)
            self.note(f'{uav} confirmed target {after} of {self.targets_total} at '
                      f'({found["xy"][0]:.1f}, {found["xy"][1]:.1f})')
            if not self.full_search and after >= self.targets_total and self.stopped_t is None:
                self._all_found_at(self.now())

    def _in_verify_look(self, uav, stamp, pose=None):
        """
        The frame was taken during one of this drone's verify looks (by its own acquisition time, however late its
        result arrives), or up to VERIFY_LATE_S after it while the drone was still at its verify point. Without a
        usable stamp: whether the drone is looking now. Returns the id of the candidate looked at (only its sightings
        count for the look), or None.
        """
        drone = self.drones[uav]
        if not (math.isfinite(stamp) and stamp > 0):
            looking = drone.goal is not None and drone.goal.kind == 'confirm' and drone.observing_since is not None
            return drone.goal.target if looking else None
        t = stamp - self.t0
        for start, end, target, point, *_ in reversed(self.verify_looks.get(uav, ())):
            if t < start - 0.2:
                continue
            if end is None or t <= end:
                return target
            if (t <= end + VERIFY_LATE_S and pose is not None
                    and math.dist((float(pose[0]), float(pose[1])), point) <= VERIFY_NEAR_M):
                return target
        return None

    def _look_done(self, drone) -> bool:
        """A verify look ends early once its target is confirmed or VERIFY_FRAMES frames from the point are back."""
        if drone.goal is None or drone.goal.kind != 'confirm' or drone.goal.target is None:
            return False
        if any(t['id'] == drone.goal.target and t['confirmed'] for t in self.targets.targets):
            return True
        look = next((lk for lk in self.verify_looks.get(drone.id, ()) if lk[1] is None), None)
        return look is not None and look[4] >= VERIFY_FRAMES

    def _count_look_frame(self, uav, stamp, pose):
        """
        A detector frame (with boxes or none) taken at the point of this drone's open verify look, settled there and
        facing the candidate. Counted in frames, not seconds, so a look lasts as long on a fast machine as on the VM.
        """
        if pose is None or not (math.isfinite(stamp) and stamp > 0):
            return
        t = stamp - self.t0
        for look in self.verify_looks.get(uav, ()):
            if (look[1] is None and t >= look[0] + VERIFY_SETTLE_S
                    and math.dist((float(pose[0]), float(pose[1])), look[3]) <= VERIFY_NEAR_M
                    and self._facing(pose, look[5] if len(look) > 5 else None)):
                look[4] += 1

    @staticmethod
    def _facing(pose, yaw) -> bool:
        """The camera points within VERIFY_FACING_DEG of yaw (always, with no yaw or no heading in the pose)."""
        if yaw is None or len(pose) < 4 or not math.isfinite(float(pose[3])):
            return True
        off = (float(pose[3]) - yaw + math.pi) % (2 * math.pi) - math.pi
        return abs(math.degrees(off)) <= VERIFY_FACING_DEG

    def _judge_verifies(self, now):
        """Looks whose late frames have had VERIFY_JUDGE_S to arrive: a candidate still not confirmed is written off."""
        keep = []
        for target_id, uav, end in self.verify_pending:
            t = next((x for x in self.targets.targets if x['id'] == target_id), None)
            if t is None or t['confirmed']:
                continue
            if now < end + VERIFY_JUDGE_S:
                keep.append((target_id, uav, end))
                continue
            self.verify_failed[target_id] = now
            self.note(f'{uav}: the sighting at ({t["xy"][0]:.1f}, {t["xy"][1]:.1f}) was not seen in its verify look; '
                      'not counted as a target')
        self.verify_pending = keep
        for uav, looks in self.verify_looks.items():
            self.verify_looks[uav] = [lk for lk in looks if lk[1] is None or now - lk[1] < 30.0]

    def _all_found_at(self, t):
        """
        Every target is found (a find-targets mission): the mission's time stops here, as in the human-run tests,
        and every flying drone lands where it is; none flies home. The landing is done by the next tick (this is
        called from the detector's callback).
        """
        self.stopped_t = t
        self.land_all = True
        self.note(f'all {self.targets_total} targets found at {t:.1f} s: the timer stops and every drone lands '
                  'where it is')

    def _land_all_where_they_are(self):
        self.land_all = False
        self.phase = 'landing'
        for drone in self.drones.values():
            if drone.crashed or drone.done:
                continue
            self._drop(drone, 'all targets found')
            drone.switch_to, drone.passage = None, None
            if drone.airborne and not drone.landed:
                self._land(drone)                      # PX4 lands it straight down where it is
            drone.done = True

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
        if self.land_all:
            self._land_all_where_they_are()
        if self.verify_pending:
            self._judge_verifies(now)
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
        if now >= self.next_map_save and self.out_dir is not None:
            self.next_map_save = now + MAP_SAVE_S
            self._save_map(now)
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
                if drone.loc_lost is not None and not drone.crashed:
                    self._watch_localisation(drone, now, poses[drone.id])    # has SLAM relocalised?
                continue
            pose = poses[drone.id]
            z = float(pose[0][2]) if pose is not None and pose[3] <= POSE_MAX_AGE_S else None
            tilt = self.transport.tilt_deg(drone.id) if hasattr(self.transport, 'tilt_deg') else None
            why = CrashWatch.check(drone, now, tilt, z)
            if why is None and drone.airborne and not drone.done:
                # Backups: CrashWatch needs a fresh SLAM height, and a stale pose reset its timer, so a drone that
                # went down while its pose stopped updating was never declared, kept its task and blocked passages.
                age = math.inf if pose is None else pose[3]
                if age > POSE_LOST_S:
                    why = f'no pose for {age:.0f} s while flying'
            if why is None:
                self._watch_localisation(drone, now, pose)
                continue
            self._declare_crash(drone, now, why)

    def _watch_localisation(self, drone, now, pose):
        """
        The lost-localisation check: PX4's own estimate (simulated GPS + IMU) against SLAM, both ways. drone_flight
        steers on SLAM (its velocities are turned by SLAM's heading, its goals are in SLAM's frame), so a drone whose
        SLAM is wrong cannot fly safely: PX4 lands it on its own estimate.
          moved  PX4 says it moved LOC_JUMP_M further than SLAM does within LOC_WINDOW_S, or PX4 reset its position by
                 that much: it was moved and SLAM did not follow (Gazebo kidnap test, 2 Dec: moved 12 m, the drone flew
                 on for 3 s on the wrong position and crashed).
          slam   SLAM says it moved SLAM_RUNAWAY_M further than PX4 does: SLAM has diverged.
        Landed, it waits for SLAM to relocalise (_watch_recovery).
        """
        px4 = self.transport.px4_xy(drone.id) if hasattr(self.transport, 'px4_xy') else None
        if px4 is None or pose is None or pose[3] > POSE_MAX_AGE_S:
            return
        slam = (float(pose[0][0]), float(pose[0][1]))
        if drone.loc_lost is not None:
            self._watch_recovery(drone, now, slam, px4)
            return
        if not drone.airborne or drone.landed or drone.crashed or drone.done:
            drone.loc_samples.clear()
            return
        drone.loc_samples.append((now, slam, px4))
        while len(drone.loc_samples) > 2 and now - drone.loc_samples[1][0] >= LOC_WINDOW_S:
            drone.loc_samples.pop(0)
        t0, s0, p0 = drone.loc_samples[0]
        if now - t0 < LOC_WINDOW_S:
            return
        ds = math.dist(slam, s0)
        dp = math.dist(px4[:2], p0[:2])
        reset = px4[2] - p0[2]
        if dp - ds > LOC_JUMP_M or reset > LOC_JUMP_M:
            self._lose_localisation(drone, now, 'moved', s0, p0, ds, max(dp, reset), now - t0)
        elif ds - dp > SLAM_RUNAWAY_M:
            self._lose_localisation(drone, now, 'slam', s0, p0, ds, dp, now - t0)
        else:
            # Healthy: kept for the rotation between the frames (only samples older than the window, so a loss that
            # is building up is not in it).
            drone.loc_history.append((t0, s0, (float(p0[0]), float(p0[1]))))
            while drone.loc_history and now - drone.loc_history[0][0] > ALIGN_HISTORY_S:
                drone.loc_history.pop(0)

    @staticmethod
    def _fit_rotation(history):
        """
        The rotation (rad) taking PX4's displacements onto SLAM's, fitted over healthy flight, or None when the drone
        has not travelled ALIGN_MIN_PATH_M or the fit is poor (then only distances can be compared).
        """
        if len(history) < 3:
            return None
        _, s0, p0 = history[0]
        a = [(p[0] - p0[0], p[1] - p0[1]) for _, _, p in history]
        b = [(s[0] - s0[0], s[1] - s0[1]) for _, s, _ in history]
        path = sum(math.dist(history[k][2], history[k + 1][2]) for k in range(len(history) - 1))
        if path < ALIGN_MIN_PATH_M:
            return None
        theta = math.atan2(sum(ax * by - ay * bx for (ax, ay), (bx, by) in zip(a, b)),
                           sum(ax * bx + ay * by for (ax, ay), (bx, by) in zip(a, b)))
        c, s = math.cos(theta), math.sin(theta)
        residual = sum(math.dist((c * ax - s * ay, s * ax + c * ay), bb) for (ax, ay), bb in zip(a, b)) / len(a)
        return theta if residual <= ALIGN_MAX_RESIDUAL_M else None

    def _watch_recovery(self, drone, now, slam, px4):
        """
        Landed after losing its localisation: relocalised once SLAM is where PX4's movement since then puts it (by
        direction too, when the frames' rotation is known), within RELOC_TOL_M for RELOC_HOLD_S. Unresolved after
        RELOC_TIMEOUT_S: it stays on the ground. Its scans and sightings are kept out of the shared map meanwhile.
        """
        lost = drone.loc_lost
        if lost.get('relocalised'):
            return
        dp = (px4[0] - lost['px4'][0], px4[1] - lost['px4'][1])
        if lost['rotation'] is not None:
            c, s = math.cos(lost['rotation']), math.sin(lost['rotation'])
            expect = (lost['slam'][0] + c * dp[0] - s * dp[1], lost['slam'][1] + s * dp[0] + c * dp[1])
            err = math.dist(slam, expect)
        else:
            err = abs(math.dist(slam, lost['slam']) - math.hypot(*dp))
        lost['error_m'] = round(err, 2)
        if err < RELOC_TOL_M:
            if lost.get('agree_since') is None:
                lost['agree_since'] = now
            if now - lost['agree_since'] >= RELOC_HOLD_S:
                lost['relocalised'], lost['state'] = True, 'relocalised'
                how = 'position' if lost['rotation'] is not None else 'distance only: the frames\' rotation unknown'
                self.note(f'{drone.id}: SLAM has relocalised ({err:.1f} m from where PX4 puts it for '
                          f'{RELOC_HOLD_S:.0f} s; checked by {how}); it can be launched again')
            return
        lost['agree_since'] = None
        if lost['state'] != 'unresolved' and now - lost['t'] > RELOC_TIMEOUT_S:
            lost['state'] = 'unresolved'
            self.note(f'{drone.id}: SLAM has not relocalised in {RELOC_TIMEOUT_S:.0f} s ({err:.1f} m from where PX4 '
                      'puts it): unresolved, it stays on the ground')

    def _lose_localisation(self, drone, now, cause, slam_before, px4_before, ds, dp, dt):
        drone.loc_lost = {'t': now, 'cause': cause, 'state': 'holding', 'slam': slam_before,
                          'px4': (float(px4_before[0]), float(px4_before[1])), 'moved': dp, 'relocalised': False,
                          'rotation': self._fit_rotation(drone.loc_history), 'agree_since': None, 'error_m': None}
        drone.loc_samples.clear()
        why = ('(kidnapped?)' if cause == 'moved' else '(SLAM has diverged)')
        self.note(f'{drone.id}: PX4 says it moved {dp:.1f} m in {dt:.1f} s, SLAM {ds:.1f} m: localisation lost '
                  f'{why}; PX4 lands it where it is')
        self._drop(drone, 'localisation lost')
        drone.passage = None
        self._land(drone)
        drone.done = True

    def _declare_crash(self, drone, now, why):
        """Out of the mission: mark the site, free its task and passage, and re-route the teammates it affects."""
        drone.crashed = why
        late = (f' ({self.now() - drone.power_cut_at:.1f} s after Mission Control cut its power)'
                if drone.power_cut_at is not None else '')
        self.note(f'{drone.id} crashed: {why}{late}')
        xy = drone.last_xyz[:2] if drone.last_xyz is not None else None
        self._drop(drone, 'crashed', failed=True)
        drone.passage = None
        self._land(drone)
        if xy is None:
            return
        self.incident_xy[drone.id] = (float(xy[0]), float(xy[1]))
        self.map.add_incident(self.incident_xy[drone.id])
        for other in self.drones.values():
            if other is drone or other.crashed or other.done or other.goal is None or other.goal.kind == 'takeoff':
                continue
            ahead = [other.sent_xy] if other.sent_xy is not None else []
            ahead += [tuple(p) for p in other.points[other.leg:]]
            if math.dist(other.goal.xy, xy) < ex.CRASH_M and other.goal.kind != 'check':
                other.reroute = 'drop'
            elif any(_apart(_samples((a, b)), [xy]) < ex.CRASH_M for a, b in zip(ahead, ahead[1:])) or any(
                    math.dist(p, xy) < ex.CRASH_M for p in ahead):
                other.reroute = 'replan'
            else:
                continue
            self.note(f'{other.id}: {drone.id} went down near its '
                      + ('goal; switching task' if other.reroute == 'drop' else 'route; re-planning around it'))
            if other.in_flight:
                self._cancel_leg(other)     # the result comes back to _advance, which acts on other.reroute
            else:
                self._reroute(other, now, self.transport.pose(other.id))

    # ----- Mission Control's drone controls -----
    def command(self, uav, action, info=None) -> tuple:
        """
        Mission Control's buttons for one drone: (ok, message).
          home    fly back to base and land; it takes no more tasks and the others carry on without it
          launch  take off again (only a drone on the ground that is not crashed, while the search is on)
          crash   cut its power in flight (a crash test): the fleet has to notice it on its own
          kidnap  it was moved in Gazebo (a relocalisation test); mission control only notes it
        """
        drone = self.drones.get(uav)
        if drone is None:
            return False, f'no drone called {uav}'
        now = self.now()
        pose = self.transport.pose(uav)
        flying = drone.airborne and not drone.landed and not drone.crashed and not drone.done
        if action == 'home':
            if drone.crashed:
                return False, f'{uav} has crashed'
            if drone.recalled or drone.done:
                return False, f'{uav} is already going home or landed'
            drone.recalled = True
            if not drone.airborne:                    # still on the ground: keep it there
                drone.goal, drone.done, drone.landed = None, True, True
                self.note(f'{uav}: kept on the ground by Mission Control')
                return True, f'{uav} stays on the ground'
            self.note(f'{uav}: sent home by Mission Control; the others carry on without it')
            if drone.goal is None or not drone.in_flight:
                if drone.goal is not None:
                    self._return_task(drone, now)
                self._start(drone, self._home_goal(drone, now, pose), now, pose)
            else:
                drone.switch_to = self._home_goal(drone, now, pose)   # its leg is cancelled, then it flies home
            return True, f'{uav} is flying home'
        if action == 'launch':
            if drone.crashed:
                return False, f'{uav} has crashed: a downed drone is not relaunched'
            if flying or not (drone.landed or not drone.airborne):
                return False, f'{uav} is not on the ground'
            if self.finished or self.phase != 'search':
                return False, 'the search is over'
            if drone.loc_lost is not None and not drone.loc_lost.get('relocalised'):
                return False, f'{uav} lost its localisation and SLAM has not relocalised: it would fly on a wrong position'
            drone.loc_lost = None
            drone.loc_history.clear()               # SLAM may have restarted in a new frame: fit the rotation afresh
            drone.done = drone.landed = drone.airborne = drone.recalled = False
            drone.goal, drone.switch_to, drone.home_since, drone.decided_at = None, None, None, -1e9
            drone.call_back, drone.idle_since, drone.idle_noted, drone.home_blocked = False, None, False, 0
            drone.skipped.clear()
            self.note(f'{uav}: launched again by Mission Control')
            return True, f'{uav} is taking off'
        if action == 'crash':
            if not flying:
                return False, f'{uav} is not flying'
            if not hasattr(self.transport, 'cut_power'):
                return False, 'this transport cannot cut power'
            self.transport.cut_power(uav)
            drone.power_cut_at = now
            self.note(f'{uav}: power cut by Mission Control (crash test); the fleet has to detect it on its own')
            return True, f'{uav} power cut'
        if action == 'kidnap':
            xy = (info or {}).get('xy')
            where = f' to ({xy[0]:.1f}, {xy[1]:.1f})' if xy else ''
            self.note(f'{uav}: moved by Mission Control{where} (relocalisation test)')
            return True, f'{uav} moved{where}'
        return False, f'unknown action {action}'

    def _home_goal(self, drone, now, pose):
        goal = Goal(f'home-{drone.id}', 'home', drone.home or tuple(pose[0][:2]), title='Return to base')
        if drone.home_since is not None and now - drone.home_since >= HOME_RETRY_S and pose is not None:
            goal = self._home_nearest(drone, pose[0])
        return goal

    def _reroute(self, drone, now, pose):
        why, drone.reroute = drone.reroute, None
        if drone.goal is None:
            return
        if why == 'drop':
            self._fail_goal(drone, now, 'a teammate went down there')
        elif pose is None or pose[3] > POSE_MAX_AGE_S or not self._plan(drone, pose):
            self._fail_goal(drone, now, f'no route around the crash site: {self.map.why}')
        drone.passage = None
        drone.wait_until = now + YIELD_RECHECK_S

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
            fresh = (self.transport.camera_age(drone.id) <= CAMERA_FRESH_S
                     if hasattr(self.transport, 'camera_age') else True)
            if fresh and drone.speed <= COVER_MAX_SPEED_MPS and 0.8 <= float(xyz[2]) <= 1.6:
                self.map.add_view(xyz[:2], yaw_of(quat), cam_z=float(xyz[2]))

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
        ready = [d for d in self.drones.values() if d.airborne and not d.crashed and not d.done and not d.recalled
                 and poses[d.id] is not None and poses[d.id][3] <= POSE_MAX_AGE_S]
        if not ready:
            return
        all_found = not self.full_search and self.targets.summary()['found_count'] >= self.targets_total
        stalled = self._stalled(now)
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
            # Once begun, the second pass has priority over new ordinary candidates and remains bounded.
            if self.recheck_started is not None and not self.recheck_finished and not all_found:
                if self._assign_rechecks(now, poses, ready, fields):
                    return
                self.recheck_finished = True
                self.note('second look finished; returning with any missing targets unresolved')
            # Ordinary work (explore, search) for the whole fleet at once: task_allocation (Hungarian method).
            did_work = not (all_found or stalled or self.recheck_finished) and self._allocate(now, poses, ready, fields)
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
            found = self.targets.summary()['found_count']
            if (no_work_left and not self.recheck_finished and self.recheck_started is None
                    and self.targets_total > found and self.targets_total > 0):
                self.recheck_started = now
                self.note(f'no reachable ordinary work and {found} of {self.targets_total} targets found: '
                          'starting a limited second look at uncertain camera coverage')
                if self._assign_rechecks(now, poses, ready, fields):
                    return
                self.recheck_finished = True
                self.note('second look found no reachable viewpoint; missing targets remain unresolved')
            # Home only when the mission is over for everyone. Was also `working and fleet_is_up`: any drone without a
            # task at that moment (an explorer between frontiers, say) was sent home while the others worked, and
            # landed for good with frontier still left.
            go_home = all_found or no_work_left or stalled or self.recheck_finished
            if not go_home:
                return
            if all_found or stalled or self.recheck_finished or not working:
                if self.phase != 'home':
                    left = len(frontiers)
                    reason = (f'all {self.targets_total} targets found' if all_found
                              else f'no new floor mapped or searched and no target found for {STALL_END_S:.0f} s'
                              if stalled else 'nothing left to explore or search'
                              + (f'; {left} frontiers no drone can reach' if left else ''))
                    self.note(f'{reason}: returning to base')
                    self.phase = 'home'
            for drone in ready:
                if drone.home is None or not self._can_switch(drone, 'home', now, all_found or stalled or self.recheck_finished):
                    continue
                goal = Goal(f'home-{drone.id}', 'home', drone.home, title='Return to base')
                if drone.home_since is not None and now - drone.home_since >= HOME_RETRY_S:
                    goal = self._home_nearest(drone, poses[drone.id][0])
                elif drone.home_blocked >= HOME_BLOCKED_MAX:
                    here = poses[drone.id][0]
                    goal = Goal(f'home-{drone.id}', 'home', (float(here[0]), float(here[1])),
                                title=f'Land here: the way home was blocked {drone.home_blocked} times')
                self._switch_task(drone, goal, now, poses[drone.id])

    def _assign_rechecks(self, now, poses, ready, fields) -> bool:
        """Offer a bounded second geometric view of reachable, uncertain floor."""
        # A newly detected candidate may still need verification when the second-look budget ends.
        confirming = any(task is not None and task.kind == 'confirm'
                         for d in self.drones.values() for task in (d.goal, d.switch_to))
        active = confirming or any(d.goal is not None and d.goal.recheck for d in self.drones.values())
        if now - self.recheck_started >= RECHECK_LIMIT_S:
            return confirming
        for drone in ready:
            if drone.goal is not None or drone.switch_to is not None or fields.get(drone.id) is None:
                continue
            while len(self.recheck_attempted) < RECHECK_MAX_ATTEMPTS:
                view = self.map.best_recheck_view(fields[drone.id], exclude=self._excluded(drone, now),
                                                  attempted=self.recheck_attempted)
                if view is None:
                    break
                xy, yaw, gain, heading = view
                cell = self.map.cell(xy)
                key = (cell[0] + int(self.map.k0[0]), cell[1] + int(self.map.k0[1]), heading)
                self.recheck_attempted.add(key)  # Counts failed or blocked routes too.
                goal = Goal(f'recheck-{key[0]}-{key[1]}-{heading}', 'search', xy, yaw,
                            title=f'Second look at {self._compass(xy)} floor', gain=gain, recheck=True)
                self._start(drone, goal, now, poses[drone.id])
                if drone.goal is not None:
                    active = True
                    break
        return active

    def _stalled(self, now) -> bool:
        """
        No new floor mapped or searched (STALL_GAIN_M2) and no target found for STALL_END_S: the drones are only
        cycling through tasks they cannot finish (Gazebo run 2 Dec 01:39: 1 of 3 found, then 8 minutes of tasks
        dropped one after another, and the mission never ended because a drone always had a task).
        """
        stats = self.map.stats()
        mark = (stats['explored_m2'] + stats['searched_m2'], self.targets.summary()['found_count'])
        if self.stall_mark is None or mark[1] != self.stall_mark[1] or mark[0] - self.stall_mark[0] >= STALL_GAIN_M2:
            self.stall_mark, self.stall_since = mark, now
            return False
        return self.phase == 'search' and now - self.stall_since >= STALL_END_S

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
        # Finish the current incident check before assigning another of equal priority.
        return TASK_PRIORITY[kind] > TASK_PRIORITY[current]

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
        def reached(f):
            c = self.map.cell(f['xy'])
            return any(field is not None and self.map.inside(c) and math.isfinite(field[0][c])
                       for field in fields.values())

        def length(f):
            return f.get('cells', ex.FRONTIER_MIN_CELLS) * ex.RES
        explore_m2 = EXPLORE_WEIGHT * EXPLORE_DEPTH_M * sum(length(f) * (1.0 if reached(f) else UNREACHED_SHARE)
                                                            for f in frontiers)
        stats = self.map.stats()
        search_m2 = max(0.0, stats['explored_m2'] - stats['searched_m2'])
        total = explore_m2 + search_m2
        self.explore_share = explore_m2 / total if total else 0.5
        self.work_m2 = {'explore': round(explore_m2, 1), 'search': round(search_m2, 1)}
        available = [d for d in ready if not any(task and task.kind == 'check'
                                                 for task in (d.goal, d.switch_to))]
        size = len(available)
        views = math.ceil(search_m2 / TARGET_MIN_VIEW_M2)
        # Standard is the default: one specialist for each kind of work there is, the rest standard (they take
        # whichever task is best). Only a clear lean (ROLE_LEAN) turns standard drones into specialists. Before, the
        # split followed the share alone, so 3 drones were 2 explorers + 1 searcher above 0.5 and never standard.
        explorers = MIN_EXPLORERS if frontiers and size >= 2 else 0
        searchers = 1 if views and size >= 2 else 0
        spare = max(0, size - explorers - searchers)
        lean = self.explore_share - 0.5
        if spare and abs(lean) >= ROLE_LEAN:
            # Half the standard drones specialise; all of them when the other kind of work is gone altogether.
            only_one_kind = (lean > 0 and not views) or (lean < 0 and not frontiers)
            extra = spare if only_one_kind else math.ceil(spare / 2)
            reachable = sum(1 for f in frontiers if reached(f))
            if lean > 0 and reachable:   # extra explorers only with somewhere to go (run 2 Dec 02:36: 2 explorers, 0
                explorers += min(extra, reachable)                          # reachable frontiers, both idle)
            elif lean < 0 and views:
                searchers += min(extra, max(0, views - searchers))
        roles =['explorer'] * explorers + ['searcher'] * searchers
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
        The drone has just finished a task or given one up and calls back: the fleet's assignment is decided again
        now (not at the next DECIDE_EVERY_S), so it gets its next task straight away, chosen with the others'.
        """
        if self.phase != 'search' or self.finished or drone.recalled or pose is None or pose[3] > POSE_MAX_AGE_S:
            return False
        if not self.full_search and self.targets.summary()['found_count'] >= self.targets_total:
            return False
        poses = {u: self.transport.pose(u) for u in self.drones}
        ready = [d for d in self.drones.values() if d.airborne and not d.crashed and not d.done and not d.recalled
                 and poses[d.id] is not None and poses[d.id][3] <= POSE_MAX_AGE_S]
        with self.map.lock:
            fields = {d.id: self.map.costs_from(poses[d.id][0][:2]) for d in ready}
            self._allocate(now, poses, ready, fields)
        return drone.goal is not None or drone.switch_to is not None

    # ----- fleet task allocation (task_allocation.py) -----
    def _allocatable(self, drone, now) -> bool:
        """Free for ordinary work, or flying an ordinary task it may still swap (not crossing a passage, not looking)."""
        return self._not_allocatable(drone, now) is None

    def _not_allocatable(self, drone, now):
        """Why a drone cannot be given ordinary work now, or None. A passage only holds a drone that is crossing it
        with a task: one that stopped in a doorway with none kept its booking and was never given work again (Gazebo
        2 Dec 09:56: idle next to 8 reachable frontiers)."""
        if drone.switch_to:
            return 'switching task'
        if drone.cancel_requested:
            return 'waiting for a cancel'
        if drone.yield_to is not None:
            return 'pulling aside'
        if now < drone.wait_until:
            return 'waiting'
        if drone.reroute:
            return 're-routing'
        if drone.passage and drone.goal is not None:
            return 'crossing a passage'
        if drone.goal is None:
            return None
        if drone.goal.kind == 'home':
            return 'sent home' if drone.recalled else None
        if drone.goal.kind not in ('search', 'explore'):
            return f'on a {drone.goal.kind} task'
        return 'looking' if drone.observing_since is not None else None

    def _layout(self):
        """The map split into rooms and spaces at its doorways (mission_risk.build_layout), once per map version."""
        if self._layout_cache[0] == self.map.version:
            return self._layout_cache[1]
        try:
            import mission_risk as mr
            layout = mr.build_layout(mr.GridView.from_explore_map(self.map), self._layout_cache[1])
        except Exception as error:                    # no rooms: the room and owner factors are left out
            layout = None
            if not self._layout_warned:
                self._layout_warned = True
                self.note(f'room layout unavailable ({error}); allocating without rooms')
        self._layout_cache = (self.map.version, layout)
        return layout

    def _room_searched(self, layout) -> dict:
        """Share of each space's seen floor that is searched: {space id: 0..1}."""
        if layout is None:
            return {}
        d = self.map.derived()
        free = d['free'] & (layout.space > 0)
        if layout.space.shape != free.shape or not free.any():
            return {}
        ids = np.unique(layout.space[free])
        seen = ndimage.sum(free, layout.space, index=ids)
        done = ndimage.sum(free & self.map.searched, layout.space, index=ids)
        return {int(k): float(b / a) for k, a, b in zip(ids, seen, done) if a > 0}

    def _stable_id(self, kind, goals, now) -> str:
        """The same task keeps its id while the map grows: matched to an earlier one of its kind by its goals."""
        for entry in self._task_ids:
            if entry['kind'] == kind and any(math.dist(g, h) < TASK_MATCH_M for g in goals for h in entry['goals']):
                entry['goals'], entry['t'] = list(goals), now
                return entry['id']
        self._next_task_id += 1
        entry = {'id': f'{kind}-{self._next_task_id}', 'kind': kind, 'goals': list(goals), 't': now}
        self._task_ids.append(entry)
        self._task_ids = [e for e in self._task_ids if now - e['t'] < 60.0]
        return entry['id']

    def _candidates(self, drones, fields, layout, now) -> list:
        """Every ordinary task: one per unexplored region and one per searchable patch, each valued in m^2."""
        tasks = []
        held = {d.goal.id for d in self.drones.values() if d.goal is not None and d not in drones}
        for region in self.map.frontier_regions():                       # ideas 3 and 4
            # One task per frontier fragment, valued by its share of the region's unseen floor (at least
            # FRAGMENT_MIN_SHARE): the region gives the value, and a big region can take more than one drone (one task
            # per region left drones idle next to 8 reachable frontiers, Gazebo 2 Dec 09:56).
            # Fragments within FRAGMENT_MERGE_M of each other (chained) are one task, whose goals are its fragments'
            # goals (each drone is scored on the nearest): fewer, bigger explore tasks, while a big region spread
            # over several openings still gives work to more than one drone.
            total = sum(f.get('cells', 1) for f in region['frontiers']) or 1
            for group in _chain(region['frontiers'], FRAGMENT_MERGE_M):
                goals = [tuple(f['xy']) for f in group]
                share = max(FRAGMENT_MIN_SHARE, sum(f.get('cells', 1) for f in group) / total)
                tid = self._stable_id('explore', goals, now)
                if tid in held:
                    continue
                cx = sum(g[0] for g in goals) / len(goals)
                cy = sum(g[1] for g in goals) / len(goals)
                tasks.append({'id': tid, 'kind': 'explore', 'goals': goals, 'yaw': None,
                              'value': EXPLORE_VALUE * region['unseen_m2'] * share,
                              'title': f'Explore {self._compass((cx, cy))} frontier'})
        patches, labels = self.map.search_patches()                     # idea 1
        claimed = [(d.goal.xy, d.goal.yaw) for d in self.drones.values() if d.goal is not None and d.goal.kind == 'search']
        rooms = self._room_searched(layout)                              # idea 2
        for patch in sorted(patches, key=lambda p: -p['area_m2'])[:MAX_PATCHES]:
            c = self.map.cell(patch['centroid'])
            nearest = min(((fields[d.id][0][c], d) for d in drones if fields.get(d.id) is not None
                           and self.map.inside(c) and math.isfinite(fields[d.id][0][c])), default=None, key=lambda x: x[0])
            field = fields[nearest[1].id] if nearest else next((fields[d.id] for d in drones if fields.get(d.id) is not None), None)
            if field is None:
                continue
            view = self.map.best_view(field, claimed=claimed, speed=ta.TRAVEL_MPS, dwell=DWELL_S,
                                      min_gain=PATCH_MIN_GAIN_M2, only=(labels == patch['label']))
            if view is None:
                continue
            xy, yaw, gain, _ = view
            x, y = self.map.cell(xy) + self.map.k0
            tid = f'search-{x}-{y}-{round(yaw, 2)}'
            if tid in self.done_views or tid in held:
                continue
            space = layout.space_at(xy) if layout is not None else 0
            tasks.append({'id': tid, 'kind': 'search', 'goals': [xy], 'yaw': yaw, 'value': gain,
                          'room_searched': rooms.get(space, 0.0), 'title': f'Search {self._compass(xy)} floor'})
        # Furniture (the map's features): its top and the floor under it are searched from views of their own, so
        # what is on a bed or under a table is looked for as a task like any floor, not only from views chosen for
        # floor (search at more than one height).
        pieces = [f for f in self.map.features() if f['kind'] != 'lamp'
                  and f['top_unseen_m2'] + f['under_unseen_m2'] >= FURNITURE_MIN_M2]
        for piece in sorted(pieces, key=lambda f: -(f['top_unseen_m2'] + f['under_unseen_m2']))[:MAX_FURNITURE_TASKS]:
            mask = self.map.feature_mask(piece['id'])
            field = next((fields[d.id] for d in drones if fields.get(d.id) is not None), None)
            if mask is None or field is None:
                continue
            view = self.map.best_view(field, claimed=claimed, speed=ta.TRAVEL_MPS, dwell=DWELL_S,
                                      min_gain=PATCH_MIN_GAIN_M2, surfaces=mask)
            if view is None:
                continue
            xy, yaw, gain, _ = view
            x, y = self.map.cell(xy) + self.map.k0
            tid = f'search-{x}-{y}-{round(yaw, 2)}'
            if tid in self.done_views or tid in held or any(t['id'] == tid for t in tasks):
                continue
            under = piece['under_unseen_m2'] > 0 and piece['under_unseen_m2'] >= piece['top_unseen_m2']
            what = (f'Look under {piece["label"].lower()}' if under else f'Search top of {piece["label"].lower()}')
            space = layout.space_at(xy) if layout is not None else 0
            tasks.append({'id': tid, 'kind': 'search', 'goals': [xy], 'yaw': yaw, 'value': gain,
                          'room_searched': rooms.get(space, 0.0), 'title': what, 'feature': piece['id']})
        ids = {t['id'] for t in tasks}
        for g in list(self.waiting_tasks.values()):     # tasks a drone gave up stay open to the fleet
            if g.id in ids or g.id in self.done_views or self._claimed(g.id):
                continue
            ids.add(g.id)
            tasks.append({'id': g.id, 'kind': g.kind, 'goals': [g.xy], 'yaw': g.yaw,
                          'value': g.gain if g.gain > 0 else KEEP_UNKNOWN_M2, 'title': g.title})
        for d in drones:                         # a drone's own ordinary task stays a choice for it (KEEP_BONUS)
            g = d.goal
            if g is not None and g.kind in ('search', 'explore') and g.id not in ids and g.frontier is None:
                # A task with no value attached (given by hand) is kept: nothing to weigh it against.
                tasks.append({'id': g.id, 'kind': g.kind, 'goals': [g.xy], 'yaw': g.yaw,
                              'value': g.gain if g.gain > 0 else KEEP_UNKNOWN_M2, 'title': g.title, 'owner': d.id})
        return tasks

    def _busy_points(self, drone) -> list:
        """Where a flying drone is and where it is going (route points): what a teammate's route should keep off."""
        if drone.crashed or drone.done or not drone.airborne or drone.last_xyz is None:
            return []
        pts = [tuple(drone.last_xyz[:2])] + [tuple(p) for p in drone.points[drone.leg:]]
        if drone.goal is not None:
            pts.append(tuple(drone.goal.xy))
        return pts

    def _held_points(self, drone) -> list:
        """What a teammate holds of the single-file stretches: its reserved passage, or where it hovers or flies."""
        if drone.crashed or drone.done or drone.landed or not drone.airborne or drone.last_xyz is None:
            return []
        if drone.passage is not None:
            return self._passage_ahead(drone) + [tuple(drone.last_xyz[:2])]
        return [tuple(drone.last_xyz[:2])]

    def _allocate(self, now, poses, ready, fields) -> bool:
        """
        Decide ordinary work for the whole fleet at once (task_allocation.py): score every drone-task pair in m^2 per
        second (ideas 5-8: one value, role bonus, nearly-searched rooms, rooms another drone works in, routes that
        cross a teammate), then the optimal assignment by the Hungarian method. Before, each drone in turn took the
        task best for itself: one flew down to search while the drone below flew up to explore next to it (Gazebo
        run 2 Dec 09:10). Returns True if any drone has ordinary work.
        """
        drones = [d for d in ready if fields.get(d.id) is not None and self._allocatable(d, now)]
        if not drones:
            return any(d.goal is not None and d.goal.kind in ('search', 'explore') for d in ready)
        layout = self._layout()
        tasks = self._candidates(drones, fields, layout, now)
        owners = {}
        for d in self.drones.values():                                  # idea 7: the room each drone works in
            if d.goal is not None and d.goal.kind in ('search', 'explore') and layout is not None:
                owners.setdefault(layout.space_at(d.goal.xy), d.id)
        busy = {d.id: self._busy_points(d) for d in self.drones.values()}
        held = {d.id: self._held_points(d) for d in self.drones.values()}
        clearance = self.map.derived()['clearance']
        U = np.zeros((len(drones), len(tasks)))
        chosen_xy, factors = {}, {}
        for i, d in enumerate(drones):
            field = fields[d.id]
            exclude = self._excluded(d, now)
            here = layout.space_at(d.last_xyz[:2]) if layout is not None and d.last_xyz else 0
            mates = [p for o, pts in busy.items() if o != d.id for p in pts]
            holders = [p for o, pts in held.items() if o != d.id for p in pts]
            for j, t in enumerate(tasks):
                if t.get('owner') not in (None, d.id):
                    continue
                own = d.goal is not None and d.goal.id == t['id']
                best = None
                for xy in t['goals']:
                    c = self.map.cell(xy)
                    if not self.map.inside(c) or (exclude(xy) and not own):
                        continue
                    cost = field[0][c]
                    if math.isfinite(cost) and (best is None or cost < best[0]):
                        best = (float(cost), xy)
                if best is None:
                    continue
                space = layout.space_at(best[1]) if layout is not None else 0
                owned = bool(space) and space != here and owners.get(space) not in (None, d.id)
                route = self.map.path_cells(field, best[1], every=2)
                conflict = ta.near_route(route, mates)                                          # idea 8
                single = [p for p in route if clearance[self.map.cell(p)] < ex.PASS_CLEAR_M]
                blocked = ta.near_route(single, holders, PASS_APART_M)
                u, f = ta.utility(t['value'], best[0], t['kind'], role=d.role, room_searched=t.get('room_searched', 0.0),
                                  owned=owned, conflict=conflict, blocked=blocked)
                if own:
                    u *= 1.0 + ta.KEEP_BONUS
                U[i, j] = u
                chosen_xy[(i, j)], factors[(i, j)] = best[1], f
        pairs = sorted(ta.assign(U), key=lambda ij: -U[ij])
        taken = [d.goal.xy for d in self.drones.values() if d.goal is not None and d not in drones]
        assigned = set()
        self.allocation = []
        for i, j in pairs:
            d, t = drones[i], tasks[j]
            xy = chosen_xy[(i, j)]
            if any(math.dist(xy, p) < GOAL_SPACING_M for p in taken):
                continue
            taken.append(xy)
            assigned.add(d.id)
            self.allocation.append({'uav': d.id, 'task': t['id'], 'kind': t['kind'], 'utility': round(float(U[i, j]), 3),
                                    'factors': {k: round(v, 2) for k, v in factors[(i, j)].items()}})
            if d.goal is not None and d.goal.id == t['id']:
                continue                                                # keeps its task
            goal = Goal(t['id'], t['kind'], xy, t.get('yaw'), title=t['title'], gain=float(t['value']))
            self._switch_task(d, goal, now, poses[d.id])
        for d in drones:          # nothing worth it: look at a frontier no drone can reach from closer, as before
            if d.id not in assigned and d.goal is None:
                approach = self._approach_goal(d, fields[d.id], self._excluded(d, now))
                if approach is not None:
                    self._switch_task(d, approach, now, poses[d.id])
                    assigned.add(d.id)
        return bool(assigned) or any(d.goal is not None and d.goal.kind in ('search', 'explore') for d in ready)

    def _ordinary_task(self, drone, field, now):
        exclude = self._excluded(drone, now)
        choices = []
        for task in self.tasks.values():
            if (task.kind not in ('search', 'explore') or self._claimed(task.id) or task.id in self.done_views
                    or exclude(task.xy)):
                continue
            cell = self.map.cell(task.xy)
            if self.map.inside(cell) and math.isfinite(field[0][cell]):
                choices.append((field[0][cell], task))
        claimed = [(d.goal.xy, d.goal.yaw) for d in self.drones.values() if d is not drone
                   and d.goal and d.goal.kind == 'search']
        view = self.map.best_view(field, claimed=claimed, exclude=exclude, speed=TRAVEL_MPS, dwell=DWELL_S,
                                  min_gain=ex.MIN_GAIN_M2 if self.full_search else TARGET_MIN_VIEW_M2)
        if view is not None:
            xy, yaw, gain, cost = view
            x, y = self.map.cell(xy) + self.map.k0
            task = Goal(f'search-{x}-{y}-{round(yaw, 2)}', 'search', xy, yaw,
                        title=f'Search {self._compass(xy)} floor', gain=gain)
            if not self._claimed(task.id) and task.id not in self.done_views:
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

    def _landed_near(self, drone, xy) -> bool:
        return any(d is not drone and d.landed and d.last_xyz is not None and math.dist(xy, d.last_xyz[:2]) < LAND_APART_M
                   for d in self.drones.values())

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
        # A place already looked from is used again once the map has grown since (APPROACH_AGAIN_M2): what changed may
        # open a route. Never again at all left explorers with nothing to do and frontier still showing.
        explored, now = self.map.stats()['explored_m2'], self.now()
        avoid = [xy for xy, then, t in self.approach_points
                 if explored - then < APPROACH_AGAIN_M2 or now - t < APPROACH_AGAIN_S]
        for f in self.map.frontiers():
            c = self.map.cell(f['xy'])
            if self.map.inside(c) and math.isfinite(field[0][c]):
                continue
            if self._claimed(f['id']):
                continue
            near = self.map.viewpoint_for(field, f['xy'], APPROACH_M, avoid=avoid)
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
        """Go up to a sighted target and look at it once, facing it with line of sight on the map: from where it was
        seen most clearly (its 'best_view', within 1.0-3.5 m) if that point can be flown to, else the nearest point
        VERIFY_RANGE_M away. A figure in a bath, seen at 0.90 from 1.67 m in passing, was hidden by the rim from a
        point on the 1.8 m ring (live seed 131 hard, 5 Dec)."""
        def usable(p, t):
            c = self.map.cell(p)
            return not (not self.map.inside(c) or not math.isfinite(field[0][c]) or exclude(p)
                        or not self.map.safe()[c] or self.map.derived()['clearance'][c] < ex.VIEW_CLEARANCE_M
                        or not self.targets.line_of_sight((p[0], p[1], ALTITUDE_M), t['xy'])
                        or not self._seen_clear(p, t['xy']))

        best = None
        for t in self.targets.candidates():
            if self._claimed(f'confirm-{t["id"]}') or self.verify_tries.get(t['id'], 0) >= VERIFY_TRIES:
                continue
            seen = t.get('best_view')
            if seen is not None and 1.0 <= math.dist(seen, t['xy']) <= 3.5 and usable(tuple(seen), t):
                points = [tuple(seen)]
            else:
                points = [(t['xy'][0] + r * math.cos(k * math.pi / 8), t['xy'][1] + r * math.sin(k * math.pi / 8))
                          for r in VERIFY_RANGE_M for k in range(16)]
                points = [p for p in points if usable(p, t)]
            for p in points:
                cost = field[0][self.map.cell(p)]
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
                elif not drone.cancelling_blocked and not drone.heartbeat_cancel:
                    if drone.yield_to is None:
                        self._check_progress(drone, now, pose)
                return
            drone.in_flight = False
            drone.cancel_requested = False
            if outcome == 'CRASHED':       # drone_flight aborted the goal for a physical crash (impact, flip, floor)
                self._declare_crash(drone, now, 'drone_flight reported a physical crash')
                return
            if drone.yield_to is not None:
                drone.yield_to = None
                if drone.goal is None:          # moved aside with no task of its own (_make_way)
                    drone.wait_until = now + YIELD_RECHECK_S
                    return
                if pose is not None and pose[3] <= POSE_MAX_AGE_S and not self._plan(drone, pose):
                    self._fail_goal(drone, now, f'route lost while yielding: {self.map.why}')
                drone.wait_until = now + YIELD_RECHECK_S
            elif drone.reroute:
                self._reroute(drone, now, pose)
            elif drone.switch_to or another_drone_wants_this_task:
                self._return_task(drone, now)
            elif drone.heartbeat_cancel:
                drone.heartbeat_cancel = False
                if outcome == 'CANCELED':
                    drone.heartbeat_pending_since = now
                    self.note(f'{drone.id}: stalled flight cancelled; checking before retrying its task')
                elif outcome == 'SUCCEEDED':
                    self._leg_done(drone, outcome, now)
                else:
                    self._fail_goal(drone, now, f'stalled flight ended {outcome.lower()}')
            elif drone.cancelling_blocked:
                if outcome == 'SUCCEEDED':
                    self._leg_done(drone, outcome, now)
                else:
                    self._fail_goal(drone, now, 'no progress; returned to backlog')
                drone.cancelling_blocked = False
            else:
                # Preserve the existing timeout/retry behaviour for non-heartbeat cancellations.
                self._leg_done(drone, 'ABORTED' if outcome == 'CANCELED' else outcome, now)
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
        if drone.heartbeat_pending_since is not None:
            if not self._heartbeat_healthy(drone):
                if now - drone.heartbeat_pending_since >= HEARTBEAT_HEALTH_WAIT_S:
                    self._fail_goal(drone, now, 'flight heartbeat unavailable after cancellation')
                return
            drone.heartbeat_pending_since = None
            drone.heartbeat_still_since = None
            if not self._plan(drone, pose):
                self._fail_goal(drone, now, f'no route after heartbeat check: {self.map.why}')
                return
            self.note(f'{drone.id}: heartbeat healthy; retrying {drone.goal.title.lower()}')
            return  # Next tick uses the normal passage and teammate checks before sending.
        if drone.goal is None:
            if not drone.airborne and now - drone.decided_at >= DECIDE_EVERY_S:
                drone.decided_at = now
                goal = Goal(f'takeoff-{drone.id}', 'takeoff', tuple(pose[0][:2]), title='Take off')
                self._start(drone, goal, now, pose)
            elif drone.airborne and drone.recalled:
                if now - drone.decided_at >= DECIDE_EVERY_S:      # sent home: keep trying until there is a route
                    drone.decided_at = now
                    self._start(drone, self._home_goal(drone, now, pose), now, pose)
            elif drone.airborne:
                if drone.call_back:
                    drone.call_back = False
                    if self._next_task(drone, now, pose):
                        return
                self._idle(drone, now, pose)
            return
        if drone.hover_until:
            if now >= drone.hover_until or self._look_done(drone):
                self._goal_done(drone, now)
            return
        if drone.leg >= len(drone.points):
            self._arrived(drone, now)
            return
        self._send(drone, now, pose)

    def _return_task(self, drone, now):
        task = drone.goal
        if task.kind == 'search' and not task.recheck:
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
        blocked = self._not_allocatable(drone, now)
        self.note(f'{drone.id}: nothing it can reach to explore or search ({len(fronts)} frontiers, {reach} reachable'
                  + (f'; {why}' if why else '') + (f'; not given work: {blocked}' if blocked else '') + ')')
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

    def _save_map(self, now):
        """The planner's map every MAP_SAVE_S (planner/<ms>-map.npz), with the drones' positions."""
        folder = self.out_dir / 'planner'
        try:
            folder.mkdir(parents=True, exist_ok=True)
            self.map.dump(folder / f'{int(now * 1000):08d}-map.npz',
                          drones=[[*(d.last_xyz or (math.nan,) * 3)[:2]] for d in self.drones.values()],
                          homes=[list(d.home or (math.nan, math.nan)) for d in self.drones.values()])
        except OSError as err:
            self.note(f'could not save the planner map: {err}')

    def _start(self, drone, goal, now, pose):
        if goal.kind not in ('takeoff', 'home'):
            # Restart-loop guard: the same task (kind and place) started again and again without finishing is skipped.
            # Gazebo run 1 Dec 18:14: drone3 was given "look at the south frontier from closer" at the same spot every
            # 2 s for over 25 s, and drone1 the same 2 m^2 search, while the mission made no progress.
            key = (goal.kind, round(goal.xy[0], 1), round(goal.xy[1], 1))
            drone.starts = [(k, t) for k, t in drone.starts if now - t < RESTART_WINDOW_S]
            if sum(k == key for k, _ in drone.starts) >= RESTART_MAX - 1:
                self.note(f'{drone.id}: {goal.title.lower()} kept restarting without finishing; '
                          'skipping it for its next best task')
                drone.skipped.append(goal.xy)
                if goal.kind == 'search':
                    self.done_views.add(goal.id)
                drone.starts = [(k, t) for k, t in drone.starts if k != key]
                drone.goal = None
                drone.call_back = True
                return
            drone.starts.append((key, now))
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

    @staticmethod
    def _passage_ahead(drone) -> list:
        """
        The part of a drone's reserved passage still ahead of it: from the sample nearest where it is now. What it has
        flown is free again (where it is still counts, in _passage_clear). The whole stretch used to stay reserved
        until the drone left it, so a teammate waited for a point the reserving drone had passed 2-3 m before (live
        seed 131 hard, 5 Dec: drone3 dropped five tasks in 70 s behind drone1's reservation).
        """
        samples = _samples(drone.passage[1])
        if drone.last_xyz is None:
            return samples
        here = drone.last_xyz[:2]
        k = min(range(len(samples)), key=lambda i: math.dist(samples[i], here))
        return samples[k:]

    def _passage_clear(self, drone, line):
        """Find the teammate using this stretch, even if it is hovering between tasks."""
        mine = _samples(line)
        for other in self.drones.values():
            if other is drone or self._landed_on_ground(other):
                continue
            if other.passage is not None and _apart(mine, self._passage_ahead(other)) < PASS_APART_M:
                return other.id
            # A drone on the floor (landed, done or crashed) is under the flying height, not in the way: a drone that
            # landed at base blocked a teammate's route home for good (button test, 2 Dec).
            if (other.airborne and not other.crashed and other.last_xyz is not None
                    and _apart(mine, [other.last_xyz[:2]]) < PASS_APART_M):
                return other.id
        return None

    @staticmethod
    def _landed_on_ground(drone) -> bool:
        # A land command sets landed before touchdown; retain the reservation while still aloft.
        return bool(drone.landed and drone.last_xyz is not None and drone.last_xyz[2] <= 0.3)

    def _flying_mates(self, drone) -> list:
        return [d for d in self.drones.values() if d is not drone and d.airborne and not d.crashed
                and not self._landed_on_ground(d) and d.last_xyz is not None]

    def _wait_for(self, drone, blocker, now, pose, keep_clear, *, reason='route', checked_path=None):
        """Pull aside if there is a clear spot. Otherwise wait here and check again."""
        other = self.drones[blocker]
        reserved = (reason == 'passage' and other.passage is not None and checked_path
                    and _apart(_samples(checked_path), self._passage_ahead(other)) < PASS_APART_M)
        blocker_path = (self._passage_ahead(other) if reserved else
                        [tuple(other.last_xyz[:2])] if reason == 'passage' and other.last_xyz is not None else
                        self._active_line(other))
        drone.wait_context = {'t': now, 'reason': reason, 'blocker': blocker,
                              'checked_path': list(checked_path or []),
                              'blocker_path': blocker_path,
                              'blocker_evidence': 'reservation' if reserved else
                                                  'position' if reason == 'passage' else 'active route',
                              'blocker_position': list(other.last_xyz[:2]) if other.last_xyz is not None else None,
                              'clearance_m': PASS_APART_M}
        self._make_way(other, drone, now, pose)
        if drone.pass_wait is None:
            drone.pass_wait = now
            self.note(f'{drone.id}: waiting for {blocker} to clear the route')
        drone.waiting_for = blocker
        # A teammate that is moving clears the way soon: wait longer for it (PASS_WAIT_MOVING_S). Run 2 Dec 03:24: two
        # drones took turns in a corridor, each dropping its task after 8 s while the other was still flying through
        # (11 of 12 drops). The 8 s switch stays for a teammate that is not moving.
        moving = other.in_flight and other.speed >= MOVING_MPS
        limit = PASS_WAIT_MOVING_S if moving else PASS_WAIT_S
        if drone.goal.kind in ('confirm', 'check'):
            limit = VERIFY_WAIT_S        # never dropped for traffic: after this, another view of the same target
        # A teammate is temporary traffic, not evidence that the route home is impassable.
        # Keep waiting and checking the route instead of spending a home failure and landing early.
        # Checked before pulling aside: it used to come after, so a drone that found a spot every recheck pulled aside
        # again and again and never gave up the task (seed 111, 4 Dec: 12 times in 45 s on one verify task).
        if now - drone.pass_wait > limit and drone.passage is None and drone.goal.kind != 'home':
            drone.pass_wait, drone.waiting_for, drone.yielded = None, None, False
            self._fail_goal(drone, now, f'{blocker} is in the way' if drone.goal.kind not in ('confirm', 'check')
                            else f'{blocker} still in the way after {limit:.0f} s; another view next')
            return
        # Pull aside once per wait, then hold there.
        if (drone.passage is None and not drone.yielded and not self._right_of_way(drone, other)
                and (other.waiting_for != drone.id or not self._goes_first(drone, other))):
            spot = self.map.waiting_spot(tuple(pose[0][:2]), keep_clear,
                                         radius=YIELD_RADIUS_M, gap=PASS_APART_M)
            if spot is not None:
                drone.yield_to, drone.yielded = spot, True
                self.note(f'{drone.id}: yielding to {blocker} at a low-risk spot')
                self._fly_leg(drone, now, pose, spot, None, DOOR_SPEED_MPS)
                return
        drone.wait_until = now + YIELD_RECHECK_S

    def _make_way(self, idle, waiting, now, waiting_pose):
        """
        A teammate with no task, hovering where another drone needs to pass, moves aside (MAKE_WAY_M) clear of that
        drone's route. Before, only the waiting drone yielded: Gazebo run 2 Dec 01:39, an explorer with nothing
        reachable hovered in a choke point and the drone behind it dropped 44 tasks in turn, blocked by it each time.
        """
        # Also a drone that is itself stuck waiting (outside a passage): it hovers in the way just the same (run 2 Dec
        # 03:02: drone1 waited for drone3 in a choke point and drone2 dropped 11 tasks behind it). In a head-on
        # standoff the one that has waited longest stays (_goes_first) and the other yields as before.
        stuck = (idle.goal is not None and idle.waiting_for is not None and idle.passage is None
                 and not (idle.waiting_for == waiting.id and self._goes_first(idle, waiting)))
        # And a teammate on lower-priority work, hovering in the way of a drone with right of way (verify, check).
        giving_way = idle.goal is not None and idle.passage is None and self._right_of_way(waiting, idle)
        if ((idle.goal is not None and not stuck and not giving_way) or idle.in_flight or idle.yield_to is not None
                or not idle.airborne or idle.crashed or idle.done or idle.last_xyz is None):
            return
        pose = self.transport.pose(idle.id)
        if pose is None or pose[3] > POSE_MAX_AGE_S:
            return
        here = tuple(waiting_pose[0][:2])
        route = _samples([here] + [tuple(p) for p in waiting.points[waiting.leg:]]) if waiting.points else [here]
        spot = self.map.waiting_spot(tuple(pose[0][:2]), route, radius=MAKE_WAY_M, gap=PASS_APART_M)
        if spot is None:
            return
        idle.yield_to = spot
        self.note(f'{idle.id}: moving aside for {waiting.id} ('
                  + ('giving way to its ' + waiting.goal.title.lower() if giving_way
                     else 'waiting itself' if idle.goal is not None else 'no task of its own') + ')')
        self._fly_leg(idle, now, pose, spot, None, DOOR_SPEED_MPS)

    def _active_line(self, drone):
        if drone.passage is not None:
            return self._passage_ahead(drone)
        if drone.in_flight and drone.sent_xy is not None and drone.last_xyz is not None:
            return _samples((drone.last_xyz[:2], drone.sent_xy))
        return [drone.last_xyz[:2]] if drone.last_xyz is not None else []

    def _teammate_in_the_way(self, drone, here, point, now=None):
        """Check the whole next leg, including a teammate holding position. A drone with right of way (_right_of_way:
        verifying, checking a crash) is held back by a teammate on lower-priority work only where that teammate is,
        not by its route; that teammate gives way (its own check finds this drone's route in its way)."""
        leg = _samples((here, point))[1:]
        for other in self._flying_mates(drone):
            line = self._active_line(other)
            if self._right_of_way(drone, other) and other.passage is None and other.last_xyz is not None:
                line = [other.last_xyz[:2]]
            if not line:
                continue
            close = [(i, j) for i, q in enumerate(leg) for j, p in enumerate(line)
                     if math.dist(q, p) + 1e-6 < min(PASS_APART_M, math.dist(here, p))]
            if not close:
                continue             # already close is OK only when the new leg moves us apart
            if now is not None and self._clear_in_time(other, here, leg, line, close, now):
                continue
            return other
        return None

    def _clear_in_time(self, other, here, leg, line, close, now) -> bool:
        """
        True if a moving teammate will have passed every place where the two routes come close before this drone
        gets there (or this drone passes it before the teammate arrives). Seed 111 runs, 4-5 Dec: of 357 drone-seconds
        spent waiting, 65% were for a teammate that was flying, 70% in open rooms; checked by place alone, a drone
        waited for a teammate's whole route even where the teammate would be metres further on by then.
        Only with fresh information about a teammate that is flying its own leg (not a passage, not hovering);
        otherwise the place alone decides, as before. A teammate stays at its goal once there.
        """
        if (other.passage is not None or not other.in_flight or other.sent_xy is None or other.last_t is None
                or now - other.last_t > TIMING_FRESH_S or other.speed < MOVING_MPS):
            return False
        along_me = [math.dist(here, q) for q in leg]
        along_it = [0.0]
        for a, b in zip(line, line[1:]):
            along_it.append(along_it[-1] + math.dist(a, b))
        end = len(line) - 1
        for i, j in close:
            me = (along_me[i] / ARRIVE_MPS[1] - TIMING_MARGIN_S, along_me[i] / ARRIVE_MPS[0] + TIMING_MARGIN_S)
            it_lo = along_it[j] / (other.speed * (1 + SPEED_SPREAD))
            it_hi = float('inf') if j == end else along_it[j] / (other.speed * (1 - SPEED_SPREAD))
            if me[0] <= it_hi and it_lo <= me[1]:
                return False
        return True

    @staticmethod
    def _right_of_way(drone, other) -> bool:
        """drone's task outranks other's and is one that ends the mission or answers a crash (verify, check):
        teammates searching or exploring give way to it (teammates' run, 5 Dec: a verify dropped three times, each
        time 'Drone 3 is in the way', and no target was confirmed in 4 minutes)."""
        mine = TASK_PRIORITY.get(drone.goal.kind, 0) if drone.goal is not None else 0
        theirs = TASK_PRIORITY.get(other.goal.kind, 0) if other.goal is not None else 0
        return mine >= TASK_PRIORITY['confirm'] and theirs < mine

    @staticmethod
    def _goes_first(drone, other) -> bool:
        """Of two drones each waiting for the other to clear a passage, the one that has waited longest keeps its
        goal (then the lower id); the other gives its goal up and moves on, which clears the way."""
        mine = drone.pass_wait if drone.pass_wait is not None else float('inf')
        theirs = other.pass_wait if other.pass_wait is not None else float('inf')
        return (mine, drone.id) < (theirs, other.id)

    def _send(self, drone, now, pose):
        here = tuple(pose[0][:2])
        if drone.goal.kind == 'home' and self._landed_near(drone, drone.goal.xy):
            # A teammate has landed on (or next to) this landing spot since it was chosen: land as near base as is
            # still free. (Landed drones no longer count as in the way, so this is no longer found by waiting.)
            goal = self._home_nearest(drone, pose[0])
            if math.dist(goal.xy, drone.goal.xy) > 0.05:
                self.note(f'{drone.id}: its landing spot is taken by a teammate; landing nearby instead')
                self._start(drone, goal, now, pose)
                return
        point = drone.points[drone.leg]
        takeoff = drone.goal.kind == 'takeoff'
        stretch = None if takeoff else self._stretch(drone, pose)

        # The reservation follows the whole crossing, including replans midway through.
        self._clear_passage(drone, pose)
        if stretch is not None and drone.passage is None:
            blocker = self._passage_clear(drone, stretch[1])
            if blocker is not None:
                keep_clear = self._active_line(self.drones[blocker]) + _samples(stretch[1])[1:]
                self._wait_for(drone, blocker, now, pose, keep_clear, reason='passage', checked_path=stretch[1])
                return
        if not takeoff:
            other = self._teammate_in_the_way(drone, here, point, now)
            if other is not None:
                self._wait_for(drone, other.id, now, pose, self._active_line(other),
                               checked_path=[here, point])
                return
        if stretch is not None and drone.passage is None:
            drone.passage = stretch
        drone.pass_wait, drone.waiting_for, drone.yielded = None, None, False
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
        altitude = zone.get('altitude') or ALTITUDE_M
        drone.climbing = False
        if altitude > ALTITUDE_M + 0.05 and float(pose[0][2]) < altitude - CLIMB_TOL_M:
            # Over low furniture: climb where it is first, so it crosses at the raised height, not climbing on the way
            point, yaw, drone.climbing = tuple(pose[0][:2]), None, True
        drone.leg_speed, drone.altitude, drone.leg_kinds = round(speed, 2), altitude, zone['kinds']
        drone.sent_xy = tuple(point)
        drone.leg_start_xy = tuple(pose[0][:2])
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
        # Flights home too: a stalled leg home was never cancelled and held its passage, so a teammate behind it
        # gave up and retried its own way home every 10 s (Gazebo 2 Dec 10:02, for over a minute).
        if drone.goal.kind == 'takeoff' or now - drone.progress_at < PROGRESS_CHECK_S:
            return
        if pose is None or pose[3] > POSE_MAX_AGE_S:
            return  # Missing pose is not evidence that the drone has stopped.
        drone.progress_at = now
        x, y = drone.points[drone.leg]
        distance = math.dist(pose[0], (x, y, drone.altitude))
        if distance <= PROGRESS_ARRIVED_M:
            drone.progress_misses = 0     # there: turning to the view heading (20 deg/s) or settling, not stalled
            drone.heartbeat_still_since = None
            return
        if drone.progress_distance - distance >= PROGRESS_MIN_M:
            drone.progress_distance, drone.progress_misses = distance, 0
            drone.heartbeat_still_since = None
            return
        stationary = (drone.last_t is not None and 0 <= now - drone.last_t <= 2.0
                      and drone.speed <= HEARTBEAT_STILL_MPS)
        if stationary and drone.heartbeat_retries < HEARTBEAT_MAX_RETRIES and self._heartbeat_healthy(drone):
            if drone.heartbeat_still_since is None:
                drone.heartbeat_still_since = now
            if now - drone.heartbeat_still_since >= HEARTBEAT_STILL_S and self._cancel_leg(drone):
                drone.heartbeat_retries += 1
                drone.heartbeat_cancel = True
                self.note(f'{drone.id}: stationary; heartbeat healthy, cancelling flight before retry '
                          f'{drone.heartbeat_retries} of {HEARTBEAT_MAX_RETRIES}')
            return
        drone.heartbeat_still_since = None
        drone.progress_misses += 1
        if drone.progress_misses < PROGRESS_MISSES:
            return
        if not self._cancel_leg(drone):
            return  # Goal acceptance may still be pending; try again without issuing a new goal.
        drone.cancelling_blocked = True
        self.note(f'{drone.id}: no waypoint progress for {PROGRESS_MISSES} checks; cancelling before reassignment')

    def _heartbeat_healthy(self, drone):
        return (drone.airborne and not drone.crashed and not drone.landed and not drone.done and drone.loc_lost is None
                and drone.waiting_for is None and drone.yield_to is None
                and hasattr(self.transport, 'heartbeat') and self.transport.heartbeat(drone.id))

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
            if drone.climbing:                 # climbed in place for a leg over furniture: now fly that leg
                drone.climbing = False
                return
            # A near-zero doorway approach is already reached when sent. Replanning it immediately can recreate
            # the same approach forever; continue the already-planned crossing and retain its passage checks.
            was_short_passage = (drone.leg < len(drone.single) and drone.single[drone.leg]
                                 and drone.leg_start_xy is not None and drone.sent_xy is not None
                                 and math.dist(drone.leg_start_xy, drone.sent_xy) < NEAR_WAYPOINT_M)
            drone.leg += 1
            if drone.leg < len(drone.points) and drone.goal.kind != 'takeoff' and not was_short_passage:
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
            drone.hover_until = now + (DWELL_S if goal.kind == 'search' else
                                       VERIFY_LOOK_MAX_S if goal.kind == 'confirm' else OBSERVE_S)
            if goal.kind == 'confirm' and goal.target is not None:
                self.verify_looks.setdefault(drone.id, []).append([now, None, goal.target, tuple(goal.xy), 0, goal.yaw])
            return
        if goal.kind == 'explore':
            if goal.frontier is None:
                self.map.visited_frontiers.append(goal.xy)
            else:
                self.approach_points.append((goal.xy, self.map.stats()['explored_m2'], now))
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
            for look in self.verify_looks.get(drone.id, []):
                if look[1] is None:
                    look[1] = now                    # its frames taken until now still count, however late
            confirmed = any(t['id'] == goal.target and t['confirmed'] for t in self.targets.targets)
            if not confirmed:
                self.verify_pending.append((goal.target, drone.id, now))
        # A finished task leaves the task list at once. It used to stay there until the next fleet decision, and the
        # drone that had just finished it called back and was given it again: it was nearest, being where the drone
        # was (Gazebo run 2 Dec 01:39: one search completed three times in 10 s).
        self.tasks.pop(goal.id, None)
        self.waiting_tasks.pop(goal.id, None)
        if goal.kind == 'search':
            self.done_views.add(goal.id)
            if goal.yaw is not None and not goal.recheck:
                self.map.mark_view(goal.xy, goal.yaw)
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
        if goal is not None and goal.kind == 'home':
            drone.home_blocked += 1
        self.note(f'{drone.id}: {goal.title.lower()} dropped ({why}); switching to its next best task')
        drone.skipped.append(goal.xy)
        # Another drone may still have a way in: the task stays open to the others.
        self.blocked[goal.id] = why
        if goal.kind == 'search' and not goal.recheck:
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
        drone.single, drone.pass_wait, drone.waiting_for, drone.yielded = [], None, None, False
        self._clear_passage(drone, self.transport.pose(drone.id))
        drone.in_flight, drone.hover_until = False, 0.0
        drone.cancel_requested, drone.cancelling_blocked = False, False
        drone.heartbeat_still_since, drone.heartbeat_pending_since = None, None
        drone.heartbeat_cancel, drone.heartbeat_retries = False, 0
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
                                'waiting_for': drone.waiting_for, 'wait_context': drone.wait_context,
                                'yielding': drone.yield_to is not None,
                                'landed': drone.landed, 'airborne': drone.airborne, 'recalled': drone.recalled,
                                'loc_lost': bool(drone.loc_lost and not drone.loc_lost.get('relocalised')),
                                'loc_state': ({k: drone.loc_lost[k] for k in ('cause', 'state', 'error_m')}
                                              if drone.loc_lost else None),
                                'zone': drone.zone[1], 'zone_level': drone.zone[0],
                                'leg_speed': drone.leg_speed if drone.goal else None,
                                'altitude': drone.altitude if drone.goal else None, 'leg_zones': drone.leg_kinds}
        targets = self.targets.summary()
        targets['total'] = self.targets_total
        return {'run_id': self.run_id, 'mode': 'explore', 'full_search': self.full_search, 'phase': self.phase,
                't': self.now() if self.stopped_t is None else self.stopped_t, 'time_all_found_s': self.stopped_t,
                'sim_start_t': self.t0, 'finished': self.finished, 'tasks': tasks, 'drones': drones,
                'explore_share': round(self.explore_share, 2), 'work_m2': self.work_m2, 'allocation': self.allocation, 'incident_checks': dict(self.checked),
                'notes': self.notes[-40:], 'targets': targets, 'explore': self.map.stats(),
                'frontiers': len(self.map.frontiers()), 'risk': self.map.risk_stats()}

    def write_record(self) -> None:
        if self.out_dir is None:
            return
        self.out_dir.mkdir(parents=True, exist_ok=True)
        record = self.summary()
        record['notes'] = self.notes                  # all of them (the live summary keeps the last 40)
        record['sighting_trace'] = list(self.targets.trace)   # the latest sighting decisions and their reasons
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


def _chain(frontiers, within: float) -> list:
    """Frontier fragments grouped where goals are within `within` m of one another, chained (single linkage)."""
    groups = []
    for f in frontiers:
        near = [g for g in groups if any(math.dist(f['xy'], h['xy']) <= within for h in g)]
        merged = [f] + [h for g in near for h in g]
        groups = [g for g in groups if not any(g is n for n in near)] + [merged]
    return groups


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
