"""Mission runner: the team's FleetCoordinator assigns SEARCH_ROOM tasks; each drone flies door routes and
Fan-style viewpoints through its PX4 navigator; coverage and VIEWS_DONE evidence go back to the scheduler.

No ROS here. A transport object moves the drones (see `room_mission_node.RosTransport`; tests use a fake):
    transport.send_goal(uav, xyz, yaw=None, direct=False, max_speed=0.0) -> None   # one goal per UAV
    transport.goal_result(uav) -> None | 'SUCCEEDED' | 'REJECTED' | 'ABORTED'
    transport.pose(uav) -> None | (xyz, quaternion_xyzw, stamp_ns, age_s)
    transport.camera_age(uav) -> seconds since the last camera frame (inf if none)
    transport.set_max_speed(uav, mps) and transport.cancel(uav)   # optional: used with a deployed fleet plan

With a deployed fleet plan (fleet_deploy.DeployedControl, from the Fleet Coordination page), mission control also
decides each drone's role and risk profile and applies the plan's rules: explorers peek into unrevealed rooms,
investigators fly to failed drones, drones keep out of hazard rooms above their tolerance (turning back when a room
they enter proves too dangerous), hover `dwell` at viewpoints, fly at their profile's speed and fly home at their
battery reserve. Injected hazard failures and the battery come from the same model the plan was evolved in.
"""
from __future__ import annotations

from dataclasses import dataclass, field
import json
import math
import os
from pathlib import Path
import time

import numpy as np

import fleet_sim as fs
import room_mission as rm
from collaboration import Ack, Message, MessageKind
from coordination_kernel import FactKind, MapRef, MotionLimits, Report, ReportKind, ViewsValue
from fleet_coordinator import FleetCoordinator
from mission_models import (AltitudeBand, ExecutionState, HealthStatus, Point3, PoseEstimate, Provenance, RoleKind,
                            Stamp, TaskKind, TaskStatus, UAV)
from role_assignment import RoleRules
from task_assignment import LAB_ROUTINES, WAITING, TaskScheduler

EVIDENCE_PRODUCER = 'generated-room-search'     # as in test_fleet_coordinator.py
ROUTE_PRODUCER = 'generated-route-adapter'
POSE_MAX_AGE_S = 2.0          # for offering work; drone_flight applies its own 0.5 s gate per goal
CAMERA_MAX_AGE_S = 2.0        # a viewpoint counts only with a recent camera frame
REJECT_RETRIES = 15           # goals rejected on a momentarily stale pose (VM: ~0.43 s pose period)
ABORT_RETRIES = 2             # an aborted leg is often a passing blockage (a teammate in the way)
HOME_RETRIES = 5              # deployed plan: failed legs of a flight home are retried, then the drone lands in place
RETRY_DELAY_S = 2.0
ATTEMPT_LEASE_S = 900.0
LEG_TIME_SLOW_MPS = 0.3       # a leg gets the time this speed needs, three times over, plus LEG_TIME_EXTRA_S ...
LEG_TIME_EXTRA_S = 30.0       # ... then it is cancelled and counts as aborted (3D-VFH can oscillate for minutes)
PER_LEG_SPEEDS = os.environ.get('ROOM_MISSION_LEG_SPEEDS', '1') != '0'   # off: the navigator's own speeds
DOOR_SPEED_MPS = 0.3          # door crossings: an X500 has 0.11-0.19 m a side in a 1.0 m door
PACE_GUESS_SHARE = 0.5        # deployed plan: until measured, a drone covers ground at half its transit speed ...
DOOR_TIME_S = 20.0            # ... and takes this long per door (approach, turn square, cross)
PACE_SMOOTHING = 0.3          # weight of each new measured leg in the running pace
TAKEOFF_BELOW_M = 0.9         # a leg sent to a drone this low starts with a takeoff ...
TAKEOFF_ALLOWANCE_S = 30.0    # ... and gets this much longer
INVESTIGATE_RETRIES = 1       # deployed plan: an investigation whose legs keep aborting is closed from where it got to
CRASH_TILT_DEG = 60.0         # PX4 attitude beyond this, held CRASH_TILT_S, is a crash (missions fly under ~15 deg)
CRASH_TILT_S = 1.0
CRASH_FLOOR_M = 0.4           # a drone that has flown, sitting this low for CRASH_FLOOR_S, has come down
CRASH_FLOOR_S = 3.0
DECIDE_EVERY_S = 2.0          # deployed plan: mission-control job and battery decisions per drone       # scheduler policy_duration_s: a room search takes minutes (lab mocks used 20 s)


@dataclass
class Leg:
    xyz: tuple
    yaw: float | None = None
    direct: bool = False
    kind: str = 'transit'          # approach | door | viewpoint
    viewpoint: str | None = None
    door: tuple | None = None


@dataclass
class Drone:
    id: str
    attempt: str | None = None
    task: str | None = None
    legs: list = field(default_factory=list)
    leg: int = 0
    in_flight: bool = False
    rejects: int = 0
    aborts: int = 0
    wait_until: float = 0.0
    reports: int = 0          # control messages sent (per UAV sequence)
    attempt_reports: int = 0  # report sequence for the current attempt
    job: str | None = None    # deployed plan only: 'peek', 'investigate' or 'home' (outside the scheduler)
    job_room: int | None = None
    job_incident: int | None = None
    hover_until: float = 0.0  # deployed plan only: peek/investigation hover at the doorway
    last_xyz: tuple | None = None
    last_t: float | None = None
    speed_sent: float | None = None
    pace_mps: float | None = None   # measured: metres per second over its finished legs (not doors)
    door_s: float | None = None     # measured: seconds per door crossing
    sent_from: tuple | None = None  # where the current goal was sent from
    decided_at: float = -1e9  # deployed plan only: last mission-control job decision (route planning is costly)
    crashed: str | None = None  # why the drone is out: a real crash seen in PX4's attitude or its height
    airborne: bool = False      # has been above 0.7 m (a drone on the ground before takeoff has not crashed)
    landed: bool = False        # a land command was sent
    tilted_since: float | None = None
    low_since: float | None = None
    sent_at: float = 0.0        # when the current goal was sent, and its time limit (see leg_time_limit)
    leg_limit: float = math.inf


def shape_legs(grid, start_xyz, legs) -> list:
    """
    Fly what can be flown straight: legs clear in the map go direct, legs that furniture blocks get A*-planned
    straight segments (rm.clear_path), and only the rest are left to 3D-VFH. Legs near lamps fly lower.

    3D-VFH legs made 0.04-0.1 m/s of net progress (it keeps flipping direction) and timed out; straight legs
    follow their line at the leg speed (Gazebo deploys 2026-11-24).
    """
    out = []
    prev = (float(start_xyz[0]), float(start_xyz[1]), rm.SEARCH_ALTITUDE_M)
    for leg in legs:
        if leg.kind == 'door':
            out.append(leg)
        else:
            path = rm.clear_path(grid, prev, leg.xyz)
            if path:
                for xyz in path[:-1]:
                    out.append(Leg(tuple(xyz), None, True, 'transit'))
                leg.direct = True
            else:
                leg.direct = False
            out.append(leg)
        prev = leg.xyz
    prev = (float(start_xyz[0]), float(start_xyz[1]), rm.SEARCH_ALTITUDE_M)
    for leg in out:
        if leg.kind == 'door':
            lower_doorway(grid, out, leg)
        else:
            lower_under_lamps(grid, prev, leg)
        prev = leg.xyz
    return out


def lower_under_lamps(grid, start, leg) -> None:
    """Fly a leg that passes close to a ceiling lamp lower, by the rotor height and a margin (see rm.hanging_near)."""
    z = rm.under_hanging_altitude(grid, start, leg.xyz, leg.xyz[2])
    if z < leg.xyz[2]:
        leg.xyz = (*leg.xyz[:2], z)


def lower_doorway(grid, legs, door_leg) -> None:
    """Fly a door crossing (approach point and far side) lower when a ceiling lamp hangs close to it."""
    i = legs.index(door_leg)
    if i == 0 or legs[i - 1].kind != 'approach':
        return
    approach = legs[i - 1]
    z = rm.under_hanging_altitude(grid, approach.xyz, door_leg.xyz, door_leg.xyz[2])
    if z < door_leg.xyz[2]:
        approach.xyz = (*approach.xyz[:2], z)
        door_leg.xyz = (*door_leg.xyz[:2], z)


def leg_time_limit(start_xyz, goal_xyz) -> float:
    """Return the seconds a leg may take before it is cancelled as stuck."""
    if start_xyz is None:
        return math.inf
    return 3.0 * math.dist(start_xyz, goal_xyz) / LEG_TIME_SLOW_MPS + LEG_TIME_EXTRA_S


class CrashWatch:
    """
    Tell a real crash in Gazebo from PX4's attitude and the drone's height.

    Gazebo deploy 2026-11-23: drone1 tipped over in a doorway (PX4 tilt 75 deg) and lay on the floor,
    while mission control still counted it flying a room search, so the rooms waited for it ("no
    eligible UAV", 21,503 times) until the run was stopped.
    """

    @staticmethod
    def check(drone: 'Drone', now: float, tilt_deg, z) -> str | None:
        """Return why the drone has crashed, once, else None. tilt_deg or z may be None (unknown)."""
        if drone.crashed:
            return None
        if z is not None and z > 0.7:     # the search flies at 1.0 m (room_mission.SEARCH_ALTITUDE_M)
            drone.airborne = True
        if tilt_deg is not None and tilt_deg > CRASH_TILT_DEG:
            drone.tilted_since = now if drone.tilted_since is None else drone.tilted_since
            if now - drone.tilted_since >= CRASH_TILT_S:
                return f'PX4 attitude {tilt_deg:.0f} deg off level: tipped over'
        else:
            drone.tilted_since = None
        if drone.airborne and z is not None and z < CRASH_FLOOR_M:
            drone.low_since = now if drone.low_since is None else drone.low_since
            if now - drone.low_since >= CRASH_FLOOR_S:
                return f'down at {z:.2f} m without being landed'
        else:
            drone.low_since = None
        return None


class MissionRunner:
    def __init__(self, grid, rooms_spec, fleet, transport, *, run_id: str, out_dir: Path | None = None,
                 clock=time.monotonic, target_coverage: float = rm.TARGET_COVERAGE,
                 attempt_lease_s: float = ATTEMPT_LEASE_S, mission_control=None):
        self.grid, self.transport, self.run_id, self.out_dir, self.clock = grid, transport, run_id, out_dir, clock
        self.mc = mission_control   # fleet_deploy.DeployedControl, or None for the fixed all-finder mission
        self.t0 = clock()
        self.rooms = rm.Rooms(grid)
        specs = [rooms_spec] if isinstance(rooms_spec, (str, int, tuple)) else list(rooms_spec)
        wanted = []
        for spec in specs:
            for rid in self.rooms.resolve(spec):
                if rid not in wanted:
                    wanted.append(rid)
        self.map_ref = MapRef(getattr(grid, 'sha', 'generated-world')[:16], 1, 'map')
        scheduler = TaskScheduler(run_id, self.map_ref, LAB_ROUTINES,
                                  MotionLimits(1.0, AltitudeBand(0.5, 2.0, 'map'), 0.48), ROUTE_PRODUCER,
                                  {FactKind.VIEWS_DONE: EVIDENCE_PRODUCER}, pose_max_age_s=POSE_MAX_AGE_S,
                                  policy_duration_s=attempt_lease_s, coordinator_epoch=f'{run_id}-runner',
                                  executor_boot='px4-sitl')
        self.coordinator = FleetCoordinator(scheduler, tuple(fleet),
                                            RoleRules('fixed', {u: RoleKind.FINDER for u in fleet}))
        self.drones = {u: Drone(u) for u in fleet}
        self.locks = rm.DoorLocks()
        self.coverage, self.views, self.task_room, self.labels = {}, {}, {}, {}
        self.notes = []
        for rid in wanted:
            label = self.rooms.label(rid)
            views = rm.plan_viewpoints(grid, rid, target=target_coverage)
            if not views:
                self.note(f'{label}: no safe viewpoint at {rm.SEARCH_ALTITUDE_M} m; not searched')
                continue
            task_id = f"search-{label.replace(' ', '-')}-r{rid}"
            self.coordinator.add_task(rm.make_search_task(task_id, rid, label, views, self.stamp()), self.now())
            self.task_room[task_id], self.labels[task_id], self.views[task_id] = rid, label, views
            self.coverage[rid] = rm.RoomCoverage(grid, rid)
        self.coordinator.start(self.now(), 'room-search mission')
        for drone in self.drones.values():   # each executor acknowledges Start (collaboration gate)
            self.control(drone, Ack(run_id, f'{run_id}/start', drone.id, self.stamp()))
        self.finished = False

    # ----- time and messages -----
    def now(self) -> float:
        return round(self.clock() - self.t0, 3)

    def stamp(self, seconds: float | None = None) -> Stamp:
        # The scheduler's run clock: acknowledgements, reports and evidence are refused on any other clock.
        return self.coordinator.scheduler.stamp(self.now() if seconds is None else seconds)

    def note(self, text: str) -> None:
        self.notes.append({'t': self.now(), 'note': text})

    def control(self, drone: Drone, payload) -> None:
        drone.reports += 1
        self.coordinator.send(Message(MessageKind.CONTROL, drone.id, drone.reports, payload), self.now())
        self.coordinator.deliver(self.now(), budget=0)

    def report(self, drone: Drone, kind: ReportKind, quiescent: bool = False) -> None:
        scheduler = self.coordinator.scheduler
        execution = scheduler.ledger[scheduler.find_attempt(drone.attempt)]
        drone.attempt_reports += 1
        self.control(drone, Report(execution.proposal.key, drone.attempt_reports, kind, self.stamp(), quiescent))

    # ----- one control step -----
    def tick(self) -> None:
        if self.finished:
            return
        now = self.clock() - self.t0
        self._check_crashes(now)
        if self.mc is not None:
            self._mission_control(now)
        for drone in self.drones.values():
            if drone.attempt:
                self._advance(drone, now)
            elif drone.job:
                self._advance_job(drone, now)
        if self.mc is not None:
            self._decide(now)
        self._assign()
        if self._all_done():
            ok = all(self.coordinator.scheduler.tasks[t].task.status == TaskStatus.COMPLETED for t in self.task_room)
            # Collaboration's Complete needs a verified target; a room-search mission closes with Abort.
            self.coordinator.close(self.now(), complete=False,
                                   reason='room searches finished' if ok else 'room searches ended with failures')
            self.finished = True
            for drone in self.drones.values():
                self._land(drone)
            self.note('mission finished: every drone told to land')
        self.write_record()

    def _uav_record(self, drone: Drone):
        pose = self.transport.pose(drone.id)
        if pose is None or pose[3] > POSE_MAX_AGE_S:
            return None
        xyz, quat, _, age = pose
        at = self.stamp(max(0.0, self.now() - age))
        estimate = PoseEstimate(Point3(*map(float, xyz)), tuple(map(float, quat)), 'map',
                                Provenance('slam-pose-adapter', at, 1))
        state = ExecutionState.IDLE if drone.attempt is None else ExecutionState.TRAVELLING
        return UAV(drone.id, search_capabilities(),
                   HealthStatus.OPERATIONAL, state, Provenance('px4-status-adapter', at, 1), pose_estimate=estimate)

    def _route(self, task_id: str, drone: Drone, xyz):
        try:
            route, reason = rm.plan_route(self.grid, xyz, self.task_room[task_id]), ''
        except ValueError as exc:
            route, reason = None, str(exc)
        return rm.route_result(task_id, drone.id, route, self.map_ref, self.stamp(), ROUTE_PRODUCER, reason)

    def _assign(self) -> None:
        scheduler = self.coordinator.scheduler
        waiting = [t for t, e in scheduler.tasks.items() if e.task.status in WAITING and t in self.task_room]
        idle = [d for d in self.drones.values() if d.attempt is None and d.job is None and not d.crashed
                and (self.mc is None or self.mc.working(d.id))]
        busy = [d for d in self.drones.values() if d.attempt is not None]
        uavs, routes = [], []
        # Route facts expire after the scheduler's fact_max_age_s (10 s): refresh running attempts every tick.
        for drone in busy:
            pose = self.transport.pose(drone.id)
            if pose is not None:
                routes.append(self._route(drone.task, drone, pose[0]))
        for drone in idle if waiting else ():
            record = self._uav_record(drone)
            if record is None:
                continue
            uavs.append(record)
            xyz = (record.pose_estimate.position.x, record.pose_estimate.position.y, record.pose_estimate.position.z)
            for task_id in waiting:
                if self.mc is None or self.mc.may_search(drone.id, self.task_room[task_id]):
                    routes.append(self._route(task_id, drone, xyz))
        if not routes:
            return
        for attempt in self.coordinator.assign(uavs, routes, self.now()):
            self._dispatch(attempt)

    def _dispatch(self, attempt_id: str) -> None:
        scheduler = self.coordinator.scheduler
        execution = scheduler.ledger[scheduler.find_attempt(attempt_id)]
        drone = self.drones[execution.proposal.key.uav]
        task_id = execution.proposal.key.task
        room = self.task_room[task_id]
        xyz, *_ = self.transport.pose(drone.id)
        route = rm.plan_route(self.grid, xyz, room)
        entry = route.waypoints[-1].xyz[:2] if route.waypoints else xyz[:2]
        ordered = {v.id: v for v in self.views[task_id]}
        tour = rm.plan_viewpoints(self.grid, room, entry)  # same views, re-ordered from the entry point
        legs = [Leg(w.xyz, None, w.direct, w.kind, None, w.door) for w in route.waypoints]
        legs += [Leg(v.xyz, v.yaw, False, 'viewpoint', v.id) for v in tour if v.id in ordered]
        # Straight legs that are clear in the map fly `direct`; 3D-VFH only where furniture blocks the line.
        legs = shape_legs(self.grid, xyz, legs)
        drone.attempt, drone.task, drone.legs, drone.leg = attempt_id, task_id, legs, 0
        drone.in_flight, drone.rejects, drone.aborts, drone.attempt_reports, drone.wait_until = False, 0, 0, 0, 0.0
        self.report(drone, ReportKind.ACCEPTED)
        self.report(drone, ReportKind.APPLIED)
        self.note(f'{drone.id} takes {self.labels[task_id]} ({attempt_id}): {len(route.waypoints) // 2} doors, '
                  f'{len(legs) - len(route.waypoints)} viewpoints')

    def _advance(self, drone: Drone, now: float) -> None:
        scheduler = self.coordinator.scheduler
        phase = scheduler.ledger[scheduler.find_attempt(drone.attempt)].phase.value
        if phase in ('cancel_requested', 'cancelled', 'failed', 'rejected', 'succeeded'):
            if drone.in_flight:
                return  # let the current goal finish before releasing the drone
            self.locks.release(drone.id)
            if phase == 'cancel_requested':
                self.report(drone, ReportKind.CANCELLED, quiescent=True)
            self._release(drone)
            return
        if drone.in_flight:
            outcome = self._goal_outcome(drone, now)
            if outcome is None:
                return
            drone.in_flight = False
            self._leg_outcome(drone, drone.legs[drone.leg], outcome, now)
            return
        if now < drone.wait_until:
            return
        if drone.leg >= len(drone.legs):
            self._finish(drone)
            return
        leg = drone.legs[drone.leg]
        if leg.door is not None and not self.locks.acquire(leg.door, drone.id):
            drone.wait_until = now + 1.0   # doorway busy
            return
        self._send(drone, leg, now)

    def _send(self, drone: Drone, leg: Leg, now: float) -> None:
        """Send a leg's goal, noting when, and how long it may take."""
        pose = self.transport.pose(drone.id)
        drone.sent_at, drone.leg_limit = now, leg_time_limit(pose[0] if pose else None, leg.xyz)
        if pose is not None and float(pose[0][2]) < TAKEOFF_BELOW_M:
            drone.leg_limit += TAKEOFF_ALLOWANCE_S   # arming and the climb come first (24 s on the ThinkBook)
        drone.sent_from = tuple(map(float, pose[0])) if pose else None
        speed = self._leg_speed(drone, leg)
        if speed:
            self.transport.send_goal(drone.id, leg.xyz, leg.yaw, leg.direct, max_speed=speed)
        else:
            self.transport.send_goal(drone.id, leg.xyz, leg.yaw, leg.direct)
        drone.in_flight = True

    def _leg_speed(self, drone: Drone, leg: Leg) -> float:
        """
        The leg's speed under a deployed plan (0: the navigator's own): doors slow, searching at the profile's
        search speed, everything else (approaches, transit, home, peeks, investigations) at its transit speed.
        """
        if self.mc is None or not PER_LEG_SPEEDS:
            return 0.0
        risk = self.mc.risk(drone.id)
        if leg.kind == 'door':
            return DOOR_SPEED_MPS
        if leg.kind == 'viewpoint':
            return float(risk.speed_mps)
        return float(risk.travel_mps)

    def _measure(self, drone: Drone, leg: Leg, now: float) -> None:
        """Learn the drone's real pace from a finished leg (for its battery reserve and distance estimates)."""
        seconds = now - drone.sent_at
        if seconds <= 0 or drone.sent_from is None:
            return
        if leg.kind == 'door':
            drone.door_s = seconds if drone.door_s is None else (
                (1 - PACE_SMOOTHING) * drone.door_s + PACE_SMOOTHING * seconds)
            return
        metres = math.dist(drone.sent_from, leg.xyz)
        if metres < 0.5:
            return
        pace = metres / seconds
        drone.pace_mps = pace if drone.pace_mps is None else (
            (1 - PACE_SMOOTHING) * drone.pace_mps + PACE_SMOOTHING * pace)

    def _goal_outcome(self, drone: Drone, now: float):
        """The goal's result, or 'ABORTED' (after cancelling it) once it is over its time limit."""
        outcome = self.transport.goal_result(drone.id)
        if outcome is None and now - drone.sent_at > drone.leg_limit:
            self.note(f'{drone.id}: leg to {tuple(round(v, 2) for v in drone.legs[drone.leg].xyz)} '
                      f'over its {drone.leg_limit:.0f} s limit; cancelled')
            if hasattr(self.transport, 'cancel'):
                self.transport.cancel(drone.id)
            return 'ABORTED'
        return outcome

    def _leg_outcome(self, drone: Drone, leg: Leg, outcome: str, now: float) -> None:
        if outcome == 'SUCCEEDED':
            self._measure(drone, leg, now)
            if leg.kind == 'door':
                self.locks.release(drone.id, leg.door)
            if leg.viewpoint:
                self._observe(drone, leg)
                if self.mc is not None:   # hover for the profile's observation dwell before the next leg
                    drone.wait_until = now + self.mc.risk(drone.id).dwell_s
            drone.leg += 1
            drone.rejects = drone.aborts = 0
        elif outcome == 'REJECTED' and drone.rejects < REJECT_RETRIES:
            drone.rejects += 1
            drone.wait_until = now + RETRY_DELAY_S
        elif outcome == 'ABORTED' and drone.aborts < ABORT_RETRIES:
            drone.aborts += 1
            drone.wait_until = now + RETRY_DELAY_S
        elif leg.viewpoint and outcome == 'ABORTED':
            # One unreachable viewpoint does not fail the room: the scheduler judges the views done.
            self.note(f'{drone.id}: viewpoint {leg.viewpoint} unreachable; skipped')
            drone.leg += 1
            drone.rejects = drone.aborts = 0
            drone.wait_until = now + RETRY_DELAY_S
        else:
            self.note(f'{drone.id}: {leg.kind} leg to {tuple(round(v, 2) for v in leg.xyz)} {outcome.lower()}; '
                      f'attempt {drone.attempt} failed')
            self.locks.release(drone.id)
            # Hand the room to a teammate for the retry (the scheduler would otherwise re-offer it to this UAV).
            self.coordinator.scheduler.exclude_uav(drone.task, drone.id, f'{outcome.lower()} {leg.kind} leg in this room')
            self.report(drone, ReportKind.FAILED, quiescent=True)
            self._release(drone)

    def _observe(self, drone: Drone, leg: Leg) -> None:
        pose = self.transport.pose(drone.id)
        camera = self.transport.camera_age(drone.id)
        if pose is None or camera > CAMERA_MAX_AGE_S:
            self.note(f'{drone.id}: no fresh pose/camera at {leg.viewpoint}; viewpoint not counted')
            return
        xyz, quat, stamp_ns, _ = pose
        room = self.task_room[drone.task]
        try:
            self.coverage[room].update(xyz, quat, stamp_ns, leg.viewpoint)
        except ValueError as exc:   # e.g. pose drifted outside the room
            self.note(f'{drone.id}: {leg.viewpoint} not counted: {exc}')

    def _finish(self, drone: Drone) -> None:
        room = self.task_room[drone.task]
        done = frozenset(self.coverage[room].views_done & {v.id for v in self.views[drone.task]})
        self.coordinator.scheduler.record_evidence(drone.attempt, FactKind.VIEWS_DONE, ViewsValue(done),
                                                   EVIDENCE_PRODUCER, self.now(), self.now())
        self.report(drone, ReportKind.SUCCEEDED, quiescent=True)
        self.note(f'{drone.id} finished {self.labels[drone.task]}: {len(done)}/{len(self.views[drone.task])} views, '
                  f'coverage {self.coverage[room].fraction:.0%}')
        scheduler = self.coordinator.scheduler
        if scheduler.ledger[scheduler.find_attempt(drone.attempt)].phase.value == 'cancel_requested':
            # Success refused (views missing, e.g. one skipped as unreachable): confirm the stop, so the room
            # is retried or closed. Unconfirmed, it stayed "running" with no drone on it.
            self.note(f'{drone.id}: {self.labels[drone.task]} not accepted as complete; attempt stopped')
            self.report(drone, ReportKind.CANCELLED, quiescent=True)
        self._release(drone)

    def _release(self, drone: Drone) -> None:
        drone.attempt = drone.task = None
        drone.legs, drone.leg, drone.in_flight = [], 0, False

    def _all_done(self) -> bool:
        scheduler = self.coordinator.scheduler
        terminal = {TaskStatus.COMPLETED, TaskStatus.FAILED, TaskStatus.CANCELLED}
        if any(d.attempt is not None or d.job is not None for d in self.drones.values()):
            return False
        if all(scheduler.tasks[t].task.status in terminal for t in self.task_room):
            return True
        if self.mc is None:
            return False
        # Deployed plan: rooms nobody may take (hazards above every tolerance, or no drone left) end the mission.
        left = [t for t in self.task_room if scheduler.tasks[t].task.status not in terminal]
        able = [d.id for d in self.drones.values() if self.mc.working(d.id)]
        if any(self.mc.role(u) == 'investigator' and self.mc.open_incidents_for(u) for u in able):
            # Gazebo deploy 2026-11-24: the investigator closed one incident and, in the same tick, this check
            # saw no drone allowed to search (still an investigator, with a second crash open) and ended the
            # mission with 8 rooms left. After its investigations it returns to its own role.
            return False
        if not able or not any(self.mc.may_search(u, self.task_room[t]) for u in able for t in left):
            if not getattr(self, '_stuck_noted', False):
                self._stuck_noted = True
                self.note(f'mission control: {len(left)} room(s) left that no active drone may take')
            return not any(self._frontier_left(u) for u in able if self.mc.role(u) == 'explorer')
        return False

    # ----- deployed fleet plan (mission control) -----
    def _seconds_to(self, uav, room) -> float:
        pose = self.transport.pose(uav)
        if pose is None:
            return math.inf
        try:
            route = rm.plan_route(self.grid, pose[0], room)
        except ValueError:
            return math.inf
        # The drone's measured pace, not the evolution model's (fs.DOOR_PASS_S = 2.5 s, profile speed): with the
        # model's pace flights home took 3-6 min and two drones emptied their batteries on the way (Gazebo
        # deploys 2026-11-24). A door really takes ~20 s (approach, turn square, cross).
        drone = self.drones[uav]
        pace = drone.pace_mps or PACE_GUESS_SHARE * self.mc.risk(uav).travel_mps
        door_s = drone.door_s or DOOR_TIME_S
        return route.length_m / pace + door_s * (len(route.waypoints) // 2)

    def _frontier_left(self, uav) -> list:
        """Unrevealed rooms with a route from where the drone is (peek targets)."""
        rooms = [r for r in self.grid.regions if r not in self.mc.revealed and not self.mc.closed(r)
                 and not any(d.job == 'peek' and d.job_room == r for d in self.drones.values())]
        return [r for r in rooms if self._seconds_to(uav, r) < math.inf]

    def _blocked_by_hazard(self) -> list:
        flying = [u for u in self.drones if self.mc.working(u)]
        best = max((self.mc.tolerance(u) for u in flying), default=-1)
        terminal = {TaskStatus.COMPLETED, TaskStatus.FAILED, TaskStatus.CANCELLED}
        return [r for t, r in self.task_room.items()
                if self.coordinator.scheduler.tasks[t].task.status not in terminal
                and r in self.mc.revealed and self.mc.hazard(r) > best]

    def _check_crashes(self, now: float) -> None:
        """Take a drone that has really crashed out of the mission (and tell mission control)."""
        for drone in self.drones.values():
            if drone.crashed or (self.mc is not None and self.mc.drones[drone.id].state == 'landed'):
                continue
            pose = self.transport.pose(drone.id)
            z = float(pose[0][2]) if pose is not None and pose[3] <= POSE_MAX_AGE_S else None
            tilt = self.transport.tilt_deg(drone.id) if hasattr(self.transport, 'tilt_deg') else None
            why = CrashWatch.check(drone, now, tilt, z)
            if why is None:
                continue
            drone.crashed = why
            self.note(f'{drone.id} crashed: {why}')
            if self.mc is not None and self.mc.active(drone.id):
                region = self._region_near(pose[0][:2]) if pose is not None else None
                self.mc.fail(drone.id, region, now, f'crashed in Gazebo: {why}')
            self._drone_failed(drone, f'crashed: {why}')

    def _region_near(self, xy):
        """
        The room at xy, or else the nearest one (a crash in a doorway is in no room).

        Gazebo run 223704-95c4: drone1 and drone3 crashed in a doorway, their incident had no room, and
        planning the investigation to room None stopped the mission runner (KeyError in the room label).
        """
        region = self.grid.region_at(xy)
        if region is not None:
            return region
        xy = np.asarray(xy, dtype=float)[:2]

        def gap(rid):
            lo, hi = (np.asarray(b, dtype=float) for b in self.grid.regions[rid]['bounds'])
            return float(np.hypot(*np.maximum(np.maximum(lo - xy, xy - hi), 0.0)))
        return min(self.grid.regions, key=gap) if self.grid.regions else None

    def _mission_control(self, now: float) -> None:
        mc = self.mc
        for drone in self.drones.values():
            pose = self.transport.pose(drone.id)
            if pose is None or not mc.active(drone.id):
                continue
            xyz = tuple(map(float, pose[0]))
            region = self.grid.region_at(xyz[:2])
            dt = 0.0 if drone.last_t is None else max(0.0, now - drone.last_t)
            speed = 0.0 if not dt or drone.last_xyz is None else math.dist(xyz[:2], drone.last_xyz[:2]) / dt
            drone.last_xyz, drone.last_t = xyz, now
            failure = mc.fly(drone.id, region, dt, speed, now)
            if failure:
                self._drone_failed(drone, failure)
                continue
            # A finder entering an unrevealed room reveals it, and turns back if it is too dangerous for it.
            if drone.attempt and region is not None and region == self.task_room.get(drone.task):
                if region not in mc.revealed:
                    mc.reveal(region, now, drone.id)
                    if not mc.allowed_after_reveal(drone.id, region):
                        self.note(f'{drone.id}: {self.rooms.label(region)} is hazard {mc.hazard(region)}, above its '
                                  f'tolerance {mc.tolerance(drone.id)}; turning back')
                        self._abandon(drone, 'room too hazardous for this drone')
        self._decide(now)

    def _decide(self, now: float) -> None:
        """Mission control's rules and the jobs they start. Called before drones advance and again before the
        scheduler assigns rooms, so a drone that has just come free is claimed by the rules first (a free drone
        was handed a room in the same tick instead of investigating a failure, Gazebo deploy 2026-11-23)."""
        mc = self.mc
        idle = {u: (d.attempt is None and d.job is None) for u, d in self.drones.items()}
        roles = {u: mc.role(u) for u in self.drones}
        mc.control(now, lambda u: idle[u], self._seconds_to, self._frontier_left, self._blocked_by_hazard)
        for drone in self.drones.values():
            if mc.role(drone.id) != roles[drone.id]:
                drone.decided_at = -1e9   # a new role: decide its job now, not after the throttle
        for drone in self.drones.values():
            pose = self.transport.pose(drone.id)
            # No decisions for a drone without a fresh pose (SLAM still starting): its distance home is unknown,
            # and an unknown distance read as "not enough battery" sent drone1 home 1.5 s into the first deploy.
            if not mc.active(drone.id) or pose is None or pose[3] > POSE_MAX_AGE_S:
                continue
            risk = mc.risk(drone.id)
            # The navigator's cap: the profile's faster speed. Each leg then carries its own (see _leg_speed).
            speed = max(risk.speed_mps, risk.travel_mps)
            if drone.speed_sent != speed and hasattr(self.transport, 'set_max_speed'):
                self.transport.set_max_speed(drone.id, speed)
                drone.speed_sent = speed
            # Battery and job decisions plan routes: at most every DECIDE_EVERY_S per drone (CPU on a 4-core laptop).
            if now - drone.decided_at < DECIDE_EVERY_S:
                continue
            drone.decided_at = now
            home = mc.start[drone.id]
            to_home = self._seconds_to(drone.id, home)
            if math.isinf(to_home):
                continue
            if mc.drones[drone.id].state == 'returning':
                if drone.job is None:   # its flight home was interrupted: start it again
                    self._start_job(drone, 'home', home, None, now)
                continue
            if drone.attempt is not None and mc.must_go_home(drone.id, to_home):
                # The reserve is a hard limit: hand the room back and fly home now.
                self.note(f'mission control: {drone.id} reached its battery reserve mid-search; room handed back')
                self._abandon(drone, 'battery reserve reached')
                mc.returning(drone.id, now)
                self._start_job(drone, 'home', home, None, now)
                continue
            if drone.attempt is not None or drone.job is not None:
                continue
            if mc.must_go_home(drone.id, to_home):
                self.note(f'mission control: {drone.id} flies home at its battery reserve')
                mc.returning(drone.id, now)
                self._start_job(drone, 'home', home, None, now)
                continue
            role = mc.role(drone.id)
            if role == 'investigator':
                open_ = mc.open_incidents_for(drone.id)
                if open_:
                    k = min(open_, key=lambda i: self._seconds_to(drone.id, mc.incidents[i]['room']))
                    mc.incidents[k]['assigned'] = drone.id
                    self._start_job(drone, 'investigate', mc.incidents[k]['room'], k, now)
            elif role == 'explorer':
                rooms = self._frontier_left(drone.id)
                if rooms:
                    room = min(rooms, key=lambda r: self._seconds_to(drone.id, r))
                    self._start_job(drone, 'peek', room, None, now)

    def _start_job(self, drone: Drone, job: str, room: int, incident, now: float) -> None:
        """Fly a job outside the scheduler: to the doorway of a room (peek, investigate) or home."""
        pose = self.transport.pose(drone.id)
        if pose is None:
            return
        xyz = pose[0]
        try:
            route = rm.plan_route(self.grid, xyz, room)
        except ValueError as exc:
            where = self.rooms.label(room) if room in self.grid.regions else f'room {room}'
            self.note(f'{drone.id}: no route for {job} to {where}: {exc}')
            return
        waypoints = list(route.waypoints)
        if job in ('peek', 'investigate'):
            # Stop at the doorway into the room: the last door leg is the step inside.
            while waypoints and waypoints[-1].kind != 'door':
                waypoints.pop()
            if waypoints:
                waypoints.pop()
        legs = [Leg(w.xyz, None, w.direct, w.kind, None, w.door) for w in waypoints]
        if job == 'home':
            spawn = self.grid.spawns[list(self.drones).index(drone.id) % len(self.grid.spawns)]
            legs.append(Leg((float(spawn.x), float(spawn.y), rm.SEARCH_ALTITUDE_M), None, False, 'transit'))
        # As for room searches: legs clear in the map fly direct. Gazebo deploy 2026-11-24: a flight home
        # left every approach to 3D-VFH, which overshot its approach point by 0.7 m into a door's wall end.
        legs = shape_legs(self.grid, xyz, legs)
        drone.job, drone.job_room, drone.job_incident, drone.legs, drone.leg = job, room, incident, legs, 0
        drone.in_flight, drone.rejects, drone.aborts, drone.wait_until, drone.hover_until = False, 0, 0, 0.0, 0.0
        self.note(f'mission control: {drone.id} ({self.mc.role(drone.id)}) {job} {self.rooms.label(room)}')

    def _advance_job(self, drone: Drone, now: float) -> None:
        if not self.mc.active(drone.id):
            return
        if drone.in_flight:
            outcome = self._goal_outcome(drone, now)
            if outcome is None:
                return
            drone.in_flight = False
            leg = drone.legs[drone.leg]
            if outcome == 'SUCCEEDED':
                self._measure(drone, leg, now)
                if leg.kind == 'door':
                    self.locks.release(drone.id, leg.door)
                drone.leg += 1
                drone.rejects = drone.aborts = 0
            elif outcome == 'REJECTED' and drone.rejects < REJECT_RETRIES:
                drone.rejects += 1
                drone.wait_until = now + RETRY_DELAY_S
            elif drone.job == 'home' and drone.aborts < HOME_RETRIES:
                # Never give up on the flight home after one failed leg (Gazebo deploy 2026-11-23: a dropped
                # home job let the scheduler hand the drone new rooms until its battery ran out).
                drone.aborts += 1
                drone.wait_until = now + RETRY_DELAY_S
            elif drone.job == 'investigate' and drone.aborts < INVESTIGATE_RETRIES:
                drone.aborts += 1
                drone.wait_until = now + RETRY_DELAY_S
            elif drone.job == 'investigate':
                # Gazebo deploy 2026-11-23: the doorway leg aborted (blocked) every 5 s for over an hour, the
                # investigator was never free, and the remaining rooms had no eligible drone.
                self.note(f'mission control: {drone.id} cannot reach {self.rooms.label(drone.job_room)}; '
                          'investigation closed from where it got to')
                self.mc.resolved(drone.job_incident, now, drone.id, 'investigated from as near as it could get')
                self._end_job(drone)
            elif drone.job == 'home':
                self.locks.release(drone.id)
                if hasattr(self.transport, 'cancel'):
                    self.transport.cancel(drone.id)
                self.mc.landed(drone.id, now, 'landed where it was: the flight home kept failing')
                self.note(f'mission control: {drone.id} cannot get home; landed where it was')
                self._end_job(drone)
                self._land(drone)
            else:
                self.note(f'{drone.id}: {drone.job} leg {outcome.lower()}; job dropped')
                self.locks.release(drone.id)
                self._end_job(drone)
            return
        if now < drone.wait_until:
            return
        if drone.leg < len(drone.legs):
            leg = drone.legs[drone.leg]
            if leg.door is not None and not self.locks.acquire(leg.door, drone.id):
                drone.wait_until = now + 1.0
                return
            self._send(drone, leg, now)
            return
        # At the doorway (or home): hover, then complete the job.
        if drone.job == 'home':
            self.mc.landed(drone.id, now)
            self.note(f'mission control: {drone.id} is home')
            self._end_job(drone)
            self._land(drone)
            return
        hover = fs.PEEK_S if drone.job == 'peek' else fs.INVESTIGATE_S
        if not drone.hover_until:
            drone.hover_until = now + hover
            return
        if now < drone.hover_until:
            return
        if drone.job == 'peek':
            self.mc.reveal(drone.job_room, now, drone.id)
        else:
            self.mc.resolved(drone.job_incident, now, drone.id)
        self._end_job(drone)

    def _end_job(self, drone: Drone) -> None:
        # A peek or investigation stops at a doorway's approach point, which takes the doorway lock without
        # passing through: release it, or teammates wait at that door for ever.
        self.locks.release(drone.id)
        drone.job = drone.job_room = drone.job_incident = None
        drone.legs, drone.leg, drone.in_flight, drone.hover_until = [], 0, False, 0.0

    def _abandon(self, drone: Drone, why: str) -> None:
        """Give up the drone's room search (it is handed to a teammate the room suits)."""
        self.locks.release(drone.id)
        if hasattr(self.transport, 'cancel'):
            self.transport.cancel(drone.id)
        self.coordinator.scheduler.exclude_uav(drone.task, drone.id, why)
        self.report(drone, ReportKind.FAILED, quiescent=True)
        self._release(drone)

    def _land(self, drone: Drone) -> None:
        """Land the drone where it is: a drone that just hovers drifts into teammates (2026-11-24)."""
        if hasattr(self.transport, 'land') and not drone.landed:
            self.transport.land(drone.id)
            drone.landed = True

    def _drone_failed(self, drone: Drone, why: str) -> None:
        self.note(f'mission control: {drone.id} failed ({why}); it holds position, out of the mission')
        if drone.attempt:
            self._abandon(drone, why)
        else:
            self.locks.release(drone.id)
            if hasattr(self.transport, 'cancel'):
                self.transport.cancel(drone.id)
            self._end_job(drone)
        self._land(drone)

    # ----- record -----
    def summary(self) -> dict:
        scheduler = self.coordinator.scheduler
        tasks = []
        for task_id, room in self.task_room.items():
            entry = scheduler.tasks[task_id]
            owner = next((d.id for d in self.drones.values() if d.task == task_id), None)
            coverage = self.coverage[room]
            tasks.append({'task': task_id, 'room': room, 'label': self.labels[task_id],
                          'status': entry.task.status.value, 'attempts': entry.attempts, 'uav': owner,
                          'views_done': len(coverage.views_done), 'views': len(self.views[task_id]),
                          'coverage': round(coverage.fraction, 3)})
        drones = {}
        for drone in self.drones.values():
            pose = self.transport.pose(drone.id)
            drones[drone.id] = {'task': drone.task, 'job': drone.job, 'leg': drone.leg, 'legs': len(drone.legs),
                                'xyz': [round(v, 2) for v in pose[0]] if pose else None,
                                'pose_age_s': round(pose[3], 2) if pose else None}
        return {'run_id': self.run_id, 't': self.now(), 'finished': self.finished, 'tasks': tasks,
                'drones': drones, 'notes': self.notes[-40:]}

    def write_record(self) -> None:
        if self.out_dir is None:
            return
        self.out_dir.mkdir(parents=True, exist_ok=True)
        tmp = self.out_dir / 'mission.json.tmp'
        record = {**self.summary(), 'coordinator': self.coordinator.snapshot()}
        if self.mc is not None:
            record['mission_control'] = self.mc.record()
        tmp.write_text(json.dumps(record, indent=2, default=str))
        tmp.replace(self.out_dir / 'mission.json')


def search_capabilities():
    return LAB_ROUTINES[TaskKind.SEARCH_ROOM].capabilities
