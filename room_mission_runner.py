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


