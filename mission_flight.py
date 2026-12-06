"""Flight timing and crash checks used by Mission Control."""

from __future__ import annotations

import math

POSE_MAX_AGE_S = 2.0          # for offering work; drone_flight applies its own 0.5 s gate per goal
REJECT_RETRIES = 15           # goals rejected on a momentarily stale pose (VM: ~0.43 s pose period)
RETRY_DELAY_S = 2.0
LEG_TIME_SLOW_MPS = 0.3       # a leg gets the time this speed needs, three times over, plus LEG_TIME_EXTRA_S ...
LEG_TIME_EXTRA_S = 30.0       # ... then it is cancelled and counts as aborted (3D-VFH can oscillate for minutes)
CRASH_TILT_DEG = 60.0         # PX4 attitude beyond this, held CRASH_TILT_S, is a crash (missions fly under ~15 deg)
CRASH_TILT_S = 1.0
CRASH_FLOOR_M = 0.4           # a drone that has flown, sitting this low for CRASH_FLOOR_S, has come down
CRASH_FLOOR_S = 3.0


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
    def check(drone, now: float, tilt_deg, z) -> str | None:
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
