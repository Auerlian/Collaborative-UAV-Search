"""Room-search mission core: turn "search the bedroom" into door routes, viewpoints, coverage and tasks.

Pure Python (numpy/scipy through Fan's planner), no ROS. `room_mission_node.py` uses it to drive PX4
navigators. It reuses, unchanged:
- Fan's `GeneratedRegionMap` (rooms, types, doorways, camera model), `Planner` (candidate views and their
  coverage masks) and `Observation` (cells seen from a pose);
- the team's `mission_models.Task` / `task_assignment.RouteResult` records for the scheduler.
"""
from __future__ import annotations

from dataclasses import dataclass, field
import heapq
import math
import os
from pathlib import Path
import re
import sys

import numpy as np

ROOT = Path(__file__).resolve().parent
PLANNER_ROOT = ROOT / 'mission_planner_handoff'
for path in (ROOT, PLANNER_ROOT):
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))

# Fan's target_mapping modules call keybord_control.common.apply_project_environment() at import time, which
# sets ROS_DOMAIN_ID=73 and Fan's Gazebo partition. The mission runs in the Combined fleet's domain, so keep
# the caller's values: otherwise the mission node silently joins domain 73 and never hears the drones.
_CALLER_ENV = {key: os.environ.get(key) for key in ('ROS_DOMAIN_ID', 'GZ_PARTITION')}
from mission_planner.generated_region_map import GeneratedRegionMap  # noqa: E402
from mission_planner.observation_map import Observation  # noqa: E402
from mission_planner.viewpoint_planner import Planner  # noqa: E402
for _key, _value in _CALLER_ENV.items():
    if _value is None:
        os.environ.pop(_key, None)
    else:
        os.environ[_key] = _value

PX4_DRONE_SDF = ROOT / 'px4_demo' / 'drone.sdf'
# Search at one height, in the frame PX4 and the navigation pose report (Gazebo's model frame, 0 on the
# ground). The X500 hangs from that frame: landing gear at +0.00 m, base_link at +0.24 m, rotors at +0.30 m
# (`merge` include of x500 with its 0.24 m model pose). So the gear must clear furniture tops and the rotors
# the ceiling lamps. Six generated worlds: 95% of 322 standing pieces top out at or under 1.05 m (15 reach
# 1.05-1.30 m, none 1.30-1.60 m); 70 lamps hang with bottoms at 1.55 m. At 1.15 m both clear by 0.10 m.
# Gazebo deploys 2026-11-24: at 1.5 m and 1.3 m drones struck lamps; at 1.0 m two clipped a 1.01 m cabinet.
SEARCH_ALTITUDE_M = 1.15
DOOR_STANDOFF_M = 0.8        # waypoints this far before and after a door centre, on its normal
CRUISE_SPEED_MPS = 0.5       # for travel-cost estimates only
TARGET_COVERAGE = 0.95


def load_world(world: Path, drone_sdf: Path = PX4_DRONE_SDF, altitude: float = SEARCH_ALTITUDE_M):
    """Fan's map of a generated world, with candidate views at the mission's search altitude."""
    grid = GeneratedRegionMap.from_world(world, drone_sdf=drone_sdf)
    return with_altitude(grid, altitude)


def with_altitude(grid, altitude: float = SEARCH_ALTITUDE_M):
    grid.cfg = {**grid.cfg, 'candidate_heights_m': [float(altitude)]}
    return grid


# ---------- Rooms ----------

class Rooms:
    """Resolve room references: "bedroom", "bedroom 2", 7, "room 7", (x, y) or "all"."""

    def __init__(self, grid):
        self.grid = grid
        self.by_type: dict[str, list[int]] = {}
        for rid in sorted(grid.regions):
            self.by_type.setdefault(self._norm(grid.regions[rid]['type']), []).append(rid)

    @staticmethod
    def _norm(text) -> str:
        return ' '.join(str(text).strip().lower().replace('_', ' ').split())

    def label(self, rid: int) -> str:
        kind = self._norm(self.grid.regions[rid]['type'])
        same = self.by_type[kind]
        return kind if len(same) == 1 else f'{kind} {same.index(rid) + 1}'

    def all(self) -> list[int]:
        return sorted(self.grid.regions)

    def resolve(self, spec) -> list[int]:
        if isinstance(spec, (tuple, list)) and len(spec) in (2, 3):
            rid = self.grid.region_at(np.asarray(spec[:2], float))
            if rid is None:
                raise ValueError(f'no room contains {tuple(spec)}')
            return [rid]
        if isinstance(spec, (int, np.integer)):
            if int(spec) not in self.grid.regions:
                raise ValueError(f'unknown room id {spec}')
            return [int(spec)]
        text = self._norm(spec)
        if text == 'all':
            return self.all()
        match = re.fullmatch(r'(?:room\s*)?(\d+)', text)
        if match:
            return self.resolve(int(match.group(1)))
        match = re.fullmatch(r'(.+?)\s+(\d+)', text)
        if match and match.group(1) in self.by_type:
            rooms = self.by_type[match.group(1)]
            index = int(match.group(2)) - 1
            if not 0 <= index < len(rooms):
                raise ValueError(f'there are {len(rooms)} {match.group(1)} rooms, not {index + 1}')
            return [rooms[index]]
        if text in self.by_type:
            return list(self.by_type[text])
        raise ValueError(f'unknown room {spec!r}; known types: {", ".join(sorted(self.by_type))}')


# ---------- Door routes ----------

@dataclass(frozen=True)
class Waypoint:
    xyz: tuple
    direct: bool = False        # straight leg through a doorway (drone_flight `direct`)
    kind: str = 'transit'       # 'approach' (before a door), 'door' (straight through), 'entry'
    door: tuple | None = None   # doorway key for DoorLocks


@dataclass(frozen=True)
class Route:
    rooms: tuple
    waypoints: tuple
    length_m: float

    @property
    def travel_cost_s(self) -> float:
        return self.length_m / CRUISE_SPEED_MPS


def door_normal(bounds, xy) -> np.ndarray:
    """Unit normal of the doorway in `xy`, pointing out of the room with these bounds."""
    (x0, y0), (x1, y1) = bounds
    x, y = xy
    distances = {(-1.0, 0.0): abs(x - x0), (1.0, 0.0): abs(x - x1), (0.0, -1.0): abs(y - y0), (0.0, 1.0): abs(y - y1)}
    return np.array(min(distances, key=distances.get))


def door_key(a: int, b: int, xy) -> tuple:
    return (min(a, b), max(a, b), round(float(xy[0]), 2), round(float(xy[1]), 2))


def room_of(grid, xy):
    """The room containing xy, or the nearest room (e.g. while standing in a doorway)."""
    rid = grid.region_at(np.asarray(xy, float)[:2])
    if rid is not None:
        return rid
    def gap(r):
        lo, hi = np.asarray(grid.regions[r]['bounds'], float)
        return float(np.linalg.norm(np.maximum(0, np.maximum(lo - xy[:2], np.asarray(xy[:2]) - hi))))
    return min(grid.regions, key=gap)


def plan_route(grid, start_xyz, target_room: int, altitude: float = SEARCH_ALTITUDE_M) -> Route:
    """Shortest door-to-door route (Dijkstra over doorways) from a position to a room."""
    start = np.asarray(start_xyz, float)
    first = room_of(grid, start)
    if first == target_room:
        return Route((first,), (), 0.0)
    queue = [(0.0, 0, first, tuple(start[:2]), ())]
    best = {}
    counter = 0
    while queue:
        cost, _, room, pos, doors = heapq.heappop(queue)
        if room == target_room:
            return _route_from_doors(grid, first, doors, cost, altitude)
        if best.get((room, pos), math.inf) <= cost:
            continue
        best[(room, pos)] = cost
        for door in grid.regions[room]['doorways']:
            xy = tuple(float(v) for v in door['xy'])
            step = float(np.linalg.norm(np.subtract(xy, pos)))
            counter += 1
            heapq.heappush(queue, (cost + step, counter, int(door['to']), xy, doors + ((room, int(door['to']), xy),)))
    raise ValueError(f'room {target_room} is not reachable from room {first}')


def _route_from_doors(grid, first, doors, cost, altitude) -> Route:
    waypoints, rooms = [], [first]
    for room, to, xy in doors:
        normal = door_normal(grid.regions[room]['bounds'], xy)
        centre = np.asarray(xy, float)
        key = door_key(room, to, xy)
        before = centre - DOOR_STANDOFF_M * normal
        after = centre + DOOR_STANDOFF_M * normal
        waypoints.append(Waypoint((*before, altitude), False, 'approach', key))
        waypoints.append(Waypoint((*after, altitude), True, 'door', key))
        rooms.append(to)
    return Route(tuple(rooms), tuple(waypoints), cost + 2 * DOOR_STANDOFF_M * len(doors))


ROTOR_TOP_M = 0.30            # the X500's rotors above the reported height (see SEARCH_ALTITUDE_M)
X500_RADIUS_M = 0.39          # rotor tip, corner to centre
OVERHEAD_MARGIN_M = 0.15
CEILING_HUNG_TOP_M = 2.4      # generated rooms are 2.5 m high; lamps hang from 2.5 m


