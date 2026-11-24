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


def hanging_near(grid, a, b, radius=X500_RADIUS_M + 0.16) -> float | None:
    """
    Return the lowest bottom of a hanging object (a ceiling lamp) the segment a-b passes under or beside
    within `radius`, if it is low enough to reach the rotors (with OVERHEAD_MARGIN_M), else None.

    Gazebo deploy 2026-11-24: a drone on a straight leg passed right under a lamp (bottom 1.55 m) at a true
    1.25 m, rotors at 1.55 m, and struck it. Fan's clearance checks +-0.14 m about the drone's height only.
    """
    a, b = np.asarray(a, float), np.asarray(b, float)
    top = max(a[2], b[2]) + ROTOR_TOP_M + OVERHEAD_MARGIN_M
    room = grid.region_at(a[:2])
    rooms = {r for r in (room, grid.region_at(b[:2])) if r is not None}
    lowest = None
    for r in rooms:
        for lo, hi in grid.for_region(r).boxes:
            # Only things hanging from the ceiling (lamps, chandeliers: their tops reach it). Not standing
            # furniture or walls, and not wall-hung pictures and mirrors (bottoms near 1.0 m): counting those
            # sent a leg down to 0.56 m into a cabinet (Gazebo deploy 2026-11-24).
            if lo[2] < 0.3 or lo[2] > top or hi[2] - lo[2] > 2.4 or hi[2] < CEILING_HUNG_TOP_M:
                continue
            n = max(2, int(np.linalg.norm(b[:2] - a[:2]) / 0.05) + 1)
            pts = a[:2] + (b[:2] - a[:2]) * np.linspace(0.0, 1.0, n)[:, None]
            gap = np.hypot(np.clip(pts[:, 0], lo[0], hi[0]) - pts[:, 0], np.clip(pts[:, 1], lo[1], hi[1]) - pts[:, 1])
            if float(gap.min()) < radius:
                lowest = lo[2] if lowest is None else min(lowest, lo[2])
    return None if lowest is None else float(lowest)


def under_hanging_altitude(grid, a, b, altitude) -> float:
    """The leg's height: the search height, or lower to pass a hanging object close by with the margin."""
    bottom = hanging_near(grid, a, b)
    if bottom is None:
        return altitude
    return min(altitude, bottom - ROTOR_TOP_M - OVERHEAD_MARGIN_M)


def clear_line(grid, a, b) -> bool:
    """True when the straight segment a-b stays in one room and clear of its walls and furniture by Fan's
    flight margins (`waypoint_geometry.Clearance`: 0.48 m horizontal, 0.14 m vertical, from the SDF map).

    The mission flies such legs `direct` (drone_flight's slow straight leg) instead of 3D-VFH: VFH inflates
    every map cell by 0.72 m, sees doorways and nearby walls as closed and, when blocked, can wander and sink
    (lab VM, 2026-11-22: 3.5 m off course, down to 0.21 m).
    """
    a, b = np.asarray(a, float), np.asarray(b, float)
    room = grid.region_at(a[:2])
    if room is None or room != grid.region_at(b[:2]):
        return False
    cache = grid.__dict__.setdefault('_mission_clearance', {})
    if room not in cache:
        from mission_planner.waypoint_geometry import Clearance
        cache[room] = Clearance(grid.for_region(room))
    return bool(cache[room].reachable(a, [b])[0])


PATH_STEP_M = 0.2


def _clearance(grid, room):
    cache = grid.__dict__.setdefault('_mission_clearance', {})
    if room not in cache:
        from mission_planner.waypoint_geometry import Clearance
        cache[room] = Clearance(grid.for_region(room))
    return cache[room]


# The X500's real envelope about the reported height z (see SEARCH_ALTITUDE_M): gear at z, rotors at z + 0.30,
# 0.39 m radius. Path planning margins: 0.03 m sideways, 0.10 m under the gear, 0.15 m over the rotors.
BODY_XY_M = X500_RADIUS_M + 0.03
# 0.10 m over the rotors, not OVERHEAD_MARGIN_M: legs lowered under a lamp pass it by exactly that margin, and an
# envelope touching the lamp's bottom left a bathroom's approach point with no path (Gazebo deploy 2026-11-24).
BODY_BELOW_M, BODY_ABOVE_M = 0.10, ROTOR_TOP_M + 0.10


def body_clear(c, start, ends, xy=BODY_XY_M):
    """Mask: straight segments from start to each end that keep the drone's envelope off Fan's boxes."""
    from mission_planner.region_map import blocked_segments
    lift = (BODY_ABOVE_M - BODY_BELOW_M) / 2          # test the envelope's centre with its half-height
    margin = np.array([xy, xy, (BODY_ABOVE_M + BODY_BELOW_M) / 2])
    start = np.asarray(start, float) + [0.0, 0.0, lift]
    ends = np.asarray(ends, float).reshape(-1, 3) + [0.0, 0.0, lift]
    (x0, y0), (x1, y1) = c.room
    inside = ((ends[:, 0] > x0 + xy) & (ends[:, 0] < x1 - xy) & (ends[:, 1] > y0 + xy) & (ends[:, 1] < y1 - xy))
    return inside & ~blocked_segments(start, ends, c.boxes, margin)


def clear_path(grid, a, b, step=PATH_STEP_M) -> list | None:
    """
    Return straight, clear segments from a to b inside one room ([b] if the line itself is clear), else None.

    3D-VFH legs dithered: PX4 flew the commanded 0.25 m/s but the direction kept flipping, so drones made
    0.04-0.1 m/s of progress (Gazebo deploys 2026-11-24). Planning around furniture on Fan's map (A* with the
    X500's real envelope, then pulled taut) lets those legs be flown direct, along a line, at the leg's speed.
    Fan's +-0.48 m, +-0.14 m margins split a 3 m corridor with a table into two islands; the X500 fits by.
    """
    import heapq
    a, b = np.asarray(a, float), np.asarray(b, float)
    if clear_line(grid, a, b):
        return [tuple(b)]
    room = grid.region_at(a[:2])
    if room is None or room != grid.region_at(b[:2]):
        return None
    c = _clearance(grid, room)
    z = float(b[2])
    (x0, y0), (x1, y1) = c.room
    xs, ys = np.arange(x0 + step / 2, x1, step), np.arange(y0 + step / 2, y1, step)
    cells = np.array([(x, y, z) for x in xs for y in ys])
    if not len(cells):
        return None
    free = np.array([bool(body_clear(c, p, [p])[0]) for p in cells])
    index = {(round(p[0], 3), round(p[1], 3)): i for i, p in enumerate(cells)}

    def nearest_free(pt):
        # Waypoints (door approach points, viewpoints) may sit nearer furniture than the margins: they are
        # flown to anyway. Join them to a nearby clear cell, checked with the bare radius.
        d = np.linalg.norm(cells[:, :2] - pt[:2], axis=1) + np.where(free, 0.0, np.inf)
        for k in np.argsort(d)[:8]:
            if not np.isfinite(d[k]) or d[k] > 1.0:
                break
            if body_clear(c, np.r_[pt[:2], z], cells[k:k + 1], X500_RADIUS_M - 0.09)[0]:
                return int(k)
        return None
    start, goal = nearest_free(a), nearest_free(b)
    if start is None or goal is None:
        return None
    best, came, heap = {start: 0.0}, {}, [(0.0, start)]
    steps = [(dx, dy) for dx in (-1, 0, 1) for dy in (-1, 0, 1) if dx or dy]
    while heap:
        _, k = heapq.heappop(heap)
        if k == goal:
            break
        p = cells[k]
        nbrs = [index.get((round(p[0] + dx * step, 3), round(p[1] + dy * step, 3))) for dx, dy in steps]
        nbrs = [n for n in nbrs if n is not None and free[n]]
        if not nbrs:
            continue
        for n, good in zip(nbrs, body_clear(c, p, cells[nbrs])):
            cost = best[k] + float(np.linalg.norm(cells[n][:2] - p[:2]))
            if good and cost < best.get(n, np.inf):
                best[n], came[n] = cost, k
                heapq.heappush(heap, (cost + float(np.linalg.norm(cells[n][:2] - cells[goal][:2])), n))
    if goal not in best:
        return None
    chain, k = [goal], goal
    while k != start:
        k = came[k]
        chain.append(k)
    nodes = [np.r_[a[:2], z]] + [cells[k] for k in reversed(chain)] + [b]
    out, here = [], 0
    while here < len(nodes) - 1:      # pull taut: the farthest node in a clear straight line
        ok = body_clear(c, nodes[here], nodes[here + 1:])
        far = here + 1 + int(np.nonzero(ok)[0].max()) if ok.any() else here + 1
        out.append(tuple(map(float, nodes[far])))
        here = far
    out[-1] = tuple(map(float, b))
    return out


# ---------- Viewpoints ----------

@dataclass(frozen=True)
class Viewpoint:
    id: str
    xyz: tuple
    yaw: float
    new_cells: int


def plan_viewpoints(grid, room: int, start_xy=None, target: float = TARGET_COVERAGE, max_views: int = 16) -> list:
    """Greedy set of Fan's candidate views covering `target` of the room's coverable free cells,
    ordered as a nearest-neighbour tour from `start_xy`."""
    planner = Planner(grid.for_region(room))
    masks = planner.masks
    if not len(masks):
        return []
    coverable = masks.any(0)
    goal = math.ceil(target * int(coverable.sum()))
    covered = np.zeros(masks.shape[1], bool)
    chosen = []
    while int(covered.sum()) < goal and len(chosen) < max_views:
        gains = (masks & ~covered).sum(1)
        best = int(np.argmax(gains))
        if gains[best] == 0:
            break
        chosen.append((best, int(gains[best])))
        covered |= masks[best]
    positions = planner.positions
    here = np.asarray(start_xy if start_xy is not None else positions[planner.views[chosen[0][0]][0]][:2], float)
    ordered = []
    remaining = list(chosen)
    while remaining:
        nxt = min(remaining, key=lambda c: float(np.linalg.norm(positions[planner.views[c[0]][0]][:2] - here)))
        remaining.remove(nxt)
        ordered.append(nxt)
        here = positions[planner.views[nxt[0]][0]][:2]
    views = []
    for n, (index, gain) in enumerate(ordered):
        position, yaw = planner.views[index]
        views.append(Viewpoint(f'room{room}-v{n:02d}', tuple(float(v) for v in positions[position]),
                               float(yaw), gain))
    return views


# ---------- Coverage ----------

class RoomCoverage:
    """Cells of one room seen so far, from poses held at viewpoints (Fan's `Observation`)."""

    def __init__(self, grid, room: int):
        self.room = room
        self.map = grid.for_region(room)
        self.obs = Observation(self.map)
        self.views_done: set = set()

    def update(self, position, quaternion, stamp_ns: int, viewpoint_id: str | None = None) -> int:
        frame = {'stamp': int(stamp_ns), 'position': list(map(float, position)),
                 'quaternion': list(map(float, quaternion)), 'K': self.map.k.tolist(), 'status': 'COMPLETE',
                 'match': {'method': 'exact_timestamp', 'matched_stamp_ns': int(stamp_ns)}, 'age_s': 0.0,
                 'optical_frame': getattr(self.map, 'optical_frame', 'drone_0/camera_optical_frame')}
        added = self.obs.update(frame)
        if viewpoint_id:
            self.views_done.add(viewpoint_id)
        return added

    @property
    def fraction(self) -> float:
        free = self.map.free
        return float(self.obs.checked[free].sum() / max(1, int(free.sum())))


# ---------- Scheduler records ----------

def make_search_task(task_id: str, room: int, label: str, viewpoints, created_at, *, priority: int = 1,
                     producer: str = 'room-mission-planner', max_attempts: int = 2):
    """A SEARCH_ROOM task in the shape task_assignment_example.make_task uses."""
    from mission_models import CheckKind, Condition, Goal, Provenance, Task, TaskKind
    from task_assignment import LAB_ROUTINES
    ids = tuple(v.id for v in viewpoints)
    if not ids:
        raise ValueError(f'room {room} ({label}) has no safe viewpoint')
    return Task(
        id=task_id, kind=TaskKind.SEARCH_ROOM, goal=Goal(region_id=f'room{room}', viewpoint_ids=ids),
        priority=priority, required_capabilities=LAB_ROUTINES[TaskKind.SEARCH_ROOM].capabilities,
        preconditions=(), ongoing_guards=(),
        completion_criteria=(Condition(f'{task_id}-views', CheckKind.VIEWPOINTS_INSPECTED, task_id,
                                       required_ids=ids),),
        created=Provenance(producer, created_at, 1), max_attempts=max_attempts)


def route_result(task_id: str, uav_id: str, route: Route | None, map_ref, computed_at,
                 producer: str = 'room-mission-router', reason: str = ''):
    from task_assignment import RouteResult
    if route is None:
        return RouteResult(task_id, uav_id, False, None, map_ref, computed_at, producer, reason=reason or 'no route')
    return RouteResult(task_id, uav_id, True, route.travel_cost_s, map_ref, computed_at, producer,
                       region_ids=tuple(f'room{r}' for r in route.rooms))


# ---------- Doorway locks ----------

@dataclass
class DoorLocks:
    """One UAV in a doorway at a time (the scheduler makes no region reservations yet)."""
    held: dict = field(default_factory=dict)

    def acquire(self, key: tuple, uav: str) -> bool:
        owner = self.held.get(key)
        if owner in (None, uav):
            self.held[key] = uav
            return True
        return False

    def release(self, uav: str, key: tuple | None = None) -> None:
        for k in [k for k, owner in self.held.items() if owner == uav and (key is None or k == key)]:
            del self.held[k]
