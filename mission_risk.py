"""
Risk and layout helpers for the mission layer. The live runner uses build_layout; the other helpers below are
experimental and are not necessarily connected to the running mission.

Parts:
- RULES / max_leg_m: experimental leg-length limits for risk categories.
- build_layout: the live map split into spaces (rooms, hallways) at openings (doors, narrow passages), found from
  where the free space narrows between two walls.
- Airlocks: one drone per opening (request, wait, cross, clear). An overdue crossing calls a Check; only a Check can
  break a lock.
- wait_spot: where a queued drone waits: the nearest low-risk cell in its own space, clear of the opening.
- CrashZones, RiskControl.on_crash / on_check: the downed-UAV Check (actions a-e of RISK_DESIGN.md section 3).
- ScanJournal: who saw what and when, so a downed drone's map changes since it entered its space can be rolled back.
- RoomBook: tight rooms take fewer drones and get smaller clearances.
- HallwayLanes: height lanes in hallways, for explorers only.

numpy only (no scipy), so the tests run on any machine. Inputs are plain grids (GridView);
GridView.from_explore_map reads an exploration.ExploreMap without changing it.
"""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field
import math

import numpy as np

RES = 0.1                       # m per cell (exploration.RES)

# ----- risk rules -----------------------------------------------------------------------------------------------


@dataclass(frozen=True)
class Rule:
    level: int                  # 3 high, 2 medium, 1 low, 0 open
    max_leg_m: float            # legs are cut to this: the flight stack's speed follows goal distance
    behaviour: str


# Same kinds as exploration.RISK_KINDS ('map edge' is unknown space close by).
RULES = {
    'doorway': Rule(3, 1.0, 'airlock: one drone at a time'),
    'crash site': Rule(3, 1.0, 'Check first; then fly carefully'),
    'tight space': Rule(2, 1.5, 'explorers: hallway lanes; others: single file'),
    'cluttered': Rule(2, 1.5, 'go around; short legs'),
    'map edge': Rule(2, 1.5, 'short legs towards unknown space'),
    'furniture below': Rule(1, 2.0, 'go around (version 1)'),
    'hanging object': Rule(1, 2.0, 'go around; no upper lane'),
    'open': Rule(0, 3.0, ''),
}
SHORT_LEG_MPS = 0.76            # Ahmad's speed law for a 1 m goal (measured on the VM)


def max_leg_m(kinds) -> float:
    """The longest leg allowed through zones of these kinds (an unknown kind counts as high risk)."""
    return min([RULES.get(k, RULES['doorway']).max_leg_m for k in kinds] or [RULES['open'].max_leg_m])


# ----- grids ----------------------------------------------------------------------------------------------------


@dataclass
class GridView:
    """A snapshot of the map as plain arrays. Cell (i, j) has global key (i + k0[0], j + k0[1]); key = floor(xy / res)."""
    k0: tuple
    res: float
    free: np.ndarray                    # seen and not occupied
    wall: np.ndarray                    # occupied, full height (not furniture, not a hanging object)
    safe: np.ndarray | None = None      # where a drone may hover (enough clearance); free if not given
    level: np.ndarray | None = None     # risk level 0-3 per cell; 0 if not given
    hanging: np.ndarray | None = None
    unknown: np.ndarray | None = None   # not seen and not occupied; derived if not given

    def __post_init__(self):
        self.free = np.asarray(self.free, bool)
        self.wall = np.asarray(self.wall, bool)
        self.safe = self.free if self.safe is None else np.asarray(self.safe, bool)
        self.level = np.zeros(self.free.shape, np.uint8) if self.level is None else np.asarray(self.level)
        self.hanging = np.zeros(self.free.shape, bool) if self.hanging is None else np.asarray(self.hanging, bool)
        self.unknown = (~self.free & ~self.wall) if self.unknown is None else np.asarray(self.unknown, bool)
        self.k0 = (int(self.k0[0]), int(self.k0[1]))

    @property
    def shape(self):
        return self.free.shape

    def cell(self, xy) -> tuple:
        return (int(math.floor(xy[0] / self.res)) - self.k0[0], int(math.floor(xy[1] / self.res)) - self.k0[1])

    def centre(self, c) -> tuple:
        return ((c[0] + self.k0[0] + 0.5) * self.res, (c[1] + self.k0[1] + 0.5) * self.res)

    def inside(self, c) -> bool:
        return 0 <= c[0] < self.shape[0] and 0 <= c[1] < self.shape[1]

    def key(self, c) -> tuple:
        return (c[0] + self.k0[0], c[1] + self.k0[1])

    @classmethod
    def from_explore_map(cls, m) -> 'GridView':
        """Read an exploration.ExploreMap (copies; the map is not changed)."""
        import exploration as ex
        with m.lock:
            d = m.derived()
            r = m.risk()
            wall = d['occ'] & ~m.furniture & ~m.hanging
            return cls(tuple(int(v) for v in m.k0), ex.RES, d['free'].copy(), wall.copy(), m.safe(d).copy(),
                       r['level'].copy(), m.hanging.copy(), d['unknown'].copy())


N4 = ((1, 0), (-1, 0), (0, 1), (0, -1))


def label(mask) -> tuple:
    """4-connected components of mask: (labels int32, count)."""
    mask = np.asarray(mask, bool)
    labels = np.zeros(mask.shape, np.int32)
    n = 0
    h, w = mask.shape
    for i0, j0 in np.argwhere(mask):
        if labels[i0, j0]:
            continue
        n += 1
        labels[i0, j0] = n
        todo = deque([(i0, j0)])
        while todo:
            i, j = todo.popleft()
            for di, dj in N4:
                a, b = i + di, j + dj
                if 0 <= a < h and 0 <= b < w and mask[a, b] and not labels[a, b]:
                    labels[a, b] = n
                    todo.append((a, b))
    return labels, n


def _neighbours(mask) -> np.ndarray:
    """Cells 4-adjacent to mask (not in it)."""
    out = np.zeros_like(mask)
    out[1:] |= mask[:-1]
    out[:-1] |= mask[1:]
    out[:, 1:] |= mask[:, :-1]
    out[:, :-1] |= mask[:, 1:]
    return out & ~mask


WALL_GAP_CELLS = 3              # the lidar's free space stops ~0.25 m short of a wall (RAY_STOP_SHORT_M)


def _dilate(mask, r: int) -> np.ndarray:
    """Cells within r cells (square) of mask."""
    out = mask.copy()
    for _ in range(r):
        grown = out.copy()
        grown[1:] |= out[:-1]
        grown[:-1] |= out[1:]
        grown[:, 1:] |= grown[:, :-1].copy()
        grown[:, :-1] |= grown[:, 1:].copy()
        out = grown
    return out


def _wall_end(free_line, wall_line, start, step, gap):
    i = start
    for _ in range(gap + 1):
        if i < 0 or i >= len(wall_line) or free_line[i]:
            return None
        if wall_line[i]:
            return i
        i += step
    return None


def run_widths(free, wall, gap: int = WALL_GAP_CELLS) -> np.ndarray:
    """
    Per free cell, the wall-to-wall width (cells) of its run of free cells along axis 0, when a wall closes both ends
    within `gap` unseen cells; inf otherwise (open to unknown space or furniture: not a passage between walls).
    """
    out = np.full(free.shape, np.inf)
    for j in range(free.shape[1]):
        line = free[:, j]
        if not line.any():
            continue
        d = np.diff(np.concatenate([[0], line.astype(np.int8), [0]]))
        for a, b in zip(np.flatnonzero(d == 1), np.flatnonzero(d == -1)):
            lo = _wall_end(line, wall[:, j], a - 1, -1, gap)
            hi = _wall_end(line, wall[:, j], b, 1, gap) if lo is not None else None
            if hi is not None:
                out[a:b, j] = hi - lo - 1
    return out


# ----- layout: spaces and openings ------------------------------------------------------------------------------

OPENING_WIDTH_M = (0.6, 1.3)    # free space this wide between two walls is an opening (exploration.DOORWAY_WIDTH_M)
DOOR_DEPTH_M = 0.8              # an opening no deeper than this is a door; deeper is a narrow passage
MIN_SPACE_M2 = 0.5
MIN_OPENING_CELLS = 3
SAME_OPENING_M = 0.6            # an opening found again this close keeps its id
HALLWAY_WIDTH_M = 2.4
HALLWAY_ASPECT = 2.5
TIGHT_ROOM_M2 = 9.0             # a room with less free floor than this (furniture counts against it) ...
TIGHT_ROOM_WIDTH_M = 2.0        # ... or narrower than this is tight
SETTLED_FRONTIER_M = 1.0        # a space with less open edge than this is fully seen (only then judged tight)
TIGHT_CLEARANCE_M = 0.45        # lowest clearance that flew without a crash (DIAGNOSIS 38)
ROOM_CLEARANCE_M = 0.6


@dataclass
class Opening:
    id: int
    kind: str                   # 'door' or 'narrow'
    centre: tuple
    normal: tuple               # unit vector along the way through
    width: float
    depth: float
    spaces: tuple               # space ids on either side (one if it leads to unknown space)
    to_unknown: bool            # unseen space next to it: a way into unexplored space
    keys: frozenset = field(default_factory=frozenset, repr=False)


@dataclass
class Space:
    id: int
    kind: str                   # 'room' or 'hallway'
    area_m2: float
    length_m: float
    width_m: float
    settled: bool               # fully seen (little open edge left)
    tight: bool
    capacity: int               # drones at once (rooms)
    clearance_m: float          # route clearance inside it


@dataclass
class Layout:
    view: GridView
    space: np.ndarray           # space id per cell (0: none)
    opening: np.ndarray         # opening id per cell (0: none)
    spaces: dict
    openings: dict
    next_id: int = 1

    def space_at(self, xy) -> int:
        c = self.view.cell(xy)
        return int(self.space[c]) if self.view.inside(c) else 0

    def opening_at(self, xy) -> int:
        c = self.view.cell(xy)
        return int(self.opening[c]) if self.view.inside(c) else 0

    def openings_on(self, path) -> list:
        """Opening ids a polyline crosses, in order."""
        out = []
        pts = [tuple(p[:2]) for p in path]
        for a, b in zip(pts, pts[1:]):
            n = max(1, int(math.ceil(math.dist(a, b) / (self.view.res / 2))))
            for k in range(n + 1):
                oid = self.opening_at((a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n))
                if oid and (not out or out[-1] != oid):
                    out.append(oid)
        return out


def _shape(cells, res):
    """(length, width) in m of a set of cells: principal extent, and area / length."""
    area = len(cells) * res * res
    if len(cells) < 3:
        return res, res
    xy = cells * res
    cov = np.cov((xy - xy.mean(0)).T)
    big = float(np.linalg.eigvalsh(cov)[-1])
    length = max(res, math.sqrt(12 * max(big, 0.0)))
    return length, area / length


def build_layout(view: GridView, previous: Layout | None = None) -> Layout:
    """Split the map's free space into spaces at its openings. Ids carry over from `previous` where they match."""
    res = view.res
    w0 = run_widths(view.free, view.wall)
    w1 = run_widths(view.free.T, view.wall.T).T
    width = np.minimum(w0, w1) * res
    narrow = view.free & (width >= OPENING_WIDTH_M[0]) & (width <= OPENING_WIDTH_M[1])

    labels, n = label(view.free & ~narrow)
    space = np.zeros(view.shape, np.int32)
    sizes = np.bincount(labels.ravel(), minlength=n + 1)
    keep = [k for k in range(1, n + 1) if sizes[k] * res * res >= MIN_SPACE_M2]
    old_ids = _match_spaces(view, labels, keep, previous)
    next_id = previous.next_id if previous else 1
    spaces = {}
    # Unseen space next to free space is an open edge, except the thin unseen strip the lidar leaves along walls.
    open_unknown = view.unknown & ~_dilate(view.wall, WALL_GAP_CELLS)
    frontier = view.free & _neighbours(open_unknown)
    for k in keep:
        sid = old_ids.get(k)
        if sid is None:
            sid, next_id = next_id, next_id + 1
        mask = labels == k
        space[mask] = sid
        cells = np.argwhere(mask)
        length, wid = _shape(cells, res)
        area = len(cells) * res * res
        settled = frontier[mask].sum() * res < SETTLED_FRONTIER_M
        hallway = wid <= HALLWAY_WIDTH_M and length / max(wid, res) >= HALLWAY_ASPECT
        tight = (not hallway) and settled and (area < TIGHT_ROOM_M2 or wid < TIGHT_ROOM_WIDTH_M)
        capacity = 1 if tight else (2 if area < 25.0 else 3)
        spaces[sid] = Space(sid, 'hallway' if hallway else 'room', round(area, 2), round(length, 2), round(wid, 2),
                            bool(settled), bool(tight), capacity, TIGHT_CLEARANCE_M if tight else ROOM_CLEARANCE_M)

    olabels, m = label(narrow)
    opening = np.zeros(view.shape, np.int32)
    openings = {}
    used = set()
    for k in range(1, m + 1):
        mask = olabels == k
        cells = np.argwhere(mask)
        if len(cells) < MIN_OPENING_CELLS:
            continue
        across0 = int(np.sum(w0[mask] <= w1[mask]))     # narrow along axis 0: the way through is along axis 1
        normal = (0.0, 1.0) if across0 * 2 >= len(cells) else (1.0, 0.0)
        wid = float(np.median(width[mask]))
        depth = len(cells) * res * res / wid
        centre = tuple(float(v) for v in ((cells.mean(0) + view.k0 + 0.5) * res))
        ring = _neighbours(mask)
        touching = tuple(sorted({int(s) for s in space[ring] if s}))
        oid = None
        for old in (previous.openings.values() if previous else ()):
            if old.id not in used and math.dist(old.centre, centre) < SAME_OPENING_M:
                oid = old.id
                break
        if oid is None:
            oid, next_id = next_id, next_id + 1
        used.add(oid)
        opening[mask] = oid
        keys = frozenset(map(tuple, (cells + view.k0).tolist()))
        openings[oid] = Opening(oid, 'door' if depth <= DOOR_DEPTH_M else 'narrow', centre, normal, round(wid, 2),
                                round(depth, 2), touching, bool(open_unknown[ring].any()), keys)
    return Layout(view, space, opening, spaces, openings, next_id)


def _match_spaces(view, labels, keep, previous):
    """New component -> the previous space id it overlaps most (each old id used once)."""
    if previous is None:
        return {}
    old = previous.space
    off = (view.k0[0] - previous.view.k0[0], view.k0[1] - previous.view.k0[1])
    out, taken = {}, set()
    scores = []
    for k in keep:
        cells = np.argwhere(labels == k) + off
        ok = (cells[:, 0] >= 0) & (cells[:, 0] < old.shape[0]) & (cells[:, 1] >= 0) & (cells[:, 1] < old.shape[1])
        ids = old[cells[ok, 0], cells[ok, 1]]
        ids = ids[ids > 0]
        if len(ids):
            vals, counts = np.unique(ids, return_counts=True)
            for v, c in zip(vals, counts):
                scores.append((int(c), k, int(v)))
    for _, k, v in sorted(scores, reverse=True):
        if k not in out and v not in taken:
            out[k] = v
            taken.add(v)
    return out


# ----- airlocks -------------------------------------------------------------------------------------------------

STANDOFF_M = 0.8                # exploration.DOOR_STANDOFF_M[0]: centred this far in front before crossing
CLEAR_M = 0.8                   # this far past the opening's far edge, the crossing is done
SETTLE_S = 3.0
STALL_ALLOWANCE_S = 15.0        # Ahmad's flight loop stalls up to ~15 s (DIAGNOSIS 1); lower it once he fixes them


@dataclass
class Request:
    uav: str
    xy: tuple                   # where it asked from (its side of the opening)
    urgent: bool = False        # a Check: goes to the front of the queue
    path_m: float | None = None


@dataclass
class Crossing:
    uav: str
    opening: int
    side: int                   # +1 / -1: the side it entered from, along the opening's normal
    granted: float
    expected_s: float
    deadline: float
    state: str = 'crossing'     # crossing, checking (a Check is due or under way), backing_out, frozen (crashed)


class Airlocks:
    """One drone per opening: request, wait, cross, clear. Only a Check breaks a lock."""

    def __init__(self, *, stall_allowance_s: float = STALL_ALLOWANCE_S, short_leg_mps: float = SHORT_LEG_MPS,
                 settle_s: float = SETTLE_S):
        self.stall_allowance_s, self.short_leg_mps, self.settle_s = stall_allowance_s, short_leg_mps, settle_s
        self.openings: dict = {}
        self.holders: dict = {}         # opening id -> Crossing
        self.queues: dict = {}          # opening id -> [Request]

    def set_openings(self, openings: dict) -> None:
        """New map: newer geometry wins; an opening no longer found keeps its last geometry while held or queued."""
        self.openings.update(openings)

    # timing
    def expected_s(self, oid, path_m=None) -> float:
        o = self.openings[oid]
        path = path_m if path_m is not None else 2 * STANDOFF_M + o.depth + CLEAR_M
        return path / self.short_leg_mps + self.settle_s

    def _deadline(self, expected, now):
        return now + 2 * expected + self.stall_allowance_s

    def _side(self, oid, xy) -> int:
        o = self.openings[oid]
        along = (xy[0] - o.centre[0]) * o.normal[0] + (xy[1] - o.centre[1]) * o.normal[1]
        return 1 if along >= 0 else -1

    def _along(self, oid, xy) -> float:
        o = self.openings[oid]
        return (xy[0] - o.centre[0]) * o.normal[0] + (xy[1] - o.centre[1]) * o.normal[1]

    # requests
    def request(self, uav, oid, xy, now, *, urgent=False, path_m=None) -> str:
        """'cross' (the lock is this drone's) or 'wait' (queued: fly a wait task)."""
        held = self.holders.get(oid)
        if held is not None and held.uav == uav:
            return 'cross'
        queue = self.queues.setdefault(oid, [])
        mine = next((r for r in queue if r.uav == uav), None)
        if mine is None:
            mine = Request(uav, tuple(xy[:2]), urgent, path_m)
            at = sum(1 for r in queue if r.urgent) if urgent else len(queue)
            queue.insert(at, mine)
        if held is None and queue[0] is mine:
            self._grant(oid, now)
            return 'cross'
        return 'wait'

    def _grant(self, oid, now):
        r = self.queues[oid].pop(0)
        expected = self.expected_s(oid, r.path_m)
        self.holders[oid] = Crossing(r.uav, oid, self._side(oid, r.xy), now, expected,
                                     self._deadline(expected, now))
        return r.uav

    def instruction(self, uav):
        """('cross', opening id), ('wait', opening id, place in queue from 1) or None."""
        for oid, c in self.holders.items():
            if c.uav == uav:
                return ('cross', oid)
        for oid, queue in self.queues.items():
            for k, r in enumerate(queue):
                if r.uav == uav:
                    return ('wait', oid, k + 1)
        return None

    def update(self, uav, xy, now) -> list:
        """Call with every fresh pose. Returns events: ('cleared' | 'backed out', opening id, next holder or None)."""
        events = []
        for oid, c in list(self.holders.items()):
            if c.uav != uav or c.state == 'frozen':
                continue
            o = self.openings[oid]
            beyond = o.depth / 2 + CLEAR_M
            along = self._along(oid, xy)
            if c.state in ('crossing', 'checking') and along * -c.side >= beyond:
                events.append(('cleared', oid, self.release(oid, now)))
            elif c.state == 'backing_out' and along * c.side >= beyond:
                events.append(('backed out', oid, self.release(oid, now)))
        return events

    def overdue(self, now) -> list:
        """Crossings past their deadline: each needs a Check (returned once, until check_result)."""
        out = []
        for c in self.holders.values():
            if c.state in ('crossing', 'backing_out') and now > c.deadline:
                c.state = 'checking'
                out.append(c)
        return out

    def checker_for(self, oid):
        """The first drone waiting at this opening: it is already there to look."""
        queue = self.queues.get(oid) or []
        return queue[0].uav if queue else None

    def check_result(self, oid, outcome, now) -> dict:
        """
        A Check on the holder: 'moving' keeps the lock with a new deadline; 'stuck' sends it back out the way it came
        (the lock frees when it is clear); 'down' frees the lock.
        """
        c = self.holders.get(oid)
        if c is None:
            return {'action': 'none'}
        if outcome == 'moving':
            c.state = 'crossing'
            c.deadline = self._deadline(c.expected_s, now)
            return {'action': 'continue', 'uav': c.uav}
        if outcome == 'stuck':
            o = self.openings[oid]
            back = o.depth / 2 + STANDOFF_M
            to = (o.centre[0] + c.side * o.normal[0] * back, o.centre[1] + c.side * o.normal[1] * back)
            c.state = 'backing_out'
            c.deadline = self._deadline(c.expected_s, now)
            return {'action': 'back out', 'uav': c.uav, 'to': to}
        if outcome == 'down':
            return {'action': 'released', 'uav': c.uav, 'next': self.release(oid, now)}
        raise ValueError(f'unknown check outcome {outcome!r}')

    def release(self, oid, now):
        """Free the lock; the next queued drone gets it (returned, or None)."""
        self.holders.pop(oid, None)
        if self.queues.get(oid):
            return self._grant(oid, now)
        return None

    def freeze(self, uav) -> list:
        """A holder crashed: its locks stay closed (it may be lying in the opening) until the Check."""
        out = []
        for oid, c in self.holders.items():
            if c.uav == uav:
                c.state = 'frozen'
                out.append(oid)
        return out

    def leave_queues(self, uav) -> None:
        for queue in self.queues.values():
            queue[:] = [r for r in queue if r.uav != uav]

    def cancel(self, uav, now) -> list:
        """The drone gave up its route (not crashed): leave every queue and free its locks."""
        self.leave_queues(uav)
        return [(oid, self.release(oid, now)) for oid, c in list(self.holders.items()) if c.uav == uav]


WAIT_KEEP_CLEAR_M = 1.5         # from the opening's centre
WAIT_LANE_M = 0.5               # either side of the opening: its approach lane stays clear
WAIT_APART_M = 1.5              # explore_runner.TEAM_APART_M
WAIT_SEARCH_M = 6.0


def wait_spot(layout: Layout, here, opening: Opening, avoid=(), *, max_level: int = 1):
    """
    Where a queued drone waits: the nearest (through free space) low-risk safe cell in its own space, outside the
    opening's keep-clear area and approach lane, and WAIT_APART_M from the points in `avoid` (teammates and their wait
    spots). None if there is no such cell within WAIT_SEARCH_M.
    """
    view = layout.view
    start = view.cell(here)
    if not view.inside(start):
        return None
    sid = int(layout.space[start]) or _nearest_space(layout, start)
    if not sid:
        return None
    nx, ny = opening.normal
    lane_along = opening.depth / 2 + STANDOFF_M + 0.7
    lane_side = opening.width / 2 + WAIT_LANE_M

    def ok(c, levels):
        if view.level[c] > levels:
            return False
        p = view.centre(c)
        rx, ry = p[0] - opening.centre[0], p[1] - opening.centre[1]
        if math.hypot(rx, ry) < WAIT_KEEP_CLEAR_M:
            return False
        if abs(rx * nx + ry * ny) <= lane_along and abs(-rx * ny + ry * nx) <= lane_side:
            return False
        return all(math.dist(p, a) >= WAIT_APART_M for a in avoid)

    limit = int(WAIT_SEARCH_M / view.res)
    for levels in (max_level, max(max_level, 2)):
        seen = {start}
        todo = deque([(start, 0)])
        while todo:
            c, dist = todo.popleft()
            if layout.space[c] == sid and view.safe[c] and ok(c, levels):
                return view.centre(c)
            if dist >= limit:
                continue
            for di, dj in N4:
                n = (c[0] + di, c[1] + dj)
                if n not in seen and view.inside(n) and view.free[n] and (layout.space[n] == sid or n == start):
                    seen.add(n)
                    todo.append((n, dist + 1))
    return None


def _nearest_space(layout, start, reach: int = 15) -> int:
    view = layout.view
    seen = {start}
    todo = deque([(start, 0)])
    while todo:
        c, d = todo.popleft()
        if layout.space[c]:
            return int(layout.space[c])
        if d >= reach:
            continue
        for di, dj in N4:
            n = (c[0] + di, c[1] + dj)
            if n not in seen and view.inside(n) and view.free[n]:
                seen.add(n)
                todo.append((n, d + 1))
    return 0


# ----- crash sites ----------------------------------------------------------------------------------------------

CRASH_M = 1.5                   # exploration.CRASH_M


@dataclass
class CrashZone:
    uav: str
    xy: tuple
    since: float
    radius: float = CRASH_M
    checked_at: float | None = None

    @property
    def level(self) -> int:
        """High until the Check has looked, then medium: the wreck is still there."""
        return 3 if self.checked_at is None else 2


class CrashZones:
    def __init__(self):
        self.zones: dict = {}

    def add(self, uav, xy, now) -> CrashZone:
        self.zones[uav] = CrashZone(uav, tuple(xy[:2]), now)
        return self.zones[uav]

    def checked(self, uav, now) -> None:
        if uav in self.zones:
            self.zones[uav].checked_at = now

    def level_at(self, xy) -> int:
        return max([z.level for z in self.zones.values() if math.dist(xy, z.xy) <= z.radius] or [0])

    def overlay(self, view: GridView) -> np.ndarray:
        """Risk level per cell from the crash zones (combine with the map's own levels by max)."""
        out = np.zeros(view.shape, np.uint8)
        if not self.zones:
            return out
        ii, jj = np.indices(view.shape)
        x = (ii + view.k0[0] + 0.5) * view.res
        y = (jj + view.k0[1] + 0.5) * view.res
        for z in self.zones.values():
            inside = np.hypot(x - z.xy[0], y - z.xy[1]) <= z.radius
            out[inside] = np.maximum(out[inside], z.level)
        return out


# ----- scan journal: who saw what, when -------------------------------------------------------------------------

BUCKET_S = 5.0                  # wall hits are summed per drone per this many seconds
ROLLBACK_MAX_S = 60.0           # never roll back further than this (a drone that never left its first room)
ROLLBACK_FALLBACK_S = 20.0      # no track: roll back this far


def _keys(keys) -> list:
    arr = np.asarray(keys, np.int64).reshape(-1, 2)
    return [tuple(k) for k in np.unique(arr, axis=0).tolist()] if len(arr) else []


@dataclass
class Rollback:
    uav: str
    since: float
    cells: dict                 # layer -> (n, 2) global keys only this drone marked, since `since`: clear them
    hits: tuple                 # (keys (n, 2), sum x, sum y, count): subtract from the wall-hit sums
    quarantine: np.ndarray      # (n, 2) keys of OctoMap cells that appeared since and no other drone's lidar hit

    def empty(self) -> bool:
        return not any(len(v) for v in self.cells.values()) and not len(self.hits[0]) and not len(self.quarantine)


class ScanJournal:
    """
    Per-drone record of map changes, so a downed drone's changes since it entered its space can be undone.
    Layers are free-form names: 'seen' (lidar rays), 'searched' (camera views), 'flown' (track).
    """

    def __init__(self, res: float = RES, bucket_s: float = BUCKET_S):
        self.res, self.bucket_s = res, bucket_s
        self.first: dict = {}       # layer -> {key: {uav: first time}}
        self.hits: dict = {}        # (uav, bucket) -> {key: [sum x, sum y, n]}
        self.occ_first: dict = {}   # key -> first time the merged OctoMap had it
        self.track: dict = {}       # uav -> [(t, (x, y))]

    def record_pose(self, uav, t, xy, *, every_m: float = 0.1) -> None:
        track = self.track.setdefault(uav, [])
        if not track or math.dist(track[-1][1], xy[:2]) >= every_m:
            track.append((float(t), (float(xy[0]), float(xy[1]))))

    def record_cells(self, uav, t, keys, layer: str = 'seen') -> None:
        d = self.first.setdefault(layer, {})
        for k in _keys(keys):
            who = d.get(k)
            if who is None:
                d[k] = {uav: float(t)}
            elif uav not in who:
                who[uav] = float(t)

    def record_hits(self, uav, t, xy) -> None:
        pts = np.asarray(xy, float).reshape(-1, 2)
        if not len(pts):
            return
        keys = np.floor(pts / self.res).astype(np.int64)
        uniq, inv = np.unique(keys, axis=0, return_inverse=True)
        inv = inv.ravel()
        sx = np.zeros(len(uniq))
        sy = np.zeros(len(uniq))
        n = np.zeros(len(uniq), np.int64)
        np.add.at(sx, inv, pts[:, 0])
        np.add.at(sy, inv, pts[:, 1])
        np.add.at(n, inv, 1)
        bucket = self.hits.setdefault((uav, int(t // self.bucket_s)), {})
        for k, a, b, c in zip(map(tuple, uniq.tolist()), sx, sy, n):
            e = bucket.setdefault(k, [0.0, 0.0, 0])
            e[0] += float(a)
            e[1] += float(b)
            e[2] += int(c)

    def record_occupied(self, t, keys) -> None:
        for k in _keys(keys):
            self.occ_first.setdefault(k, float(t))

    def entry_time(self, uav, t_end, space_at, *, max_s: float = ROLLBACK_MAX_S) -> float:
        """When the drone entered the space it was in at t_end (space_at(xy) -> id; 0 inside an opening)."""
        track = [p for p in self.track.get(uav, []) if p[0] <= t_end]
        if not track:
            return t_end - ROLLBACK_FALLBACK_S
        last = space_at(track[-1][1])
        since = track[-1][0]
        for t, xy in reversed(track):
            if space_at(xy) != last:
                break
            since = t
        return max(since, t_end - max_s)

    def rollback(self, uav, since, *, forget: bool = True) -> Rollback:
        """What to undo: changes only `uav` made since `since` (another drone's sighting keeps a cell)."""
        cells = {}
        for layer, d in self.first.items():
            mine = [k for k, who in d.items() if len(who) == 1 and who.get(uav, -math.inf) >= since]
            cells[layer] = np.array(mine, np.int64).reshape(-1, 2)
            if forget:
                for k in mine:
                    del d[k]
        start = int(since // self.bucket_s)      # the whole bucket holding `since`: a few extra hits come off too
        total: dict = {}
        for (u, b) in [key for key in self.hits if key[0] == uav and key[1] >= start]:
            for k, (a, c, n) in self.hits[(u, b)].items():
                e = total.setdefault(k, [0.0, 0.0, 0])
                e[0] += a
                e[1] += c
                e[2] += n
            if forget:
                del self.hits[(u, b)]
        hk = np.array(list(total), np.int64).reshape(-1, 2)
        hv = np.array(list(total.values()), float).reshape(-1, 3)
        others = set()
        for (u, _), d in self.hits.items():
            if u != uav:
                others.update(d)
        quarantine = [k for k, t in self.occ_first.items() if t >= since and not any(
            (k[0] + di, k[1] + dj) in others for di in (-1, 0, 1) for dj in (-1, 0, 1))]
        return Rollback(uav, since, cells, (hk, hv[:, 0], hv[:, 1], hv[:, 2].astype(np.int64)),
                        np.array(quarantine, np.int64).reshape(-1, 2))


# Layer name -> ExploreMap attribute. Reference only: the map's owner should add a method for this (see
# RISK_INTEGRATION.md); quarantine can't be applied from outside because set_occupied rebuilds occ every message.
LAYER_ATTR = {'seen': 'seen', 'searched': 'searched', 'flown': 'flown'}


def apply_rollback(explore_map, rb: Rollback) -> int:
    """Undo a Rollback on an exploration.ExploreMap (cells and wall hits). Returns the cells changed."""
    changed = 0
    with explore_map.lock:
        for layer, keys in rb.cells.items():
            attr = LAYER_ATTR.get(layer)
            if attr is None or not len(keys):
                continue
            idx = keys - explore_map.k0
            grid = getattr(explore_map, attr)
            ok = (idx[:, 0] >= 0) & (idx[:, 0] < grid.shape[0]) & (idx[:, 1] >= 0) & (idx[:, 1] < grid.shape[1])
            grid[idx[ok, 0], idx[ok, 1]] = False
            changed += int(ok.sum())
        keys, sx, sy, n = rb.hits
        if len(keys):
            idx = keys - explore_map.k0
            ok = (idx[:, 0] >= 0) & (idx[:, 0] < explore_map.hit_n.shape[0]) & (idx[:, 1] >= 0) & (
                idx[:, 1] < explore_map.hit_n.shape[1])
            i, j = idx[ok, 0], idx[ok, 1]
            explore_map.hit_x[i, j] -= sx[ok].astype(np.float32)
            explore_map.hit_y[i, j] -= sy[ok].astype(np.float32)
            explore_map.hit_n[i, j] = np.maximum(explore_map.hit_n[i, j] - n[ok], 0)
            low = explore_map.hit_n[i, j] == 0
            explore_map.hit_x[i[low], j[low]] = 0
            explore_map.hit_y[i[low], j[low]] = 0
        explore_map.version += 1
        explore_map._derived = None
    return changed


# ----- rooms and hallway lanes ----------------------------------------------------------------------------------


class RoomBook:
    """Which drone is working in which room: a tight room takes one drone at a time."""

    def __init__(self):
        self.claims: dict = {}      # uav -> space id

    def may_enter(self, uav, space: Space | None) -> bool:
        if space is None or space.kind == 'hallway':
            return True
        others = sum(1 for u, s in self.claims.items() if s == space.id and u != uav)
        return others < space.capacity

    def claim(self, uav, space_id) -> None:
        self.claims[uav] = space_id

    def release(self, uav) -> None:
        self.claims.pop(uav, None)


LANE_LOW_M = 0.7
LANE_HIGH_M = 1.7               # 1.0 m above the low lane. Ahmad's 3D-VFH blocks the direction bins towards a teammate
                                # (within 45 deg of level, up to 5 m): a desk check of flight_publisher.py:390-424 puts the
                                # smallest gap that never blocks level flight at ~0.9 m, so 1.0 m leaves room for height error


@dataclass
class LaneDecision:
    altitude: float | None      # None: no lane (single file, normal height)
    why: str


class HallwayLanes:
    """
    Height lanes in hallways, for explorers only. The upper lane needs a flight stack that never flies blind
    (upper_lane=True once Ahmad's stalls are fixed or the stale-command guard is on).
    """

    def __init__(self, *, enabled: bool = True, upper_lane: bool = False):
        self.enabled, self.upper_lane = enabled, upper_lane
        self.users: dict = {}       # hallway id -> {uav: altitude}

    def request(self, uav, role, hallway: Space | None, *, hanging: bool = False) -> LaneDecision:
        if not self.enabled:
            return LaneDecision(None, 'lanes off')
        if hallway is None or hallway.kind != 'hallway':
            return LaneDecision(None, 'not a hallway')
        if role != 'explorer':
            return LaneDecision(None, 'single file: lanes are for explorers')
        lanes = self.users.setdefault(hallway.id, {})
        if uav in lanes:
            return LaneDecision(lanes[uav], 'keeps its lane')
        options = [LANE_LOW_M]
        if self.upper_lane and not hanging:
            options.append(LANE_HIGH_M)
        for alt in options:
            if alt not in lanes.values():
                lanes[uav] = alt
                return LaneDecision(alt, 'low lane' if alt == LANE_LOW_M else 'high lane')
        why = 'something hangs here' if hanging else ('upper lane off' if not self.upper_lane else 'both lanes taken')
        return LaneDecision(None, f'single file: {why}')

    def leave(self, uav) -> None:
        for lanes in self.users.values():
            lanes.pop(uav, None)


# ----- the Check and the facade ---------------------------------------------------------------------------------

CHECK_OUTCOMES = ('down', 'recoverable', 'unknown')
CHECK_TRIES = 2                 # 'unknown' twice (no clear view): treat as down


@dataclass
class Incident:
    uav: str
    xy: tuple
    at: float
    held: list                  # openings it held (frozen until the Check)
    outcome: str | None = None
    tries: int = 0
    image: str | None = None


class RiskControl:
    """
    Everything above behind one object, for the mission runner to call. Every method returns what the runner must do;
    this class never commands a drone itself.
    """

    def __init__(self, *, lanes: bool = True, upper_lane: bool = False,
                 stall_allowance_s: float = STALL_ALLOWANCE_S, rollback_max_s: float = ROLLBACK_MAX_S):
        self.layout: Layout | None = None
        self.airlocks = Airlocks(stall_allowance_s=stall_allowance_s)
        self.zones = CrashZones()
        self.journal = ScanJournal()
        self.rooms = RoomBook()
        self.lanes = HallwayLanes(enabled=lanes, upper_lane=upper_lane)
        self.incidents: dict = {}
        self.rollback_max_s = rollback_max_s

    def update_map(self, view: GridView) -> Layout:
        self.layout = build_layout(view, self.layout)
        self.airlocks.set_openings(self.layout.openings)
        return self.layout

    def space(self, xy) -> Space | None:
        if self.layout is None:
            return None
        return self.layout.spaces.get(self.layout.space_at(xy))

    def on_pose(self, uav, t, xy) -> list:
        self.journal.record_pose(uav, t, xy)
        return self.airlocks.update(uav, xy, t)

    def on_crash(self, uav, xy, now) -> dict:
        """
        Crash detected. Right away: hand its work to the others (b), make the site high risk (c), take it out of
        queues, rooms and lanes. Locks it held stay closed until the Check (e), which is also asked for here.
        """
        self.zones.add(uav, xy, now)
        held = self.airlocks.freeze(uav)
        self.airlocks.leave_queues(uav)
        self.rooms.release(uav)
        self.lanes.leave(uav)
        self.incidents[uav] = Incident(uav, tuple(xy[:2]), now, held)
        checker = next((self.airlocks.checker_for(o) for o in held if self.airlocks.checker_for(o)), None)
        return {'reassign_tasks_of': uav, 'risk_zone': (tuple(xy[:2]), CRASH_M), 'locks_held': held,
                'check': {'uav': uav, 'xy': tuple(xy[:2]), 'suggested_checker': checker}}

    def on_check(self, uav, outcome, now, *, image: str | None = None) -> dict:
        """
        The Check's result (a): never relaunch in the sim. Then unlock its openings (e) and roll back its map changes
        since it entered its space (d). 'unknown' asks for another look, up to CHECK_TRIES.
        """
        if outcome not in CHECK_OUTCOMES:
            raise ValueError(f'unknown check outcome {outcome!r}')
        inc = self.incidents[uav]
        inc.tries += 1
        inc.image = image or inc.image
        if outcome == 'unknown' and inc.tries < CHECK_TRIES:
            return {'action': 'look again', 'uav': uav}
        inc.outcome = 'down' if outcome == 'unknown' else outcome
        self.zones.checked(uav, now)
        unlocked = [(oid, self.airlocks.check_result(oid, 'down', now).get('next')) for oid in inc.held]
        inc.held = []
        space_at = self.layout.space_at if self.layout is not None else (lambda xy: 0)
        since = self.journal.entry_time(uav, inc.at, space_at, max_s=self.rollback_max_s)
        rb = self.journal.rollback(uav, since)
        return {'action': 'done', 'uav': uav, 'outcome': inc.outcome, 'relaunch': False,
                'unlocked': unlocked, 'rollback': rb}

    def on_overdue_check(self, oid, outcome, now) -> dict:
        """The Check on an airlock holder that ran late: 'moving', 'stuck' or 'down'."""
        return self.airlocks.check_result(oid, outcome, now)
