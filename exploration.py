"""Explore and search a building the drones know nothing about, from what their SLAM has seen.

Nothing here reads the generated world. The map is built only from the drones' own sensing:
    occupied   OctoMap cells (the multi-drone SLAM map) in the flight band: walls, furniture tops, lamps
    seen       2D cells the lidar has seen to be empty: rays of each /map_scan scan traced at flight height
    searched   floor the cameras have looked at, from the drones' own poses, with line of sight on the map
Frontiers are seen-empty cells next to unknown space; flying to them grows the map. Search viewpoints are
places from which a camera sees the most floor not yet searched. Routes are planned only through seen-empty
cells, kept away from mapped obstacles and centred in narrow gaps (doorways), which are flown slowly and by one
drone at a time.

The grid grows with the map: no size or layout is assumed. Cells are RES metres; keys are integer cell
coordinates (floor(x / RES), floor(y / RES)) independent of the array's current origin.
"""
from __future__ import annotations

from dataclasses import dataclass
import heapq
import math
import threading

import numpy as np
from scipy import ndimage, sparse
from scipy.sparse import csgraph

RES = 0.1                      # m per cell
BAND = (0.45, 1.75)            # occupied cells in this height band block flight (gear at 1.15 m, rotors 1.45 m,
                               # furniture tops up to ~1.05 m, lamps from 1.55 m)
RAY_MAX_M = 8.0                # lidar rays longer than this are cut (sparse far returns open false gaps)
RAY_STOP_SHORT_M = 0.25        # a ray's end is the obstacle it hit
CLEAR_MIN_M = 0.3              # route only where the nearest mapped obstacle cell is this far (cell centres). The
                               # OctoMap's 0.2 m cells overstate every obstacle by up to 0.2 m, so a 1.0 m door maps as
                               # 0.6-1.0 m: with 0.36 m doorways closed behind the drones as the map filled in, cutting
                               # the map into islands (Gazebo run 050941 ended with 10 frontiers and no route home)
FLOWN_CLEAR_M = 0.2            # (sanity floor for the door centre lines below)
# The drones fly only where every mapped obstacle and unmapped space is CLEAR_SAFE_M away (X500 rotor tips reach
# 0.39 m; + 0.15 m margin; + 0.05 m from a cell centre to its face), except along a door's centre line, flown square.
# Before: routes could pass 0.3 m from a wall and goals could sit in doorways; 7 of 10 drones lost on 2026-11-25
# touched a wall or a door jamb that way (Gazebo runs 100651, 103611, 114655).
CLEAR_SAFE_M = 0.6
UNKNOWN_CLEAR_M = 0.6          # an unmapped wall is unknown, not free (run 103611: a goal 0.15 m from an unseen wall)
DOOR_FLY_WIDTH_M = (0.9, 1.5)  # a doorway (from the lidar's wall hits) this wide gets a centre line the drones may fly
DOOR_LINE_M = 0.9              # the centre line runs this far either side of the door ...
DOOR_LINE_MAX_M = 2.0          # ... and on through space the lidar saw empty straight ahead (the room beyond is often
                               # seen only as a wedge through the door: unmapped on both sides, so not yet safe)

# Risk zones, built from the drones' own map as it grows (no hazard is invented): what makes a place risky to fly.
RISK_KINDS = {1: 'doorway', 2: 'crash site', 3: 'tight space', 4: 'cluttered', 5: 'map edge', 6: 'furniture below',
              7: 'hanging object'}
RISK_LEVEL = {1: 3, 2: 3, 3: 2, 4: 2, 5: 2, 6: 1, 7: 1}          # 3 high, 2 medium, 1 low
RISK_SPEED_MPS = {3: 0.25, 2: 0.35, 1: 0.45}                       # speed cap at each level
DOORWAY_WIDTH_M = 1.3          # free passage at most this wide (between obstacles, across x or y): a doorway or gap
TIGHT_WIDTH_M = 2.2            # ... at most this wide: two drones cannot pass (2.0 m corridors)
CLUTTER_SHARE = 0.10           # furniture covering this share of the floor within 1 m: cluttered
EDGE_M = 0.8                   # unmapped space this close: walls there may not be seen yet
CRASH_M = 1.5                  # around a crashed drone (and whatever it hit)
FURNITURE_TOP_M = 1.4          # an obstacle column whose top is below this is furniture (walls reach the ceiling)
OVERHEAD_M = 1.45              # cells only above this in a column hang from above (lamps, door tops)
NEAR_FURNITURE_M = 0.6         # fly higher (RAISED_ALTITUDE_M) this close to furniture: vertical margin over its top
NEAR_HANGING_M = 0.8           # ... unless something hangs this close (the rotors would reach it)
RAISED_ALTITUDE_M = 1.3
FRONTIER_GOAL_M = 1.2          # a frontier's goal is the safe cell nearest its middle within this distance
CLEAR_GOOD_M = 0.6             # below this clearance a route is narrow (a doorway): slow, one drone at a time
PASS_CLEAR_M = 1.0             # below this two drones cannot pass each other (2.0 m corridors; X500 0.78 m across,
                               # drone_flight keeps teammates 1 m apart): single file (Gazebo run 092205: two drones
                               # met head-on in a corridor, hovered face to face for 70 s and collided)
CENTRE_WEIGHT = 3.0            # extra cost per metre for running close to obstacles (keeps routes centred)
FRONTIER_MIN_CELLS = 6         # smaller frontier fragments are noise along walls
UNKNOWN_MIN_CELLS = 60         # unknown pockets smaller than this (0.6 m^2) are lidar shadows, not unexplored space
FRONTIER_VISITED_M = 1.5       # a frontier a drone has already stood at is not offered again
CAM_NEAR_M, CAM_FAR_M = 1.3, 4.0   # floor the camera sees from 1.15 m (mount pitched 20 deg down), usable range
CAM_HALF_FOV = 0.55            # rad (the camera's 1.2 rad, less a margin at the edges)
CAM_YAWS = 16                  # viewpoint headings tried
VIEW_SPACING_M = 0.6           # viewpoint candidates on this lattice
VIEW_CLEARANCE_M = 0.6
MIN_GAIN_M2 = 0.6              # a viewpoint must show at least this much unsearched floor
VIEW_CANDIDATES = 150          # viewpoints tried per decision: the nearest ones (CPU)
MAX_LEG_M = 3.0                # legs are replanned at every waypoint with the map seen since
GHOST_M = 0.55                 # new OctoMap cells this close to a drone are the drone (X500 reach 0.39 m + a cell)
GOAL_SNAP_M = 0.5              # a goal no longer flyable is moved to the nearest flyable cell this close
DOOR_STANDOFF_M = (0.8, 0.6, 0.45)   # a doorway is flown square: from this far in front of its centre straight
                               # through to as far behind (the room mission's door legs). Gazebo run 100651: two
                               # drones crossed 1.0 m doors at an angle and 0.15-0.3 m off centre, and hit a jamb
DOOR_WIDTH_M = (0.6, 1.5)      # a narrow stretch whose two nearest wall points are this far apart is a doorway


def _run_width(occ, axis) -> np.ndarray:
    """Per cell, the number of free cells in its run along `axis` between occupied cells (huge if the run is open)."""
    a = np.moveaxis(occ, axis, -1)
    n = a.shape[-1]
    idx = np.arange(n)
    big = 10 * n
    nxt = np.minimum.accumulate(np.where(a, idx, big)[..., ::-1], axis=-1)[..., ::-1]
    prv = np.maximum.accumulate(np.where(a, idx, -big), axis=-1)
    width = (nxt - prv - 1).astype(np.int64)
    width[(nxt >= big) | (prv <= -big)] = big
    return np.moveaxis(width, -1, axis)


def keys_of(xy) -> np.ndarray:
    return np.floor(np.asarray(xy, float).reshape(-1, 2) / RES).astype(np.int64)


@dataclass
class Route:
    points: list           # [(x, y)] from the start (excluded) to the goal
    narrow: list           # per point: True if the segment leading to it is narrow (a doorway)
    length_m: float
    single: list = None    # per point: True if two drones could not pass each other on the segment leading to it


def _sector_offsets(near, far, half_fov, yaws, step_cells=1, samples=8):
    """Per heading: footprint cell offsets and, for each, the offsets of the cells on its line of sight."""
    r = int(math.ceil(far / RES))
    di, dj = np.meshgrid(np.arange(-r, r + 1, step_cells), np.arange(-r, r + 1, step_cells), indexing='ij')
    di, dj = di.ravel(), dj.ravel()
    dist = np.hypot(di, dj) * RES
    ang = np.arctan2(dj, di)
    out = []
    for k in range(yaws):
        yaw = -math.pi + 2 * math.pi * k / yaws
        rel = (ang - yaw + math.pi) % (2 * math.pi) - math.pi
        keep = (dist >= near) & (dist <= far) & (np.abs(rel) <= half_fov)
        fi, fj = di[keep], dj[keep]
        t = np.linspace(0.15, 0.92, samples)[None, :]
        li = np.round(fi[:, None] * t).astype(np.int64)
        lj = np.round(fj[:, None] * t).astype(np.int64)
        out.append((fi, fj, li, lj))
    return out


class ExploreMap:
    """The drones' shared explored map (thread-safe: SLAM callbacks feed it while the mission plans on it)."""

    def __init__(self, margin_cells: int = 40):
        self.lock = threading.RLock()
        self.margin = margin_cells
        self.k0 = np.array([0, 0], np.int64)          # key of array cell (0, 0)
        self.seen = np.zeros((1, 1), bool)
        self.occ = np.zeros((1, 1), bool)
        self.searched = np.zeros((1, 1), bool)
        self.ghost = np.zeros((1, 1), bool)     # occupied cells that were a drone (see set_occupied)
        self.flown = np.zeros((1, 1), bool)     # cells on the drones' own flight paths
        self.hit_x = np.zeros((1, 1), np.float32)   # lidar hits per cell (sum of x, y and count): where walls
        self.hit_y = np.zeros((1, 1), np.float32)   # really are, finer than the OctoMap's 0.2 m cells (doorways)
        self.hit_n = np.zeros((1, 1), np.int32)
        self.furniture = np.zeros((1, 1), bool)   # OctoMap columns that end below FURNITURE_TOP_M
        self.hanging = np.zeros((1, 1), bool)     # OctoMap columns with cells only above OVERHEAD_M
        self.incidents: list = []                 # crash sites (x, y)
        self._risk = None
        self.version = 0
        self._derived = None
        self._graph_cache = None
        self.why = ''
        self.visited_frontiers: list = []
        self.footprints = _sector_offsets(CAM_NEAR_M, CAM_FAR_M, CAM_HALF_FOV, 72)
        self.view_prints = _sector_offsets(CAM_NEAR_M, CAM_FAR_M, CAM_HALF_FOV, CAM_YAWS, step_cells=2, samples=6)

    # ----- growing the arrays -----
    def _ensure(self, keys: np.ndarray) -> None:
        if not len(keys):
            return
        lo, hi = keys.min(0), keys.max(0)
        a_lo, a_hi = self.k0, self.k0 + np.array(self.seen.shape) - 1
        if self.seen.size > 1 and (lo >= a_lo).all() and (hi <= a_hi).all():
            return
        if self.seen.size > 1:
            lo, hi = np.minimum(lo, a_lo), np.maximum(hi, a_hi)
        lo, hi = lo - self.margin, hi + self.margin
        shape = tuple((hi - lo + 1).tolist())
        names = ('seen', 'occ', 'searched', 'ghost', 'flown', 'hit_x', 'hit_y', 'hit_n', 'furniture', 'hanging')
        grown = [np.zeros(shape, getattr(self, n).dtype) for n in names]
        if self.seen.size > 1:
            o = self.k0 - lo
            for new, n in zip(grown, names):
                old = getattr(self, n)
                new[o[0]:o[0] + old.shape[0], o[1]:o[1] + old.shape[1]] = old
        for n, a in zip(names, grown):
            setattr(self, n, a)
        self.k0 = lo

    def _idx(self, keys: np.ndarray):
        rel = keys - self.k0
        return rel[:, 0], rel[:, 1]

    def cell(self, xy) -> tuple:
        k = keys_of(xy)[0] - self.k0
        return int(k[0]), int(k[1])

    def centre(self, cell) -> tuple:
        return (float((cell[0] + self.k0[0] + 0.5) * RES), float((cell[1] + self.k0[1] + 0.5) * RES))

    def inside(self, cell) -> bool:
        return 0 <= cell[0] < self.seen.shape[0] and 0 <= cell[1] < self.seen.shape[1]

    # ----- sensing -----
    def set_occupied(self, cells_xyz, cell_size: float = 0.2, drones=()) -> None:
        """
        The OctoMap's occupied cell centres (x, y, z): those in the flight band block, at their full size.

        drones: the fleet's current (x, y). Cells that first appear within GHOST_M of a drone are that drone, seen by
        a teammate's lidar, not an obstacle: Gazebo run 044440 had two doorways filled by such cells, every
        frontier beyond them unreachable, and the mission ended with 1 of 7 targets found.
        """
        every = np.asarray(cells_xyz, float).reshape(-1, 3)
        pts = every[(every[:, 2] >= BAND[0] - cell_size / 2) & (every[:, 2] <= BAND[1] + cell_size / 2)]
        half = cell_size / 2 - 1e-6

        def footprint(xy):
            if not len(xy):
                return np.empty((0, 2), np.int64)
            corners = np.concatenate([xy + [dx, dy] for dx in (-half, 0.0, half) for dy in (-half, 0.0, half)])
            return np.unique(keys_of(corners), axis=0)
        keys = footprint(pts[:, :2])
        # Columns: furniture ends below FURNITURE_TOP_M; a hanging object has cells only above OVERHEAD_M.
        if len(every):
            columns, first, inverse = np.unique(np.floor(every[:, :2] / cell_size + 1e-6).astype(np.int64), axis=0,
                                                return_index=True, return_inverse=True)
            inverse = inverse.ravel()
            lo = np.full(len(columns), np.inf)
            hi = np.full(len(columns), -np.inf)
            np.minimum.at(lo, inverse, every[:, 2])
            np.maximum.at(hi, inverse, every[:, 2])
            centres = every[first, :2]              # each column's own cell centre
            furn_xy = centres[(hi >= BAND[0] - cell_size / 2) & (hi < FURNITURE_TOP_M)].astype(float)
            hang_xy = centres[lo >= OVERHEAD_M].astype(float)
        else:
            furn_xy = hang_xy = np.empty((0, 2))
        fkeys, hkeys = footprint(furn_xy), footprint(hang_xy)
        with self.lock:
            self._ensure(np.concatenate([keys, fkeys, hkeys]))
            self.furniture[:] = False
            self.hanging[:] = False
            if len(fkeys):
                self.furniture[self._idx(fkeys)] = True
            if len(hkeys):
                self.hanging[self._idx(hkeys)] = True
            before = self.occ.copy()
            self.occ[:] = False
            if len(keys):
                self.occ[self._idx(keys)] = True
            new = self.occ & ~before
            if len(drones) and new.any():
                cells = np.argwhere(new)
                xy = (cells + self.k0 + 0.5) * RES
                near = np.zeros(len(cells), bool)
                for d in drones:
                    near |= np.hypot(xy[:, 0] - d[0], xy[:, 1] - d[1]) <= GHOST_M
                self.ghost[cells[near, 0], cells[near, 1]] = True
            self.version += 1
            self._derived = None

    def add_scan(self, origin_xy, points_xyz) -> None:
        """Mark the cells crossed by a scan's rays at flight height (map frame) as seen to be empty."""
        pts = np.asarray(points_xyz, float).reshape(-1, 3)
        pts = pts[(pts[:, 2] >= BAND[0]) & (pts[:, 2] <= BAND[1])]
        origin = np.asarray(origin_xy, float)[:2]
        if not len(pts):
            return
        ends = pts[:, :2]
        vec = ends - origin
        length = np.linalg.norm(vec, axis=1)
        keep = length > 1e-3
        ends, vec, length = ends[keep], vec[keep], length[keep]
        reach = np.minimum(length - RAY_STOP_SHORT_M, RAY_MAX_M)
        ok = reach > 0
        if not ok.any():
            return
        vec, length, reach = vec[ok], length[ok], reach[ok]
        steps = int(math.ceil(reach.max() / (RES / 2))) + 1
        t = np.linspace(0.0, 1.0, steps)[None, :, None]
        samples = origin + (vec / length[:, None] * reach[:, None])[:, None, :] * t
        keys = np.unique(keys_of(samples.reshape(-1, 2)), axis=0)
        hits = ends[ok]                # wall points (not the drone's own body, under RAY_STOP_SHORT_M)
        hit_keys = keys_of(hits)
        with self.lock:
            self._ensure(np.concatenate([keys, hit_keys]))
            self.seen[self._idx(keys)] = True
            hi, hj = self._idx(hit_keys)
            np.add.at(self.hit_x, (hi, hj), hits[:, 0].astype(np.float32))
            np.add.at(self.hit_y, (hi, hj), hits[:, 1].astype(np.float32))
            np.add.at(self.hit_n, (hi, hj), 1)
            self.version += 1
            self._derived = None

    def add_body(self, xy, radius: float = 0.3) -> None:
        """Where a drone flies is empty."""
        r = int(math.ceil(radius / RES))
        c = keys_of(xy)[0]
        keys = np.array([(c[0] + i, c[1] + j) for i in range(-r, r + 1) for j in range(-r, r + 1)
                         if (i * i + j * j) * RES * RES <= radius * radius], np.int64)
        with self.lock:
            self._ensure(keys)
            self.seen[self._idx(keys)] = True
            self.version += 1
            self._derived = None

    def add_track(self, a_xy, b_xy) -> None:
        """A drone flew from a_xy to b_xy (consecutive poses): the cells along the way are flyable whatever the map
        later says about their clearance, so a doorway a drone came through stays open behind it."""
        a, b = np.asarray(a_xy, float)[:2], np.asarray(b_xy, float)[:2]
        n = int(math.ceil(np.linalg.norm(b - a) / (RES / 2))) + 1
        if n > 40:                     # more than 2 m between poses: a jump, not a flight
            a, n = b, 1
        keys = np.unique(keys_of(a + (b - a) * np.linspace(0.0, 1.0, n)[:, None]), axis=0)
        with self.lock:
            self._ensure(keys)
            idx = self._idx(keys)
            if self.flown[idx].all() and self.seen[idx].all():
                return
            self.flown[idx] = True
            self.seen[idx] = True
            self.version += 1
            self._derived = None

    def add_view(self, xy, yaw) -> int:
        """The floor a camera at (xy, yaw) sees (to CAM_FAR_M, line of sight on the map) is searched."""
        with self.lock:
            d = self.derived()
            c = self.cell(xy)
            k = int(round((yaw + math.pi) / (2 * math.pi) * 72)) % 72
            fi, fj, li, lj = self.footprints[k]
            vis = self._visible(c, fi, fj, li, lj)
            ci, cj = c[0] + fi[vis], c[1] + fj[vis]
            free = d['free'][ci, cj]
            before = int(self.searched[ci[free], cj[free]].sum())
            self.searched[ci[free], cj[free]] = True
            return int(free.sum()) - before

    def _visible(self, c, fi, fj, li, lj):
        shape = self.occ.shape
        ci, cj = c[0] + fi, c[1] + fj
        inside = (ci >= 0) & (ci < shape[0]) & (cj >= 0) & (cj < shape[1])
        si, sj = c[0] + li, c[1] + lj
        sin = (si >= 0) & (si < shape[0]) & (sj >= 0) & (sj < shape[1])
        occ = self.derived()['occ']
        blocked = np.zeros(li.shape, bool)
        blocked[sin] = occ[si[sin], sj[sin]]
        return inside & ~blocked.any(1)

    # ----- derived layers -----
