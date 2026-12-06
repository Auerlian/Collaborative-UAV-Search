"""Explore and search a building the drones know nothing about, from what their SLAM has seen.

Nothing here reads the generated world. The map is built only from the drones' own sensing:
    occupied   OctoMap cells (the multi-drone SLAM map) in the flight band: walls, furniture tops, lamps
    seen       2D cells the lidar has seen to be empty: rays of each /map_scan scan traced at flight height
    searched   floor the cameras have looked at, from the drones' own poses, with line of sight on the map
    top        furniture tops (m above the floor) and under: the underside of raised furniture (tables), whose
               floor is a separate layer: searched_top and searched_under, seen from the camera's height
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
# Sized for the 0.6x drones Ahmad's stack flies (x500_06: rotor tips reach 0.24 m, so 0.24 + 0.15 + 0.05 = 0.45 m).
# 0.6 m (sized for the full X500) kept them out of rooms seen through a 1.0 m doorway: on the small test building
# (1 Dec, seed 303) the mission ended with the kitchen and bedroom unreachable and 0/3 targets found.
CLEAR_SAFE_M = 0.45
UNKNOWN_CLEAR_M = 0.45         # an unmapped wall is unknown, not free (run 103611: a goal 0.15 m from an unseen wall)
GAP_CLEAR_M = 0.3              # a crossing between flyable areas keeps this far from obstacle cells (~0.6 m+ opening;
                               # 0.6x X500 is 0.48 m across the rotor tips; obstacle cells are 0.2 m OctoMap voxels)
GAP_MAX_M = 1.5                # ... and is at most this long (a wall and the unsafe band either side of it)
GAP_AREA_MIN_CELLS = 20        # flyable areas smaller than this (0.2 m^2) are not joined up
DOOR_FLY_WIDTH_M = (0.75, 1.5) # a doorway (from the lidar's wall hits) this wide gets a centre line the drones may fly
                               # (was 0.9: the world's doors are 1.0 m, but the lidar measured some at 0.79-0.85 m, so
                               # the rooms behind them were never reachable; Gazebo run 2 Dec 01:25, 3 of 13 doorways,
                               # one the only way to the largest frontier. 0.6x X500: 0.48 m across the rotor tips)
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
CRASH_ROUTE_WEIGHT = 6.0       # a metre flown inside that costs this many extra: routes go round a crash site when
                               # there is a way round, and through it only when there is not (it used to set speed
                               # and height only, so routes went straight over a downed drone)
WALL_NEAR_M = 0.3              # an obstacle this close to a tall column is part of the wall (a door's jamb)
FURNITURE_TOP_M = 1.4          # an obstacle column whose top is below this is furniture (walls reach the ceiling)
FLY_UNDER_M = 1.6              # a cell this far above the local floor (its centre; its bottom 0.1 m lower) is above the
                               # drones: their top is at most 1.45 m above the floor 99% of the time at 1.15 m (base
                               # 1.29 m + 0.16 m, saved runs 3 Dec). Lamps (bottom 1.6 m) map at a median +0.05 m from
                               # the local floor; judged on the map's own height, which drifts 0.2-0.5 m from place to
                               # place, lamps whose cells dipped under OVERHEAD_M became walls. Hanging objects from
                               # this height are risk zones ('hanging object'), not obstacles; lower ones still block.
STACK_GAP_M = 0.45             # cells in a column this close (one missing 0.2 m cell) are one object
HANG_TOP_M = 2.0               # cells only above this (from the local floor) are the ceiling, not something hanging
FLOOR_BELOW_M = 0.35           # OctoMap cells below this are the floor: the local floor height comes from them
OVERHEAD_M = 1.45              # cells only above this in a column hang from above (lamps, door tops)
LINTEL_SPAN_M = 0.5            # a hanging strip whose ends touch full-height wall this far apart is a door's lintel: the
                               # drones fly under it. The SLAM map's heights drift by up to ~0.4 m from place to place, so
                               # a 2.1 m lintel can map at 1.7 m, inside BAND (seed 44376, 2 Dec 10:48: the bedroom 4
                               # door was sealed by its lintel, the room behind it never reached)
NEAR_FURNITURE_M = 0.6         # fly higher (RAISED_ALTITUDE_M) this close to furniture: vertical margin over its top
NEAR_HANGING_M = 0.8           # ... unless something hangs this close (the rotors would reach it)
RAISED_ALTITUDE_M = 1.3
# Flying over low furniture (beds, sofas, low tables) instead of treating it as a wall to squeeze round. Measured
# (saved Gazebo runs, 3 Dec; simulator truth used only to measure): commanded 1.15 m, the drones' base flew at
# 0.88 m or more 99% of the time (median 1.06 m), so at RAISED_ALTITUDE_M (1.3 m) at 1.03 m or more. The OctoMap
# often misses a furniture top (mapped up to 1 m low) when the lidar never saw it, so a top below OVERFLY_TOP_M is
# not enough: a cell is flown over only if a lidar ray crossed it empty at OVERFLY_SEEN_M, low enough that a top
# above it would have stopped the ray. It was (0.9, 1.2), where the drone's base would be: in Gazebo (seed 111,
# 4 Dec 18:17) 110 cells were then marked to fly over furniture whose true top was 0.94 m (up to 1.02 m), mapped low.
OVERFLY_TOP_M = 0.6            # a standing column whose top (in the band) is at most this is low enough to fly over
OVERFLY_SEEN_M = (0.7, 0.85)   # ... if rays crossed the cell empty at these heights (so its top is below them)
OVERFLY_HANG_M = 1.4           # no lamp (anything hanging) this close: at 1.3 m the drones' top reaches ~1.6 m, and a
                               # raised leg reaches NEAR_FURNITURE_M past the furniture (legs are split there)
LAMP_CLEAR_M = 0.7             # no route, hover or goal this close to a lamp's mapped cells (rotor tips 0.24 m + 0.4 m for
                               # SLAM drift + 0.05 m cell face). A ceiling lamp's bottom is 1.55 m, the drones' top 1.45 m
                               # at 1.15 m and ~1.6 m raised: flying under or beside one is not safe (seed 111, 5
                               # drones, 5 Dec: drone4 crashed 0.5 m from a lamp's edge; that lamp was never mapped)
LAMP_MAX_M = 1.2               # ... a lamp: something hanging no more than this across (a chandelier is 0.8 m); a larger
                               # hanging patch is the ceiling mapped low by SLAM drift, not kept out of
PASS_BAND_M = (1.0, 1.4)       # a lidar ray crossing a cell at these heights (the drones' own) is evidence against a wall
WALL_EVIDENCE_MAX = 30         # per cell: +2 for each scan with a ray ending there, -1 for each with a ray through
GHOST_EVIDENCE = -6            # a wall cell at or below this is a ghost: rays at the drones' height go straight through
                               # (a wall recorded while SLAM's pose was off, seed 111, 5 Dec). Not drawn; still blocks
FEATURE_MIN_M2 = 0.1           # furniture pieces smaller than this (specks of 1-10 cells) are not drawn: they still block
WALL_SPECK_CELLS = 6           # wall fragments smaller than this are not drawn either (saved runs, 5 Dec: 23 of 45
                               # obstacle pieces were under 10 cells)
RAISED_UNDER_M = 0.5           # furniture whose lowest mapped cell's underside is at least this high stands on legs
                               # (tables: ~0.6 m in the OctoMap); its floor is the 'under' layer. Beds and sofas map
                               # down to 0.2-0.4 m (their sides) and are solid.
OVERFLY_ROUTE_WEIGHT = 1.0    # extra cost per metre flown over furniture: worth it only to save a detour or a squeeze
FRONTIER_GOAL_M = 1.2          # a frontier's goal is the safe cell nearest its middle within this distance
CLEAR_GOOD_M = 0.45            # below this clearance a route is narrow (a doorway): slow, one drone at a time
PASS_CLEAR_M = 1.0             # below this two drones cannot pass each other (2.0 m corridors; X500 0.78 m across,
                               # drone_flight keeps teammates 1 m apart): single file (Gazebo run 092205: two drones
                               # met head-on in a corridor, hovered face to face for 70 s and collided)
CENTRE_WEIGHT = 3.0            # extra cost per metre for running close to obstacles (keeps routes centred)
FRONTIER_MIN_CELLS = 6         # smaller frontier fragments are noise along walls
UNKNOWN_MIN_CELLS = 60         # unknown pockets smaller than this (0.6 m^2) are lidar shadows, not unexplored space
FRONTIER_VISITED_M = 1.5       # a frontier a drone has already stood at is not offered again
CAM_NEAR_M, CAM_FAR_M = 1.3, 4.0   # floor the camera sees from 1.15 m (mount pitched 20 deg down), usable range
CAM_HALF_FOV = 0.55            # rad (the camera's 1.2 rad, less a margin at the edges)
SEARCH_HEIGHT_M = 1.15         # the camera height CAM_NEAR_M/CAM_FAR_M hold for (room_mission.SEARCH_ALTITUDE_M)
CAM_DEPRESSION = (math.atan2(SEARCH_HEIGHT_M, CAM_FAR_M), math.atan2(SEARCH_HEIGHT_M, CAM_NEAR_M))  # rad below level
SIGHT_TOL_M = 0.1              # a sight line must pass this far over a top (or under an underside): OctoMap cells
SIGHT_SAMPLES = 24             # points tested along a sight line to a furniture top or under a table
CAM_YAWS = 16                  # viewpoint headings tried
VIEW_SPACING_M = 0.6           # viewpoint candidates on this lattice
VIEW_CLEARANCE_M = 0.45
PATCH_MIN_M2 = 0.5             # unsearched floor smaller than this cannot hide a target (a 0.4 m chameleon) ...
PATCH_MIN_WIDTH_M = 0.4        # ... nor a strip thinner than this (along walls, round furniture): not searched for
UNSEEN_DEPTH_M = 3.0           # a frontier's value: the unknown floor within this distance behind it
UNSEEN_MAX_M2 = 40.0           # (capped: a big unknown area is still one room's worth at a time)
MIN_GAIN_M2 = 0.6              # a viewpoint must show at least this much unsearched floor
VIEW_CANDIDATES = 150          # viewpoints tried per decision: the nearest ones (CPU)
MAX_LEG_M = 3.0                # legs are replanned at every waypoint with the map seen since ...
OPEN_LEG_M = 5.0               # ... and may be this long where the whole leg keeps OPEN_CLEAR_M from obstacles:
OPEN_CLEAR_M = 1.0             # drone_flight stops at every goal and only reaches ~1.8 m/s on goals 5 m+ away
GHOST_M = 0.4                  # new OctoMap cells this close to a drone are the drone (0.6x reach 0.24 m + a cell)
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


def _stacks(inverse, rel, use, n) -> tuple:
    """
    Per OctoMap column (inverse: each cell's column; rel: its height above the local floor; use: the cells counted):
    the lowest counted cell, and the top of the stack rising from it without a gap over STACK_GAP_M. -inf/inf where
    none.
    """
    lo = np.full(n, np.inf)
    hi = np.full(n, -np.inf)
    idx = np.flatnonzero(use)
    if not len(idx):
        return lo, hi
    order = idx[np.lexsort((rel[idx], inverse[idx]))]
    col, z = inverse[order], rel[order]
    start = np.ones(len(order), bool)
    start[1:] = (col[1:] != col[:-1]) | (z[1:] - z[:-1] > STACK_GAP_M)
    seg = np.cumsum(start)
    first = np.ones(len(order), bool)
    first[1:] = col[1:] != col[:-1]
    first_seg = np.zeros(n, np.int64)
    first_seg[col[first]] = seg[first]
    lo[col[first]] = z[first]
    in_first = seg == first_seg[col]
    np.maximum.at(hi, col[in_first], z[in_first])
    return lo, hi


def _local_floor(columns, z, inverse, cell_size, radius_m: float = 1.0) -> np.ndarray:
    """
    The floor's height under each OctoMap column: the lowest cell below FLOOR_BELOW_M of the columns within radius_m
    (their 20th percentile, so the floor beside a bed wins over the bed's own bottom cells), from the nearest columns
    where none was seen; 0 where the floor was never seen.
    """
    floor_z = np.full(len(columns), np.inf)
    np.minimum.at(floor_z, inverse, np.where(z < FLOOR_BELOW_M, z, np.inf))
    if not np.isfinite(floor_z).any():
        return np.zeros(len(columns))
    lo = columns.min(0)
    shape = tuple(columns.max(0) - lo + 1)
    grid = np.full(shape, np.nan)
    ci, cj = (columns - lo).T
    grid[ci, cj] = np.where(np.isfinite(floor_z), floor_z, np.nan)
    have = ~np.isnan(grid)
    near = ndimage.distance_transform_edt(~have, return_distances=False, return_indices=True)
    grid = grid[tuple(near)]
    size = 2 * int(round(radius_m / cell_size)) + 1
    grid = ndimage.percentile_filter(grid, 20, size=size, mode='nearest')
    return np.clip(grid[ci, cj], -0.6, 0.4)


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
        self.view_headings = np.zeros((1, 1), np.uint8)  # geometric headings with a fresh camera frame
        self.ghost = np.zeros((1, 1), bool)     # occupied cells that were a drone (see set_occupied)
        self.flown = np.zeros((1, 1), bool)     # cells on the drones' own flight paths
        self.hit_x = np.zeros((1, 1), np.float32)   # lidar hits per cell (sum of x, y and count): where walls
        self.hit_y = np.zeros((1, 1), np.float32)   # really are, finer than the OctoMap's 0.2 m cells (doorways)
        self.hit_n = np.zeros((1, 1), np.int32)
        self.furniture = np.zeros((1, 1), bool)   # OctoMap columns that end below FURNITURE_TOP_M
        self.hanging = np.zeros((1, 1), bool)     # OctoMap columns with cells only above OVERHEAD_M
        self.tall = np.zeros((1, 1), bool)        # standing columns reaching FURNITURE_TOP_M: walls, wardrobes
        self.low = np.zeros((1, 1), bool)         # standing columns no higher than OVERFLY_TOP_M: beds, sofas
        self.overhead = np.zeros((1, 1), bool)    # hanging from FLY_UNDER_M up (lamps): see derived
        self.seen_high = np.zeros((1, 1), bool)   # cells a lidar ray crossed empty at OVERFLY_SEEN_M
        self.lamp_seen = np.zeros((1, 1), bool)   # cells ever mapped as a lamp: the OctoMap loses and regains them
        self.top = np.zeros((1, 1), np.float32)   # furniture: its top, m above the local floor (0: none)
        self.under = np.zeros((1, 1), np.float32) # raised furniture (tables): its underside, m above the floor (0: none)
        self.searched_top = np.zeros((1, 1), bool)    # furniture tops the cameras have seen from above
        self.searched_under = np.zeros((1, 1), bool)  # floor under raised furniture the cameras have seen
        self.wall_evidence = np.zeros((1, 1), np.int16)  # lidar for (+) and against (-) a wall here (PASS_BAND_M)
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
        names = ('seen', 'occ', 'searched', 'view_headings', 'ghost', 'flown', 'hit_x', 'hit_y', 'hit_n', 'furniture', 'hanging', 'tall', 'low',
                 'seen_high', 'overhead', 'top', 'under', 'searched_top', 'searched_under', 'wall_evidence', 'lamp_seen')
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
        half = cell_size / 2 - 1e-6

        def footprint(xy):
            if not len(xy):
                return np.empty((0, 2), np.int64)
            corners = np.concatenate([xy + [dx, dy] for dx in (-half, 0.0, half) for dy in (-half, 0.0, half)])
            return np.unique(keys_of(corners), axis=0)
        # Columns: furniture ends below FURNITURE_TOP_M; a hanging object has cells only above OVERHEAD_M.
        if len(every):
            columns, first, inverse = np.unique(np.floor(every[:, :2] / cell_size + 1e-6).astype(np.int64), axis=0,
                                                return_index=True, return_inverse=True)
            inverse = inverse.ravel()
            # Heights from the local floor, not the map's own height (it drifts with SLAM from place to place).
            rel = every[:, 2] - _local_floor(columns, every[:, 2], inverse, cell_size)[inverse]
            # In the band: from BAND's bottom (furniture) up to FLY_UNDER_M above the local floor (what the drones
            # would hit). Above that: lamps, door tops, the ceiling.
            in_band = (every[:, 2] >= BAND[0] - cell_size / 2) & (rel < FLY_UNDER_M)
            # lo: the column's lowest cell from the band's bottom up (the floor under a lamp or a lintel is no part
            # of it: with the floor counted no column was ever hanging, and door tops closed doorways). hi: the top
            # of the stack standing on it (cells no more than STACK_GAP_M apart), below the ceiling. With the
            # ceiling counted no column was ever furniture (24% of true furniture columns were, 69% are, saved runs
            # 3 Dec); cut at FLY_UNDER_M a wall reaching it by one cell was furniture and its doorway refused
            # (seed 111, 4 Dec 19:14); with a lamp counted the table under it was a wall.
            lo, hi = _stacks(inverse, rel, (every[:, 2] >= BAND[0] - cell_size / 2) & (rel < HANG_TOP_M),
                             len(columns))
            centres = every[first, :2]              # each column's own cell centre
            standing = np.isfinite(hi) & (lo < OVERHEAD_M)
            furn_xy = centres[standing & (hi < FURNITURE_TOP_M)].astype(float)
            tall_xy = centres[standing & (hi >= FURNITURE_TOP_M)].astype(float)          # walls, wardrobes
            low_xy = centres[standing & (hi <= OVERFLY_TOP_M)].astype(float)             # beds, sofas
            hang_xy = centres[(lo >= OVERHEAD_M) & (lo < HANG_TOP_M)].astype(float)    # lamps, door tops, shelves
            hanging_pt = lo[inverse] >= OVERHEAD_M
            keys = footprint(every[in_band & ~hanging_pt, :2])       # standing: walls, furniture, people
            hang_keys = footprint(every[in_band & hanging_pt, :2])   # hanging into the band: lamps, door tops
            # Furniture surfaces: the top (rel is a cell's top face above the floor) and the underside of its lowest
            # cell above the floor, from all its cells (the band cuts off a bed's sides, not a table's empty legroom).
            lowest = np.full(len(columns), np.inf)
            up = rel > cell_size / 2
            np.minimum.at(lowest, inverse[up], rel[up])
            furn = standing & (hi < FURNITURE_TOP_M)
            surf_xy, surf_top, surf_under = centres[furn].astype(float), hi[furn], lowest[furn] - cell_size
        else:
            furn_xy = hang_xy = tall_xy = low_xy = surf_xy = np.empty((0, 2))
            surf_top = surf_under = np.empty(0)
            keys = hang_keys = np.empty((0, 2), np.int64)
        fkeys, hkeys, tkeys = footprint(furn_xy), footprint(hang_xy), footprint(tall_xy)
        lkeys = footprint(low_xy)
        with self.lock:
            self._ensure(np.concatenate([keys, hang_keys, fkeys, hkeys, tkeys, lkeys]))
            self.low[:] = False
            if len(lkeys):
                self.low[self._idx(lkeys)] = True
            self.furniture[:] = False
            self.hanging[:] = False
            self.tall[:] = False
            if len(fkeys):
                self.furniture[self._idx(fkeys)] = True
            if len(tkeys):
                self.tall[self._idx(tkeys)] = True
            if len(hkeys):
                self.hanging[self._idx(hkeys)] = True
            self._set_surfaces(surf_xy, surf_top, surf_under, half)
            before = self.occ.copy()
            self.occ[:] = False
            if len(keys):
                self.occ[self._idx(keys)] = True
            if len(hang_keys):
                hang = np.zeros_like(self.occ)
                hang[self._idx(hang_keys)] = True
                self.occ |= hang & ~self._lintels(hang & ~self.occ, self.occ)
            # Above the drones (from FLY_UNDER_M): lamps, door tops, walls seen only high up. Not walls, but only
            # where the lidar has seen the space under them empty low down (derived); door tops never block.
            self.overhead[:] = False
            if len(hkeys):
                high = np.zeros_like(self.occ)
                high[self._idx(hkeys)] = True
                high &= ~self.occ
                self.overhead[:] = high & ~self._lintels(high, self.occ)
            self.lamp_seen |= self._furniture_and_lamp_cells()[1]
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

    @staticmethod
    def _lintels(hang: np.ndarray, standing: np.ndarray) -> np.ndarray:
        """
        The hanging cells (only above OVERHEAD_M in their column) that are a door's lintel: a strip whose ends touch
        full-height obstacles (the jambs) at least LINTEL_SPAN_M apart. The drones fly under these; a lamp hanging in
        the open, or against one wall, still blocks.
        """
        out = np.zeros_like(hang)
        if not hang.any() or not standing.any():
            return out
        ring = np.ones((3, 3), bool)
        labels, n = ndimage.label(hang, structure=ring)
        for k, box in enumerate(ndimage.find_objects(labels), start=1):
            lo = [max(0, s.start - 2) for s in box]
            win = (slice(lo[0], box[0].stop + 2), slice(lo[1], box[1].stop + 2))
            part = labels[win] == k
            # Where it meets standing obstacles: a lintel meets the two jambs, apart; a lamp against a wall, one place.
            contact, m = ndimage.label(ndimage.binary_dilation(part, structure=ring) & standing[win], structure=ring)
            if m < 2:
                continue
            ends = np.array(ndimage.center_of_mass(contact, contact, range(1, m + 1)))
            span = max(math.dist(p, q) for p in ends for q in ends) * RES
            if span >= LINTEL_SPAN_M:
                out[win] |= part
        return out

    def overflown(self) -> np.ndarray:
        """
        Cells of low furniture the drones may fly over at RAISED_ALTITUDE_M: no higher than OVERFLY_TOP_M, crossed
        empty by lidar rays where the drone's base would be (OVERFLY_SEEN_M), not part of a tall column and not near
        anything hanging. Not obstacles for routes; a leg across them is flown raised (risk_along).
        """
        if not (self.low.any() and self.seen_high.any()):
            return np.zeros_like(self.occ)
        over = self.low & self.seen_high & ~self.tall & ~self.hanging
        if self.hanging.any():
            over &= ndimage.distance_transform_edt(~self.hanging) * RES > OVERFLY_HANG_M
        return over

    def add_scan(self, origin_xy, points_xyz) -> None:
        """Mark the cells crossed by a scan's rays at flight height (map frame) as seen to be empty."""
        pts = np.asarray(points_xyz, float).reshape(-1, 3)
        pts = pts[(pts[:, 2] >= BAND[0]) & (pts[:, 2] <= BAND[1])]
        origin3 = np.asarray(origin_xy, float).ravel()
        origin = origin3[:2]
        oz = float(origin3[2]) if len(origin3) >= 3 else None     # the lidar's height: rays' heights along the way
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
        high_keys = np.empty((0, 2), np.int64)
        pass_keys = np.empty((0, 2), np.int64)
        if oz is not None:
            z = oz + (pts[keep][ok, 2] - oz)[:, None] * (reach / length)[:, None] * t[..., 0]
            at = (z >= OVERFLY_SEEN_M[0]) & (z <= OVERFLY_SEEN_M[1])
            if at.any():
                high_keys = np.unique(keys_of(samples[at]), axis=0)
            through = (z >= PASS_BAND_M[0]) & (z <= PASS_BAND_M[1])
            if through.any():
                pass_keys = np.unique(keys_of(samples[through]), axis=0)
        hits = ends[ok]                # wall points (not the drone's own body, under RAY_STOP_SHORT_M)
        hit_keys = keys_of(hits)
        with self.lock:
            self._ensure(np.concatenate([keys, hit_keys]))
            self.seen[self._idx(keys)] = True
            if len(high_keys):
                self.seen_high[self._idx(high_keys)] = True
            hi, hj = self._idx(hit_keys)
            np.add.at(self.hit_x, (hi, hj), hits[:, 0].astype(np.float32))
            np.add.at(self.hit_y, (hi, hj), hits[:, 1].astype(np.float32))
            np.add.at(self.hit_n, (hi, hj), 1)
            ev = self.wall_evidence
            if len(pass_keys):
                pi, pj = self._idx(pass_keys)
                ev[pi, pj] = np.maximum(ev[pi, pj] - 1, -WALL_EVIDENCE_MAX)
            uh = np.unique(hit_keys, axis=0)
            ui, uj = self._idx(uh)
            ev[ui, uj] = np.minimum(ev[ui, uj] + 2, WALL_EVIDENCE_MAX)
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

    def _set_surfaces(self, xy, top, under, half) -> None:
        """Per 2D cell: the highest furniture top over it, and the lowest underside if all of it is raised."""
        self.top[:] = 0.0
        self.under[:] = 0.0
        if not len(xy):
            return
        offs = np.array([(dx, dy) for dx in (-half, 0.0, half) for dy in (-half, 0.0, half)])
        i, j = self._idx(keys_of((xy[:, None, :] + offs[None]).reshape(-1, 2)))
        np.maximum.at(self.top, (i, j), np.repeat(top, len(offs)).astype(np.float32))
        low = np.full(self.top.shape, np.inf)
        np.minimum.at(low, (i, j), np.repeat(under, len(offs)))
        raised = np.isfinite(low) & (low >= RAISED_UNDER_M)
        self.under[raised] = low[raised]

    def _surface_view(self, c, cam_z, yaw=None) -> tuple:
        """
        Furniture tops and floor under raised furniture that a camera at cell c, cam_z m above the floor, sees: facing
        yaw (within CAM_HALF_FOV), or all round when yaw is None. Returns (i, j, bearing, is_top) of the cells seen.
        A surface is in view when the camera looks down at it at an angle in CAM_DEPRESSION (the floor's 1.3-4.0 m
        at 1.15 m) and its sight line clears every column on the way: walls and obstacles of unknown height block it,
        furniture where the line passes between its underside (the floor, unless raised) and its top.
        """
        none = (np.empty(0, np.int64), np.empty(0, np.int64), np.empty(0), np.empty(0, bool))
        if not self.inside(c):
            return none
        r = int(math.ceil(CAM_FAR_M / RES))
        i0, j0 = max(0, c[0] - r), max(0, c[1] - r)
        i1, j1 = min(self.top.shape[0], c[0] + r + 1), min(self.top.shape[1], c[1] + r + 1)
        top, under = self.top[i0:i1, j0:j1], self.under[i0:i1, j0:j1]
        ti, tj = np.nonzero(top > 0)
        ui, uj = np.nonzero(under > 0)
        if not len(ti) and not len(ui):
            return none
        gi = np.concatenate([ti, ui]) + i0
        gj = np.concatenate([tj, uj]) + j0
        h = np.concatenate([top[ti, tj], np.zeros(len(ui), np.float32)]).astype(float)
        is_top = np.concatenate([np.ones(len(ti), bool), np.zeros(len(ui), bool)])
        dist = np.hypot(gi - c[0], gj - c[1]) * RES
        bearing = np.arctan2(gj - c[1], gi - c[0])
        drop = cam_z - h
        near, far = drop / math.tan(CAM_DEPRESSION[1]), np.minimum(drop / math.tan(CAM_DEPRESSION[0]), CAM_FAR_M)
        ok = (drop > SIGHT_TOL_M) & (dist >= near) & (dist <= far)
        if yaw is not None:
            ok &= np.abs((bearing - yaw + math.pi) % (2 * math.pi) - math.pi) <= CAM_HALF_FOV
        gi, gj, h, is_top, bearing, drop = gi[ok], gj[ok], h[ok], is_top[ok], bearing[ok], drop[ok]
        if not len(gi):
            return none
        t = np.linspace(0.1, 0.97, SIGHT_SAMPLES)[None, :]
        si = np.rint(c[0] + (gi[:, None] - c[0]) * t).astype(np.int64)
        sj = np.rint(c[1] + (gj[:, None] - c[1]) * t).astype(np.int64)
        ray = cam_z - drop[:, None] * t                          # the sight line's height at each point
        s_top, s_under = self.top[si, sj], self.under[si, sj]
        present = (self.occ[si, sj] & ~self.ghost[si, sj]) | (s_top > 0)
        solid = self.tall[si, sj] | self.hanging[si, sj] | (s_top <= 0)
        blocked = present & (solid | ((ray < s_top - SIGHT_TOL_M) & (ray > s_under - SIGHT_TOL_M)))
        seen = ~blocked.any(1)
        return gi[seen], gj[seen], bearing[seen], is_top[seen]

    def _mark_surfaces(self, c, cam_z, yaw) -> None:
        si, sj, _, is_top = self._surface_view(c, cam_z, yaw)
        self.searched_top[si[is_top], sj[is_top]] = True
        self.searched_under[si[~is_top], sj[~is_top]] = True

    def add_view(self, xy, yaw, *, record_heading=False, mark_searched=True, cam_z=SEARCH_HEIGHT_M) -> int:
        """Update estimated visible floor (and furniture tops and floor under tables, seen from cam_z m) and,
        optionally, detector-frame heading evidence."""
        with self.lock:
            d = self.derived()
            c = self.cell(xy)
            if mark_searched:
                self._mark_surfaces(c, cam_z, yaw)
            k = int(round((yaw + math.pi) / (2 * math.pi) * 72)) % 72
            fi, fj, li, lj = self.footprints[k]
            vis = self._visible(c, fi, fj, li, lj, cam_z)
            ci, cj = c[0] + fi[vis], c[1] + fj[vis]
            free = d['free'][ci, cj]
            before = int(self.searched[ci[free], cj[free]].sum())
            if mark_searched:
                self.searched[ci[free], cj[free]] = True
            if record_heading:
                heading = int(round((yaw + math.pi) / (2 * math.pi) * 8)) % 8
                self.view_headings[ci[free], cj[free]] |= np.uint8(1 << heading)
            return int(free.sum()) - before if mark_searched else 0

    def mark_view(self, xy, yaw) -> int:
        """A search viewpoint was flown and looked from: its planned floor (best_view's footprint) is searched.
        add_view marks what the camera saw from the drone's measured heading, with a finer sight-line test; floor the
        planner counted but that test missed kept the same viewpoint best, and it was handed out again and again
        (Gazebo run 1 Dec 16:19: one drone given the same 3.5 m^2 view four times in 20 s)."""
        with self.lock:
            c = self.cell(xy)
            if not self.inside(c):
                return 0
            d = self.derived()
            self._mark_surfaces(c, SEARCH_HEIGHT_M, yaw)
            before = int(self.searched.sum())
            for prints, n in ((self.view_prints, CAM_YAWS), (self.footprints, 72)):
                k = int(round((yaw + math.pi) / (2 * math.pi) * n)) % n
                fi, fj, li, lj = prints[k]
                vis = self._visible(c, fi, fj, li, lj)
                ci, cj = c[0] + fi[vis], c[1] + fj[vis]
                free = d['free'][ci, cj]
                self.searched[ci[free], cj[free]] = True
            return int(self.searched.sum()) - before

    def _visible(self, c, fi, fj, li, lj, cam_z=SEARCH_HEIGHT_M):
        """
        Which floor cells of a footprint a camera at cell c, cam_z m up, has a line of sight to: the line falls from
        cam_z to the floor, and an obstacle blocks it only where the line is within its span (derived span_lo to
        span_hi, less SIGHT_TOL_M): over a bed and under a table's top it passes.
        """
        shape = self.occ.shape
        ci, cj = c[0] + fi, c[1] + fj
        inside = (ci >= 0) & (ci < shape[0]) & (cj >= 0) & (cj < shape[1])
        si, sj = c[0] + li, c[1] + lj
        sin = (si >= 0) & (si < shape[0]) & (sj >= 0) & (sj < shape[1])
        d = self.derived()
        t = np.linspace(0.15, 0.92, li.shape[1])                   # as _sector_offsets placed the samples
        ray = np.broadcast_to(cam_z * (1.0 - t), li.shape)
        blocked = np.zeros(li.shape, bool)
        lo, hi = d['span_lo'][si[sin], sj[sin]], d['span_hi'][si[sin], sj[sin]]
        r = ray[sin]
        blocked[sin] = (r < hi - SIGHT_TOL_M) & (r > lo - SIGHT_TOL_M)
        return inside & ~blocked.any(1)

    # ----- derived layers -----
    def derived(self) -> dict:
        """free, clearance (m), unknown and frontier layers for the current map (cached per map version)."""
        if self._derived is not None:
            return self._derived
        over = self.overflown()
        occ = self.occ & ~self.ghost & ~over
        # Under a lamp the drones fly only where rays crossed empty low down (OVERFLY_SEEN_M): a third of the lamps
        # in the generated worlds hang over a table or a bed, whose top the lidar often never maps; the lamp's own
        # cells used to block such a table by chance (saved runs, 4 Dec).
        occ |= self.overhead & ~self.seen_high
        # Lidar rays fan out: at a few metres there are unseen slivers (1-2 cells) between neighbouring rays. Seen space
        # with such gaps closed, so they are neither unmapped space (which keeps drones CLEAR_SAFE_M away) nor holes.
        seen = self.seen | ndimage.binary_closing(self.seen, structure=np.ones((3, 3), bool))
        free = seen & ~occ
        clearance = ndimage.distance_transform_edt(~occ) * RES if occ.any() else np.full(occ.shape, 99.0)
        unknown = ~seen & ~occ
        labels, n = ndimage.label(unknown)
        if n:
            sizes = ndimage.sum(unknown, labels, index=np.arange(1, n + 1))
            big = np.zeros(n + 1, bool)
            big[1:] = sizes >= UNKNOWN_MIN_CELLS
            open_unknown = big[labels]
        else:
            open_unknown = unknown
        near_unknown = ndimage.binary_dilation(open_unknown, structure=np.ones((3, 3), bool))
        frontier = free & near_unknown & (clearance >= CLEAR_MIN_M)
        unknown_clear = ndimage.distance_transform_edt(~open_unknown) * RES if open_unknown.any() else np.full(occ.shape, 99.0)
        # What each obstacle blocks of a sight line to the floor (_visible): the heights between span_lo and span_hi.
        # Walls, lamps and obstacles of unknown height block it at every height; furniture from the floor (or, raised,
        # from its underside) to its top, so the floor beyond a bed or past a table's legs can be seen.
        solid = occ & ((self.top <= 0) | self.tall | self.hanging)
        span_lo = np.where(occ & ~solid & (self.under > 0), self.under, -np.inf).astype(np.float32)
        span_hi = np.where(solid, np.inf, np.where(occ, self.top, -np.inf)).astype(np.float32)
        self._derived = {'free': free, 'clearance': clearance, 'frontier': frontier, 'unknown': unknown, 'occ': occ,
                         'lamp_keepout': self._lamp_keepout(),
                         'unknown_clear': unknown_clear, 'over': over, 'span_lo': span_lo, 'span_hi': span_hi}
        return self._derived

    def frontiers(self) -> list:
        """Frontier clusters: [{'id', 'xy' (a reachable-side cell near its middle), 'cells', 'centroid'}]."""
        with self.lock:
            d = self.derived()
            labels, n = ndimage.label(d['frontier'], structure=np.ones((3, 3), bool))
            ok = self.safe(d)              # a goal is somewhere a drone may hover: never in a doorway
            reach = int(round(FRONTIER_GOAL_M / RES))
            out = []
            for k in range(1, n + 1):
                cells = np.argwhere(labels == k)
                if len(cells) < FRONTIER_MIN_CELLS:
                    continue
                centroid = cells.mean(0)
                # The goal: a flyable cell (UNKNOWN_CLEAR_M back from the unmapped edge) near the cluster's middle.
                lo = np.maximum(cells.min(0) - reach, 0)
                hi = np.minimum(cells.max(0) + reach + 1, ok.shape)
                near = ok[lo[0]:hi[0], lo[1]:hi[1]] & ndimage.binary_dilation(
                    labels[lo[0]:hi[0], lo[1]:hi[1]] == k, iterations=reach)
                options = np.argwhere(near) + lo
                if not len(options):
                    continue
                pick = options[np.argmin(np.hypot(*(options - centroid).T))]
                xy = self.centre(tuple(pick))
                if any(math.dist(xy, v) < FRONTIER_VISITED_M for v in self.visited_frontiers):
                    continue
                out.append({'id': f'f{int(round(xy[0] * 10))}_{int(round(xy[1] * 10))}', 'xy': xy, 'cells': int(len(cells)),
                            'centroid': self.centre(tuple(np.round(centroid).astype(int)))})
            return out

    def surface_heights(self, xy):
        """For points (N x 2): the furniture top (m above the floor) and raised furniture's underside under each,
        0 where there is none, and whether an obstacle without a top (a wall, a tall bookshelf) stands there
        (target_map.TargetMap.surface_point)."""
        pts = np.asarray(xy, float).reshape(-1, 2)
        with self.lock:
            occ = self.derived()['occ']
            k = keys_of(pts) - self.k0
            ok = (k[:, 0] >= 0) & (k[:, 0] < self.top.shape[0]) & (k[:, 1] >= 0) & (k[:, 1] < self.top.shape[1])
            top, under, solid = np.zeros(len(pts)), np.zeros(len(pts)), np.zeros(len(pts), bool)
            top[ok] = self.top[k[ok, 0], k[ok, 1]]
            under[ok] = self.under[k[ok, 0], k[ok, 1]]
            solid[ok] = occ[k[ok, 0], k[ok, 1]] & (self.top[k[ok, 0], k[ok, 1]] <= 0)
            return top, under, solid

    def on_furniture(self, xy) -> bool:
        """True if xy is on a mapped furniture top (a target there stands on it, not on open floor)."""
        return bool(self.surface_heights([xy])[0][0] > 0)

    def near_free(self, xy, radius: float = 0.3) -> bool:
        """True if xy is within radius of space the drones have seen to be empty (inside what they have mapped)."""
        with self.lock:
            free = self.derived()['free']
            c = self.cell(xy)
            r = int(math.ceil(radius / RES))
            i0, i1 = max(0, c[0] - r), min(free.shape[0], c[0] + r + 1)
            j0, j1 = max(0, c[1] - r), min(free.shape[1], c[1] + r + 1)
            return i0 < i1 and j0 < j1 and bool(free[i0:i1, j0:j1].any())

    def stats(self) -> dict:
        with self.lock:
            d = self.derived()
            area = RES * RES
            return {'explored_m2': round(float(d['free'].sum()) * area, 1),
                    'searched_m2': round(float((self.searched & d['free']).sum()) * area, 1),
                    'occupied_m2': round(float(d['occ'].sum()) * area, 1),
                    'tops_m2': round(float((self.top > 0).sum()) * area, 1),
                    'tops_searched_m2': round(float(((self.top > 0) & self.searched_top).sum()) * area, 1),
                    'under_m2': round(float((self.under > 0).sum()) * area, 1),
                    'under_searched_m2': round(float(((self.under > 0) & self.searched_under).sum()) * area, 1),
                    'ghost_wall_m2': round(float(self.ghost_walls().sum()) * area, 1)}

    # ----- planning -----
    def costs_from(self, xy, max_cells: int = 400000):
        """Dijkstra from xy over seen-empty cells with clearance: (cost m, parent, start, map version), or None."""
        with self.lock:
            return self._costs_from(xy, max_cells)

    def _costs_from(self, xy, max_cells):
        graph, ok, flat = self._graph()
        start = self.cell(xy)
        if not self.inside(start):
            self.why = 'the drone is outside the mapped area'
            return None
        if not ok[start]:
            start = self._nearest_ok(ok, start)
            if start is None:
                self.why = 'the drone is not near any flyable cell (too close to mapped obstacles)'
                return None
        node = self._node[start]
        dist, pred = csgraph.dijkstra(graph, directed=True, indices=node, return_predecessors=True)
        shape = ok.shape
        cost = np.full(shape, np.inf)
        cost[ok] = dist
        parent = np.full(shape, -1, np.int64)
        has = pred >= 0
        par = np.full(len(pred), -1, np.int64)
        par[has] = flat[pred[has]]
        parent[ok] = par
        return cost, parent, start, self.k0.copy()

    def _graph(self):
        """The 8-connected graph of flyable cells (cached per map version), edges weighted to keep routes centred."""
        if self._graph_cache is not None and self._graph_cache[0] == self.version:
            return self._graph_cache[1:]
        d = self.derived()
        clearance = d['clearance']
        ok = self.flyable(d)
        shape = ok.shape
        index = np.full(shape, -1, np.int64)
        flat = np.flatnonzero(ok)
        index.flat[flat] = np.arange(len(flat))
        self._node = index
        weight = 1.0 + CENTRE_WEIGHT * np.clip(CLEAR_GOOD_M - clearance, 0.0, None) / CLEAR_GOOD_M
        if self.incidents:
            weight = weight + CRASH_ROUTE_WEIGHT * self._near_incidents(shape)
        if d['over'].any():
            weight = weight + OVERFLY_ROUTE_WEIGHT * d['over']
        rows, cols, vals = [], [], []
        H, W = shape
        for di, dj in [(-1, -1), (-1, 0), (-1, 1), (0, -1), (0, 1), (1, -1), (1, 0), (1, 1)]:
            src = (slice(max(0, -di), H - max(0, di)), slice(max(0, -dj), W - max(0, dj)))
            dst = (slice(max(0, di), H - max(0, -di)), slice(max(0, dj), W - max(0, -dj)))
            both = ok[src] & ok[dst]
            if di and dj:     # no corner cutting: a diagonal step needs both side cells free
                side_i = (slice(max(0, di), H - max(0, -di)), slice(max(0, -dj), W - max(0, dj)))
                side_j = (slice(max(0, -di), H - max(0, di)), slice(max(0, dj), W - max(0, -dj)))
                both &= ok[side_i] & ok[side_j]
            rows.append(index[src][both])
            cols.append(index[dst][both])
            vals.append(math.hypot(di, dj) * RES * weight[dst][both])
        n = len(flat)
        graph = sparse.csr_matrix((np.concatenate(vals), (np.concatenate(rows), np.concatenate(cols))), shape=(n, n))
        self._graph_cache = (self.version, graph, ok, flat)
        return graph, ok, flat

    def safe(self, d=None) -> np.ndarray:
        """Cells a drone may be in anywhere (hover, wait, a goal): CLEAR_SAFE_M from obstacles and unmapped space
        (where a drone has flown, unmapped space nearby is no wall)."""
        d = self.derived() if d is None else d
        return (d['free'] & (d['clearance'] >= CLEAR_SAFE_M) & ((d['unknown_clear'] >= UNKNOWN_CLEAR_M) | self.flown)
                & ~d['lamp_keepout'])

    def lamps(self) -> np.ndarray:
        """Cells of lamps: hanging objects (mapped from OVERHEAD_M up) that are not furniture, walls or door tops, no
        more than LAMP_MAX_M across. They are not walls (wall_map) and do not block sight lines; routes keep
        LAMP_CLEAR_M from them (safe)."""
        hang = self._furniture_and_lamp_cells()[1]
        out = np.zeros_like(hang)
        if not hang.any():
            return out
        parts, n = ndimage.label(hang, structure=np.ones((3, 3), bool))
        for k, box in enumerate(ndimage.find_objects(parts), start=1):
            if max(s.stop - s.start for s in box) * RES <= LAMP_MAX_M:
                out[box] |= parts[box] == k
        return out

    def _lamp_keepout(self) -> np.ndarray:
        lamps = self.lamps()
        if not lamps.any():
            return lamps
        return ndimage.distance_transform_edt(~lamps) * RES < LAMP_CLEAR_M

    def flyable(self, d=None) -> np.ndarray:
        """Cells a route may use: the safe cells, and the centre line of each doorway the drones can fit through."""
        d = self.derived() if d is None else d
        return self.safe(d) | self.door_lines(d)

    def door_lines(self, d=None) -> np.ndarray:
        """
        The crossings between separate flyable areas (cached per map version): rooms are joined to each other only
        through doorways, and a doorway is never "safe" (no cell in a 1.0 m door is CLEAR_SAFE_M from both jambs), so
        without a crossing every room is an island and frontiers in other rooms have no route.

        For every pair of safe areas, the shortest way between them through seen-empty floor that keeps GAP_CLEAR_M
        from mapped obstacles (so the opening is at least ~2 x GAP_CLEAR_M wide), at most GAP_MAX_M long, is added as a
        crossing, kept to the middle of the opening. Found from what joins the areas, not from what a doorway looks
        like: the earlier detector (narrow cells by axis run width, then door_at at local clearance peaks) put its
        lines along walls and in room corners and missed the real doorways (Gazebo run 2 Dec 02:36: 7 doorways
        1.0-1.2 m wide, none bridged, each drone confined to its own room, "7 frontiers, 0 reachable").
        """
        d = self.derived() if d is None else d
        if getattr(self, '_door_cache', (None,))[0] == self.version:
            return self._door_cache[1]
        free, clearance = d['free'], d['clearance']
        safe = self.safe(d)
        lines = np.zeros_like(free)
        doors = []
        # Areas as the routes see them: joined only edge to edge. Routes never cut a corner, so two safe areas that
        # touch only diagonally are not joined for a route; labelled 8-connected they counted as one area here, got no
        # crossing, and the west of the building stayed unreachable (run 2 Dec 03:24: 20 of 21 cells flyable).
        labels, n = ndimage.label(safe, structure=ndimage.generate_binary_structure(2, 1))
        if n >= 2:
            sizes = ndimage.sum(safe, labels, index=np.arange(1, n + 1))
            keep = np.zeros(n + 1, bool)
            keep[1:] = sizes >= GAP_AREA_MIN_CELLS
            owner = np.where(keep[labels], labels, 0).astype(np.int32)
            dist = np.where(owner > 0, 0, -1).astype(np.int32)
            passable = free & (clearance >= GAP_CLEAR_M)
            half = int(math.ceil(GAP_MAX_M / RES / 2)) + 1
            ring = np.ones((3, 3), bool)
            # Grow every area out through passable floor, one cell a step, until the growth fronts meet.
            for step in range(1, half + 1):
                grown = ndimage.grey_dilation(owner, footprint=ring)
                new = (owner == 0) & passable & (grown > 0)
                if not new.any():
                    break
                owner[new] = grown[new]
                dist[new] = step
            # Where two different areas touch: per pair, the meeting with the shortest crossing, then the most room.
            best = {}
            H, W = owner.shape
            for di, dj in ((0, 1), (1, 0), (1, 1), (1, -1)):
                a = owner[max(0, -di):H - max(0, di), max(0, -dj):W - max(0, dj)]
                b = owner[max(0, di):H - max(0, -di), max(0, dj):W - max(0, -dj)]
                hit = (a > 0) & (b > 0) & (a != b)
                for i, j in np.argwhere(hit):
                    ca = (i + max(0, -di), j + max(0, -dj))
                    cb = (i + max(0, di), j + max(0, dj))
                    key = (min(owner[ca], owner[cb]), max(owner[ca], owner[cb]))
                    total = int(dist[ca] + dist[cb] + 1)
                    room = float(min(clearance[ca], clearance[cb]))
                    if key not in best or (total, -room) < best[key][0]:
                        best[key] = ((total, -room), ca, cb)
            for (total, _), ca, cb in best.values():
                if total * RES > GAP_MAX_M + RES:
                    continue
                path = self._descend(ca, owner, dist, clearance)[::-1] + self._descend(cb, owner, dist, clearance)
                across = np.subtract(self.centre(path[-1]), self.centre(path[0]))
                if not self._in_wall(self.centre(max(path, key=lambda c: -clearance[c])), across, d['occ']):
                    continue
                mask = np.zeros_like(free)
                for c in path:
                    mask[c] = True
                # Three cells wide where there is room, so a diagonal crossing has no corner to cut.
                lines |= mask | (ndimage.binary_dilation(mask, structure=ring) & passable)
                pinch = max(path, key=lambda c: -clearance[c])
                ends = np.subtract(self.centre(path[-1]), self.centre(path[0]))
                norm = float(np.hypot(*ends))
                if norm > 0:
                    doors.append((np.asarray(self.centre(pinch)), ends / norm))
        # Plus the centre lines of doorways from the lidar's own hits: the OctoMap's 0.2 m cells can map a 1.0 m door
        # narrower than GAP_CLEAR_M allows, while its jambs, seen by the lidar, show it is wide enough.
        centre_lines, centre_doors = self._door_centre_lines(d)
        lines |= centre_lines
        doors += [door for door in centre_doors if all(np.linalg.norm(door[0] - c) > 0.35 for c, _ in doors)]
        self._door_cache = (self.version, lines, doors)
        return lines

    def _door_centre_lines(self, d) -> tuple:
        """
        Door centre lines from the lidar's own wall hits (the detector before the area crossings, kept): for each narrow
        passage, the door at
        its middle (door_at, from the lidar's wall hits) if it is DOOR_FLY_WIDTH_M wide, as a line of cells along the
        door's normal DOOR_LINE_M either side of its centre. Narrower gaps are not flown at all.
        """
        free, clearance = d['free'], d['clearance']
        width = np.minimum(_run_width(d['occ'], 0), _run_width(d['occ'], 1)) * RES
        narrow = free & (width <= DOORWAY_WIDTH_M) & (clearance >= FLOWN_CLEAR_M)
        lines = np.zeros_like(free)
        safe = self.safe(d)
        doors = []
        # A corridor and several doorways can form one connected narrow region. Pick local clearance peaks,
        # rather than a single maximum for the entire region, so each doorway can get its own centre line.
        peaks = narrow & (clearance == ndimage.maximum_filter(np.where(narrow, clearance, 0.0), size=7, mode='constant'))
        labels, n = ndimage.label(peaks, structure=np.ones((3, 3), bool))
        if n:
            middle = ndimage.maximum_position(clearance, labels, index=np.arange(1, n + 1))
            for cell in middle:
                door = self.door_at(self.centre(cell))
                if door is None or not DOOR_FLY_WIDTH_M[0] <= door[2] <= DOOR_FLY_WIDTH_M[1]:
                    continue
                centre, normal, _ = door
                if any(np.linalg.norm(centre - previous) < 0.35 for previous, _ in doors):
                    continue
                if not self._in_wall(centre, normal, d['occ']):
                    continue
                doors.append((centre, normal))
                side = np.array([-normal[1], normal[0]])
                for sign in (1.0, -1.0):
                    # Out from the door centre, while the cells are seen empty; beyond DOOR_LINE_M only until the
                    # line reaches safe space or something in the way (clearance under CLEAR_MIN_M).
                    for k in range(int(DOOR_LINE_MAX_M / (RES / 4)) + 1):
                        dist = k * RES / 4
                        pts = centre + normal * sign * dist + np.outer((-0.03, 0.0, 0.03), side)
                        cells = keys_of(pts) - self.k0
                        if ((cells < 0).any() or (cells[:, 0] >= free.shape[0]).any() or (cells[:, 1] >= free.shape[1]).any()):
                            break
                        ci, cj = cells[:, 0], cells[:, 1]
                        if not free[ci, cj].all() or (clearance[ci, cj] < FLOWN_CLEAR_M).any():
                            break
                        if dist > DOOR_LINE_M and (clearance[ci, cj] < CLEAR_MIN_M).any():
                            break
                        lines[ci, cj] = True
                        if dist > DOOR_LINE_M and safe[ci, cj].all():
                            break                       # joined safe space
        return lines, doors

    def _in_wall(self, centre, along, occ, reach: float = 1.0) -> bool:
        """
        True if the opening at `centre` (crossed in direction `along`) is in a wall: the nearest obstacles on both
        sides of it, across the crossing, are mostly tall (standing to FURNITURE_TOP_M). A doorway is an opening in a
        wall; a gap between a bed and a wardrobe is not, and is flown only with the normal clearance. Saved runs, 3 Dec:
        of 422 crossings 99 were real doors and 147 had furniture on a side (flown 0.3 m from it; the rotor tips reach
        0.24 m). With no height classes (no OctoMap columns yet, tests) every opening counts.
        """
        if not self.tall.any():
            return True
        wall = self._wall_cells(occ)
        n = np.asarray(along, float)
        norm = float(np.hypot(*n))
        if norm == 0:
            return True
        n = n / norm
        side = np.array([-n[1], n[0]])
        for sign in (1.0, -1.0):
            tall = other = 0
            for offset in (-0.2, -0.1, 0.0, 0.1, 0.2):          # a few lines across the opening, along the crossing
                for k in range(1, int(reach / RES) + 1):
                    c = self.cell(np.asarray(centre) + n * offset + side * sign * k * RES)
                    if not self.inside(c):
                        break
                    if occ[c]:
                        tall += bool(wall[c])
                        other += not wall[c]
                        break
            if tall == 0 or tall < other:
                return False
        return True

    def _wall_cells(self, occ) -> np.ndarray:
        """
        Obstacle cells that are part of a wall (cached per map version): tall columns; hanging ones (door tops are only
        found in walls); and any obstacle within WALL_NEAR_M of a tall column. A door's jambs are often read as
        hanging (the lintel's edge) or as furniture (a jamb whose top the lidar did not see): judged cell by cell, 28 of
        100 real doors lost their crossing in the replay of the saved runs.
        """
        if getattr(self, '_wall_cache', (None,))[0] == self.version:
            return self._wall_cache[1]
        near = ndimage.distance_transform_edt(~self.tall) * RES <= WALL_NEAR_M
        wall = occ & (self.tall | self.hanging | near)
        self._wall_cache = (self.version, wall)
        return wall

    @staticmethod
    def _descend(cell, owner, dist, clearance) -> list:
        """From a meeting cell back into its area: each step to a neighbour one closer, keeping to the middle."""
        path = [tuple(cell)]
        area = owner[cell]
        H, W = owner.shape
        while dist[path[-1]] > 0:
            i, j = path[-1]
            options = [(i + di, j + dj) for di in (-1, 0, 1) for dj in (-1, 0, 1)
                       if (di or dj) and 0 <= i + di < H and 0 <= j + dj < W
                       and owner[i + di, j + dj] == area and dist[i + di, j + dj] == dist[i, j] - 1]
            if not options:
                break
            path.append(max(options, key=lambda c: clearance[c]))
        return path

    def nearest_reachable(self, field, xy, within: float = math.inf, avoid=(), avoid_m: float = 1.0):
        """The reachable safe cell (finite cost in field, never on a door line) nearest to xy, at most `within` m from
        it and at least avoid_m from each point in avoid (teammates' goals): (xy, dist m) or None."""
        with self.lock:
            if not self._same(field):
                return None
            cost = field[0]
            c = self.cell(xy)
            if math.isfinite(within):
                r = int(math.ceil(within / RES))
                i0, i1 = max(0, c[0] - r), min(cost.shape[0], c[0] + r + 1)
                j0, j1 = max(0, c[1] - r), min(cost.shape[1], c[1] + r + 1)
            else:
                i0, i1, j0, j1 = 0, cost.shape[0], 0, cost.shape[1]
            if i0 >= i1 or j0 >= j1:
                return None
            window = np.where(self.safe()[i0:i1, j0:j1], cost[i0:i1, j0:j1], np.inf)
            ii, jj = np.meshgrid(np.arange(i0, i1), np.arange(j0, j1), indexing='ij')
            dist = np.where(np.isfinite(window), np.hypot(ii - c[0], jj - c[1]) * RES, np.inf)
            for a in avoid:
                ac = self.cell(a)
                dist[np.hypot(ii - ac[0], jj - ac[1]) * RES < avoid_m] = np.inf
            k = np.unravel_index(int(np.argmin(dist)), dist.shape)
            if not math.isfinite(dist[k]) or dist[k] > within:
                return None
            return self.centre((int(ii[k]), int(jj[k]))), float(dist[k])

    def viewpoint_for(self, field, target_xy, within: float, avoid=(), avoid_m: float = 1.0):
        """
        The reachable safe cell nearest to target_xy, at most `within` m from it, that can see it: no mapped obstacle
        on the straight line between them (unmapped space does not block: that is what the drone is to look at).
        avoid: places not to use again (within avoid_m). Returns (xy, dist m) or None.
        """
        with self.lock:
            if not self._same(field):
                return None
            d = self.derived()
            cost, occ = field[0], d['occ']
            c = self.cell(target_xy)
            r = int(math.ceil(within / RES))
            i0, i1 = max(0, c[0] - r), min(cost.shape[0], c[0] + r + 1)
            j0, j1 = max(0, c[1] - r), min(cost.shape[1], c[1] + r + 1)
            if i0 >= i1 or j0 >= j1:
                return None
            ii, jj = np.meshgrid(np.arange(i0, i1), np.arange(j0, j1), indexing='ij')
            ok = self.safe(d)[i0:i1, j0:j1] & np.isfinite(cost[i0:i1, j0:j1])
            dist = np.hypot(ii - c[0], jj - c[1]) * RES
            ok &= (dist <= within) & (dist >= 0.5)
            for a in avoid:
                ac = self.cell(a)
                ok &= np.hypot(ii - ac[0], jj - ac[1]) * RES >= avoid_m
            cand = np.argwhere(ok)
            if not len(cand):
                return None
            order = np.argsort(dist[ok])
            for k in order[:400]:
                cell = (int(cand[k][0] + i0), int(cand[k][1] + j0))
                n = int(math.ceil(math.dist(cell, c) * 2)) + 1
                line = np.rint(np.linspace(cell, c, n)).astype(int)
                if not occ[line[:, 0], line[:, 1]].any():
                    return self.centre(cell), float(dist[ok][k])
            return None

    def dump(self, path, **extra) -> None:
        """Save the planner's layers (for working out why a route was not found) as a compressed .npz."""
        with self.lock:
            d = self.derived()
            np.savez_compressed(path, k0=self.k0, res=RES, seen=self.seen, occ=d['occ'], ghost=self.ghost,
                                flown=self.flown, searched=self.searched, clearance=d['clearance'].astype(np.float32),
                                flyable=self.flyable(d), frontier=d['frontier'], why=self.why,
                                hit_x=self.hit_x, hit_y=self.hit_y, hit_n=self.hit_n, furniture=self.furniture,
                                hanging=self.hanging, tall=self.tall, low=self.low, seen_high=self.seen_high,
                                overhead=self.overhead, top=self.top, under=self.under,
                                searched_top=self.searched_top, searched_under=self.searched_under,
                                wall_evidence=self.wall_evidence, lamp_seen=self.lamp_seen,
                                **{k: np.asarray(v) for k, v in extra.items()})

    def _same(self, field) -> bool:
        return field[0].shape == self.occ.shape and bool((field[3] == self.k0).all())

    @staticmethod
    def _nearest_ok(ok, cell, max_cells: int = 12):
        best = None
        for r in range(1, max_cells + 1):
            for i in range(cell[0] - r, cell[0] + r + 1):
                for j in range(cell[1] - r, cell[1] + r + 1):
                    if 0 <= i < ok.shape[0] and 0 <= j < ok.shape[1] and ok[i, j]:
                        dd = (i - cell[0]) ** 2 + (j - cell[1]) ** 2
                        if best is None or dd < best[0]:
                            best = (dd, (i, j))
            if best:
                return best[1]
        return None

    def route(self, field, goal_xy) -> Route | None:
        """The route to goal_xy from a costs_from() field: corner points, legs at most MAX_LEG_M, doorways marked."""
        with self.lock:
            return self._route(field, goal_xy)

    def _route(self, field, goal_xy):
        cost, parent, start, k0 = field
        if not self._same(field):
            self.why = 'the map grew while planning'
            return None
        goal = self.cell(goal_xy)
        if not self.inside(goal):
            self.why = 'the goal is outside the mapped area'
            return None
        if not np.isfinite(cost[goal]):
            # A goal whose cell has since been mapped a little closer to a wall: the nearest reachable cell within
            # GOAL_SNAP_M will do (Gazebo run 024911: such goals were dropped as unreachable again and again).
            r = int(round(GOAL_SNAP_M / RES))
            i0, i1 = max(0, goal[0] - r), min(cost.shape[0], goal[0] + r + 1)
            j0, j1 = max(0, goal[1] - r), min(cost.shape[1], goal[1] + r + 1)
            window = np.where(self.safe()[i0:i1, j0:j1], cost[i0:i1, j0:j1], np.inf)   # never onto a door line
            if not np.isfinite(window).any():
                self.why = self._cut_off_why(goal)
                return None
            ii, jj = np.meshgrid(np.arange(i0, i1), np.arange(j0, j1), indexing='ij')
            dist = np.where(np.isfinite(window), np.hypot(ii - goal[0], jj - goal[1]), np.inf)
            k = np.unravel_index(int(np.argmin(dist)), dist.shape)
            goal = (int(ii[k]), int(jj[k]))
            goal_xy = self.centre(goal)
        w = cost.shape[1]
        path = [goal]
        while path[-1] != start:
            p = int(parent[path[-1]])
            if p < 0:
                return None
            path.append((p // w, p % w))
        path.reverse()
        clearance = self.derived()['clearance']
        narrow = [clearance[c] < CLEAR_GOOD_M for c in path]
        single_cell = [clearance[c] < PASS_CLEAR_M for c in path]
        # Legs do not run on past furniture flown over (raised): split where the route enters or leaves its zone
        over = self.derived()['over']
        near = (ndimage.distance_transform_edt(~over) * RES <= NEAR_FURNITURE_M) if over.any() else None
        raised = [bool(near[c]) if near is not None else False for c in path]
        points, flags, single = [], [], []

        def legs(lo, hi):
            """Straight legs along path[lo..hi] (from path[lo], which is not a point)."""
            anchor, i = lo, lo + 1
            while i <= hi:
                # Extend the straight leg from anchor while the line stays as clear as the path and short enough.
                j = i
                while (j + 1 <= hi and narrow[j + 1] == narrow[anchor + 1] and raised[j + 1] == raised[anchor + 1]
                       and math.dist(path[anchor], path[j + 1]) * RES <= (
                           OPEN_LEG_M if min(clearance[c] for c in path[anchor:j + 2]) >= OPEN_CLEAR_M else MAX_LEG_M)
                       and self._line_ok(clearance, path[anchor], path[j + 1], min(clearance[c] for c in path[anchor:j + 2]))):
                    j += 1
                points.append(self.centre(path[j]))
                flags.append(bool(any(narrow[anchor + 1:j + 1])))
                single.append(bool(any(single_cell[anchor + 1:j + 1])))
                anchor, i = j, j + 1

        done = 0
        for ia, ie, a_xy, e_xy in self._door_legs(path, clearance, goal_xy):
            legs(done, ia)
            if a_xy is not None:
                points.append(a_xy); flags.append(False); single.append(True)
            points.append(e_xy); flags.append(True); single.append(True)
            done = ie
        legs(done, len(path) - 1)
        if points:
            points[-1] = (float(goal_xy[0]), float(goal_xy[1])) if clearance[goal] >= CLEAR_SAFE_M else points[-1]
        return Route(points, flags, float(cost[goal]), single)

    # ----- risk zones -----
    def add_incident(self, xy) -> None:
        """A drone crashed here: a high-risk zone for the rest of the fleet."""
        with self.lock:
            self.incidents.append((float(xy[0]), float(xy[1])))
            self.version += 1
            self._derived = None

    def _near_incidents(self, shape) -> np.ndarray:
        """Cells within CRASH_M of a crash site."""
        crash = np.zeros(shape, bool)
        r = int(math.ceil(CRASH_M / RES))
        for x, y in self.incidents:
            c = self.cell((x, y))
            i0, i1, j0, j1 = max(0, c[0] - r), min(shape[0], c[0] + r + 1), max(0, c[1] - r), min(shape[1], c[1] + r + 1)
            if i0 < i1 and j0 < j1:
                ii, jj = np.meshgrid(np.arange(i0, i1), np.arange(j0, j1), indexing='ij')
                crash[i0:i1, j0:j1] |= np.hypot(ii - c[0], jj - c[1]) * RES <= CRASH_M
        return crash

    def near_incident(self, xy, radius: float = CRASH_M) -> bool:
        return any(math.dist(xy, c) < radius for c in self.incidents)

    def risk(self) -> dict:
        """
        Risk zones from the map as it is now (cached per map version): 'level' (0-3) and 'kind' (RISK_KINDS key of the
        most serious reason) per cell, and 'raise' (cells where the drones fly at RAISED_ALTITUDE_M).
        """
        with self.lock:
            if self._risk is not None and self._risk[0] == self.version:
                return self._risk[1]
            d = self.derived()
            free, occ = d['free'], self._confirmed(d['occ'])
            # Free width across x and across y between obstacle cells (generated walls run along x or y).
            width = np.minimum(_run_width(occ, 0), _run_width(occ, 1)) * RES
            doorway = free & (width <= DOORWAY_WIDTH_M)
            doorway |= free & ndimage.binary_dilation(doorway, iterations=4)      # and the space either side
            tight = free & (width <= TIGHT_WIDTH_M)
            over = d['over']
            furniture = self.furniture & (occ | over)
            clutter = free & (ndimage.uniform_filter(furniture.astype(float), size=21) > CLUTTER_SHARE)
            edge = free & (d['unknown_clear'] < EDGE_M)
            near_furn = free & ((ndimage.distance_transform_edt(~furniture) * RES <= NEAR_FURNITURE_M) if furniture.any()
                                else np.zeros_like(free))
            near_hang = free & ((ndimage.distance_transform_edt(~self.hanging) * RES <= NEAR_HANGING_M) if self.hanging.any()
                                else np.zeros_like(free))
            crash = np.zeros_like(free)
            for x, y in self.incidents:
                c = self.cell((x, y))
                r = int(math.ceil(CRASH_M / RES))
                i0, i1, j0, j1 = max(0, c[0] - r), min(free.shape[0], c[0] + r + 1), max(0, c[1] - r), min(free.shape[1], c[1] + r + 1)
                if i0 < i1 and j0 < j1:
                    ii, jj = np.meshgrid(np.arange(i0, i1), np.arange(j0, j1), indexing='ij')
                    crash[i0:i1, j0:j1] |= np.hypot(ii - c[0], jj - c[1]) * RES <= CRASH_M
            kind = np.zeros(free.shape, np.uint8)
            for k, mask in ((6, near_furn), (7, near_hang), (5, edge), (4, clutter), (3, tight), (1, doorway), (2, crash)):
                kind[mask] = k                       # later ones are more serious and win
            level = np.zeros(free.shape, np.uint8)
            for k, lvl in RISK_LEVEL.items():
                level[kind == k] = lvl
            # A low reason under a higher one still counts for height: furniture below and hanging objects.
            out = {'level': level, 'kind': kind, 'raise': near_furn & ~near_hang, 'hold': near_hang, 'over': over}
            self._risk = (self.version, out)
            return out

    def _confirmed(self, occ) -> np.ndarray:
        """
        Obstacle cells for the risk zones: the OctoMap's, less small isolated specks no lidar hit of ours confirms
        (phantoms: each one made a false 'doorway'; Gazebo run 111826 had 42 high-risk zones, most of them that).
        Planning still treats every OctoMap cell as an obstacle.
        """
        labels, n = ndimage.label(occ, structure=np.ones((3, 3), bool))
        if not n:
            return occ
        size = ndimage.sum(occ, labels, index=np.arange(1, n + 1))
        hits = ndimage.binary_dilation(self.hit_n >= 2, iterations=2)
        confirmed = ndimage.maximum(hits, labels, index=np.arange(1, n + 1))
        keep = np.zeros(n + 1, bool)
        keep[1:] = (size > 9) | confirmed.astype(bool)
        return keep[labels]

    def risk_at(self, xy) -> tuple:
        """(level, kind name) where xy is; (0, 'open') in open space or off the map."""
        r = self.risk()
        c = self.cell(xy)
        if not self.inside(c) or not r['level'][c]:
            return 0, 'open'
        return int(r['level'][c]), RISK_KINDS[int(r['kind'][c])]

    def risk_along(self, a_xy, b_xy) -> dict:
        """The zones a straight leg crosses: its highest level and the kinds, the speed cap and the altitude to fly."""
        with self.lock:
            r = self.risk()
            n = int(math.ceil(math.dist(a_xy, b_xy) / (RES / 2))) + 1
            pts = np.asarray(a_xy, float)[:2] + (np.asarray(b_xy, float)[:2] - np.asarray(a_xy, float)[:2]) * np.linspace(0, 1, n)[:, None]
            cells = keys_of(pts) - self.k0
            inside = (cells[:, 0] >= 0) & (cells[:, 0] < r['level'].shape[0]) & (cells[:, 1] >= 0) & (cells[:, 1] < r['level'].shape[1])
            cells = cells[inside]
            if not len(cells):
                return {'level': 0, 'kinds': [], 'speed': None, 'altitude': None}
            ci, cj = cells[:, 0], cells[:, 1]
            level = int(r['level'][ci, cj].max())
            kinds = sorted({RISK_KINDS[int(k)] for k in r['kind'][ci, cj] if k},
                           key=lambda name: -RISK_LEVEL[next(k for k, v in RISK_KINDS.items() if v == name)])
            # Raised only where a leg crosses furniture it flies over (the 'raise' zone near furniture is shown in Mission
            # Control; flying every leg near furniture higher would change the search views as well)
            altitude = RAISED_ALTITUDE_M if r['over'][ci, cj].any() else None
            return {'level': level, 'kinds': kinds, 'speed': RISK_SPEED_MPS.get(level), 'altitude': altitude}

    def waiting_spot(self, here, clear_of, *, radius=1.5, gap=1.2):
        """Find a nearby low-risk place to pull aside, through seen free space."""
        with self.lock:
            safe = self.safe()
            risks = self.risk()['level']
            start = self.cell(here)
            if not self.inside(start):
                return None
            choices = []
            r = math.ceil(radius / RES)
            for i in range(max(0, start[0] - r), min(safe.shape[0], start[0] + r + 1)):
                for j in range(max(0, start[1] - r), min(safe.shape[1], start[1] + r + 1)):
                    if not safe[i, j] or risks[i, j] > 1:
                        continue
                    point = self.centre((i, j))
                    distance = math.dist(here, point)
                    if 0.25 <= distance <= radius and all(math.dist(point, p) >= gap for p in clear_of):
                        choices.append((risks[i, j], distance, point))
            for _, distance, point in sorted(choices):
                steps = math.ceil(distance / (RES / 2))
                leg = [tuple(a + (b - a) * k / steps for a, b in zip(here, point)) for k in range(1, steps + 1)]
                # If we're already in the way, allow a retreat that only increases separation.
                if all(self.inside(c) and safe[c] for c in map(self.cell, leg)) and all(
                        math.dist(q, p) + 1e-6 >= min(gap, math.dist(here, p))
                        for q in leg for p in clear_of):
                    return point
            return None

    def risk_stats(self) -> dict:
        """Zones (connected areas) per level and their areas, for Mission Control."""
        with self.lock:
            level = self.risk()['level']
            out = {}
            for lvl, name in ((3, 'high'), (2, 'medium'), (1, 'low')):
                _, n = ndimage.label(level == lvl, structure=np.ones((3, 3), bool))
                out[name] = {'zones': int(n), 'm2': round(float((level == lvl).sum()) * RES * RES, 1)}
            out['zones'] = out['high']['zones'] + out['medium']['zones']
            out['crash_sites'] = len(self.incidents)
            return out

    def door_at(self, xy, radius: float = 1.0):
        """
        The doorway at xy: (centre, unit normal, width), or None. Its two jambs are the nearest wall points on either
        side of xy, from the lidar's own hits (mean hit position per 0.1 m cell, on cells the OctoMap also has as
        an obstacle, so a teammate is never a jamb), or the OctoMap cells where there are too few hits.
        """
        with self.lock:
            d = self.derived()
            c = self.cell(xy)
            r = int(math.ceil(radius / RES))
            i0, i1 = max(0, c[0] - r), min(self.occ.shape[0], c[0] + r + 1)
            j0, j1 = max(0, c[1] - r), min(self.occ.shape[1], c[1] + r + 1)
            if i0 >= i1 or j0 >= j1:
                return None
            win = (slice(i0, i1), slice(j0, j1))
            occ = ndimage.binary_dilation(d['occ'][win], structure=np.ones((3, 3), bool))
            n = self.hit_n[win]
            # Real walls collect hundreds of hits per cell; a few stray ones inside an opening (edge returns, early
            # scans) are not a jamb (Gazebo run 132024: 8-16 stray hits 0.14 m inside two 1.0 m doors made them 0.75 m,
            # too narrow to fly, and the rooms behind them were never reached).
            strong = np.percentile(n[(n > 0) & occ], 90) if ((n > 0) & occ).any() else 0
            good = (n >= max(2, 0.15 * strong)) & occ
            if good.sum() >= 4:
                pts = np.stack([self.hit_x[win][good] / n[good], self.hit_y[win][good] / n[good]], 1).astype(float)
            else:
                ii, jj = np.nonzero(d['occ'][win])
                pts = (np.stack([ii + i0, jj + j0], 1) + self.k0 + 0.5) * RES
        if len(pts) < 2:
            return None
        p = np.asarray(xy, float)
        v = pts - p
        dist = np.hypot(v[:, 0], v[:, 1])
        a = int(np.argmin(dist))
        if dist[a] < 0.15:
            return None
        u = v[a] / dist[a]
        opposite = (v @ u) / np.maximum(dist, 1e-6) < -0.5
        if not opposite.any():
            return None
        b = int(np.flatnonzero(opposite)[np.argmin(dist[opposite])])
        width = float(np.hypot(*(pts[b] - pts[a])))
        if not DOOR_WIDTH_M[0] <= width <= DOOR_WIDTH_M[1]:
            return None
        axis = (pts[b] - pts[a]) / width
        return (pts[a] + pts[b]) / 2, np.array([-axis[1], axis[0]]), width

    def _door_legs(self, path, clearance, goal_xy) -> list:
        """
        For each doorway the path crosses: (path index to leave it at, path index to rejoin it at, approach point or
        None if the drone is already there, exit point). The door is flown square through its centre, from
        DOOR_STANDOFF_M in front to as far behind, like the room mission's door legs.
        """
        ok = self.flyable()
        out, last = [], 0
        narrow = np.array([clearance[c] < CLEAR_GOOD_M for c in path])
        k = 0
        start = np.asarray(self.centre(path[0]))
        goal = np.asarray(goal_xy, float)
        while k < len(path):
            if not narrow[k]:
                k += 1
                continue
            r0 = k
            while k + 1 < len(path) and narrow[k + 1]:
                k += 1
            r1 = k
            k += 1
            pinch = r0 + int(np.argmin([clearance[c] for c in path[r0:r1 + 1]]))
            door = self.door_at(self.centre(path[pinch]))
            if door is None:
                continue
            centre, normal, _ = door
            along = np.subtract(self.centre(path[min(r1 + 1, len(path) - 1)]), self.centre(path[max(r0 - 1, 0)]))
            if normal @ along < 0:
                normal = -normal
            if (start - centre) @ normal > -0.1 or (goal - centre) @ normal < 0.1:
                continue                  # already at the door, or not going through it
            for stand in DOOR_STANDOFF_M:
                a_xy, e_xy = centre - normal * stand, centre + normal * stand
                ca, ce = self.cell(a_xy), self.cell(e_xy)
                if (self.inside(ca) and self.inside(ce) and ok[ca] and ok[ce]
                        and self._line_ok(clearance, ca, ce, FLOWN_CLEAR_M)):
                    break
            else:
                continue
            ia = last + int(np.argmin([math.dist(c, ca) for c in path[last:pinch + 1]]))
            ie = pinch + int(np.argmin([math.dist(c, ce) for c in path[pinch:]]))
            if (math.dist(path[ia], ca) * RES > 1.2 or math.dist(path[ie], ce) * RES > 1.2
                    or not self._line_ok(clearance, path[ia], ca, FLOWN_CLEAR_M)
                    or not self._line_ok(clearance, ce, path[ie], FLOWN_CLEAR_M)):
                continue
            # Skip the approach point only if the drone is already on the door's centre line there: the centre can
            # move between plans as the map fills in (run 103611: by 0.25 m, and drone2 crossed at an angle).
            off = start - a_xy
            here = float(np.hypot(*off)) < 0.25 and abs(off[0] * normal[1] - off[1] * normal[0]) < 0.06
            out.append((ia, ie, None if here else (float(a_xy[0]), float(a_xy[1])), (float(e_xy[0]), float(e_xy[1]))))
            last = ie
            k = max(k, ie)
        return out

    def _cut_off_why(self, goal) -> str:
        d = self.derived()
        r = int(round(GOAL_SNAP_M / RES))
        win = (slice(max(0, goal[0] - r), goal[0] + r + 1), slice(max(0, goal[1] - r), goal[1] + r + 1))
        if not d['free'][win].any():
            return 'the goal is not in space seen to be empty'
        if not self.flyable(d)[win].any():
            return f'the goal is too close to mapped obstacles (clearance {float(d["clearance"][win].max()):.2f} m)'
        return 'the goal is cut off from the drone on the map seen so far (no passage clear enough)'

    @staticmethod
    def _line_ok(clearance, a, b, need):
        n = int(max(abs(b[0] - a[0]), abs(b[1] - a[1])) * 2) + 1
        for k in range(n + 1):
            t = k / n
            c = (int(round(a[0] + (b[0] - a[0]) * t)), int(round(a[1] + (b[1] - a[1]) * t)))
            if clearance[c] < need - 1e-9:
                return False
        return True

    def search_patches(self) -> tuple:
        """
        Unsearched floor as patches a target could hide in: (patches, labels). Strips thinner than PATCH_MIN_WIDTH_M
        and pieces under PATCH_MIN_M2 are left out: in a room that is 90% searched, the scraps along walls and round
        furniture each made another 2 m^2 viewpoint and kept drones there (Gazebo run 2 Dec 09:10). Each patch:
        {'label', 'area_m2', 'centroid' (xy)}; labels: the patch label per cell (0: none).
        """
        with self.lock:
            d = self.derived()
            target = d['free'] & ~self.searched
            r = max(1, int(round(PATCH_MIN_WIDTH_M / RES / 2)))
            disk = np.hypot(*np.mgrid[-r:r + 1, -r:r + 1]) <= r
            core = ndimage.binary_opening(target, structure=disk) if target.any() else target
            labels, n = ndimage.label(core, structure=np.ones((3, 3), bool))
            patches = []
            if n:
                sizes = ndimage.sum(core, labels, index=np.arange(1, n + 1))
                centres = ndimage.center_of_mass(core, labels, index=np.arange(1, n + 1))
                for k in range(1, n + 1):
                    area = float(sizes[k - 1]) * RES * RES
                    if area < PATCH_MIN_M2:
                        labels[labels == k] = 0
                        continue
                    patches.append({'label': k, 'area_m2': area,
                                    'centroid': self.centre(tuple(int(round(v)) for v in centres[k - 1]))})
            return patches, labels

    def frontier_regions(self) -> list:
        """
        Frontier clusters grouped by the unknown area they border: one explore task per unexplored region, not per
        fragment (Gazebo run 2 Dec 09:10: a dozen frontier tasks along two openings). Each region: {'frontiers'
        (the clusters, as frontiers() gives them), 'unseen_m2' (unknown floor within UNSEEN_DEPTH_M behind them,
        capped at UNSEEN_MAX_M2: what exploring it would reveal), 'centroid'}.
        """
        with self.lock:
            fronts = self.frontiers()
            if not fronts:
                return []
            d = self.derived()
            unknown = d['unknown']
            labels, _ = ndimage.label(unknown, structure=np.ones((3, 3), bool))
            r = int(round(UNSEEN_DEPTH_M / RES))
            groups = {}
            for f in fronts:
                c = self.cell(f['centroid'])
                i0, i1 = max(0, c[0] - 4), min(labels.shape[0], c[0] + 5)
                j0, j1 = max(0, c[1] - 4), min(labels.shape[1], c[1] + 5)
                near = labels[i0:i1, j0:j1]
                ids = near[near > 0]
                key = int(np.bincount(ids).argmax()) if ids.size else -len(groups) - 1
                groups.setdefault(key, []).append(f)
            regions = []
            for key, members in groups.items():
                mask = np.zeros(unknown.shape, bool)
                for f in members:
                    c = self.cell(f['centroid'])
                    i0, i1 = max(0, c[0] - r), min(mask.shape[0], c[0] + r + 1)
                    j0, j1 = max(0, c[1] - r), min(mask.shape[1], c[1] + r + 1)
                    ii, jj = np.meshgrid(np.arange(i0, i1), np.arange(j0, j1), indexing='ij')
                    disc = np.hypot(ii - c[0], jj - c[1]) <= r
                    window = (labels[i0:i1, j0:j1] == key) if key > 0 else unknown[i0:i1, j0:j1]
                    mask[i0:i1, j0:j1] |= disc & window
                unseen = min(UNSEEN_MAX_M2, float(mask.sum()) * RES * RES)
                cx = float(np.mean([f['centroid'][0] for f in members]))
                cy = float(np.mean([f['centroid'][1] for f in members]))
                regions.append({'frontiers': members, 'unseen_m2': unseen, 'centroid': (cx, cy)})
            return regions

    def path_cells(self, field, goal_xy, every: int = 4) -> list:
        """The planned path from the field's start to goal_xy as (x, y) points every `every` cells ([] if none)."""
        cost, parent, start, _ = field
        goal = self.cell(goal_xy)
        if not self.inside(goal) or not np.isfinite(cost[goal]):
            return []
        w = cost.shape[1]
        path, c = [], goal
        for _ in range(4000):
            path.append(c)
            if c == start:
                break
            p = int(parent[c])
            if p < 0:
                return []
            c = (p // w, p % w)
        return [self.centre(c) for c in path[::every]]

    def best_view(self, field, claimed=(), exclude=None, speed: float = 0.5, dwell: float = 4.0,
                  min_gain: float = MIN_GAIN_M2, only=None, surfaces=None):
        """
        The viewpoint (xy, yaw, gain m2, cost m) that shows the most unsearched floor per second of flying and
        looking, among reachable cells on a VIEW_SPACING_M lattice. claimed: [(xy, yaw)] teammates' viewpoints,
        whose floor is not counted again; exclude(xy) -> True for places this drone may not go. Without `only` the
        gain also counts unsearched furniture tops and floor under tables (_surface_view, from SEARCH_HEIGHT_M):
        patches are floor only, so these are searched by this general choice and by drones passing.
        """
        cost = field[0]
        with self.lock:
            if not self._same(field):
                return None
            d = self.derived()
            target = d['free'] & ~self.searched
            surf_top = (self.top > 0) & ~self.searched_top
            surf_under = (self.under > 0) & ~self.searched_under
            if only is not None:                     # one search patch (search_patches)
                target &= only
                surf_top[:] = False
                surf_under[:] = False
            if surfaces is not None:                 # one piece of furniture (feature_mask): its top and legroom only
                target[:] = False
                surf_top &= surfaces
                surf_under &= surfaces
            for xy, yaw in claimed:
                c = self.cell(xy)
                k = int(round((yaw + math.pi) / (2 * math.pi) * CAM_YAWS)) % CAM_YAWS
                fi, fj, li, lj = self.view_prints[k]
                vis = self._visible(c, fi, fj, li, lj)
                ci, cj = c[0] + fi[vis], c[1] + fj[vis]
                target[ci, cj] = False
                si, sj, _, is_top = self._surface_view(c, SEARCH_HEIGHT_M, yaw)
                surf_top[si[is_top], sj[is_top]] = False
                surf_under[si[~is_top], sj[~is_top]] = False
            surf = surf_top | surf_under
            if not target.any() and not surf.any():
                return None
            step = int(round(VIEW_SPACING_M / RES))
            cand = np.zeros_like(target)
            cand[::step, ::step] = True
            cand &= np.isfinite(cost) & (d['clearance'] >= VIEW_CLEARANCE_M)
            # Only where there is unsearched floor (or a surface) in range.
            want = target | surf
            near = ndimage.binary_dilation(want, iterations=int(CAM_FAR_M / RES / 2)) if want.any() else want
            cand &= near
            best = None
            cells = np.argwhere(cand)
            cells = cells[np.argsort(cost[cand])][:VIEW_CANDIDATES]       # the nearest ones
            r = int(math.ceil(CAM_FAR_M / RES))
            yaws = -math.pi + 2 * math.pi * np.arange(CAM_YAWS) / CAM_YAWS
            for c in map(tuple, cells):
                xy = self.centre(c)
                if exclude is not None and exclude(xy):
                    continue
                surf_gain = np.zeros(CAM_YAWS)
                if surf[max(0, c[0] - r):c[0] + r + 1, max(0, c[1] - r):c[1] + r + 1].any():
                    si, sj, bearing, is_top = self._surface_view(c, SEARCH_HEIGHT_M)
                    want_s = np.where(is_top, surf_top[si, sj], surf_under[si, sj])
                    if want_s.any():
                        off = np.abs((bearing[want_s][None, :] - yaws[:, None] + math.pi) % (2 * math.pi) - math.pi)
                        surf_gain = (off <= CAM_HALF_FOV).sum(1) * RES * RES
                for k, (fi, fj, li, lj) in enumerate(self.view_prints):
                    vis = self._visible(c, fi, fj, li, lj)
                    ci, cj = c[0] + fi[vis], c[1] + fj[vis]
                    gain = float(target[ci, cj].sum()) * (2 * RES) ** 2 + float(surf_gain[k])
                    if gain < min_gain:
                        continue
                    score = gain / (cost[c] / max(speed, 0.1) + dwell + 5.0)
                    if best is None or score > best[0]:
                        best = (score, xy, -math.pi + 2 * math.pi * k / CAM_YAWS, gain, float(cost[c]))
            return None if best is None else best[1:]

    def best_recheck_view(self, field, *, exclude=None, attempted=(), min_gain=0.5):
        """A reachable view of known floor seen from fewer than two geometric headings.

        Heading evidence means only that a timestamped detector frame and matching pose existed;
        it does not prove a detection succeeded or that a target was visible. Use heading
        bins about 90 degrees apart to make a second look meaningfully different.
        """
        with self.lock:
            if not self._same(field):
                return None
            d = self.derived()
            # Adjacent 45-degree bins are not enough angular separation for a second look.
            headings = self.view_headings
            diverse = np.zeros_like(d['free'])
            for i in range(8):
                far = sum(1 << ((i + delta) % 8) for delta in range(2, 7))
                diverse |= ((headings & (1 << i)) != 0) & ((headings & far) != 0)
            uncertain = d['free'] & ~diverse
            if not uncertain.any():
                return None
            cost = field[0]
            step = int(round(VIEW_SPACING_M / RES))
            candidates = np.zeros_like(uncertain)
            candidates[::step, ::step] = True
            candidates &= np.isfinite(cost) & (d['clearance'] >= VIEW_CLEARANCE_M)
            candidates &= ndimage.binary_dilation(uncertain, iterations=int(CAM_FAR_M / RES / 2))
            cells = np.argwhere(candidates)
            cells = cells[np.argsort(cost[candidates])][:VIEW_CANDIDATES]
            best = None
            for c in map(tuple, cells):
                xy = self.centre(c)
                if exclude is not None and exclude(xy):
                    continue
                for k, (fi, fj, li, lj) in enumerate(self.view_prints):
                    heading = int(round(k * 8 / CAM_YAWS)) % 8
                    if (c[0] + int(self.k0[0]), c[1] + int(self.k0[1]), k) in attempted:
                        continue
                    vis = self._visible(c, fi, fj, li, lj)
                    ci, cj = c[0] + fi[vis], c[1] + fj[vis]
                    masks = self.view_headings[ci, cj]
                    nearby = sum(1 << ((heading + delta) % 8) for delta in (-1, 0, 1))
                    usable = uncertain[ci, cj] & ((masks & nearby) == 0)
                    gain = float(usable.sum()) * (2 * RES) ** 2
                    if gain < min_gain:
                        continue
                    score = gain / (float(cost[c]) + 7.0)
                    if best is None or score > best[0]:
                        best = (score, xy, -math.pi + 2 * math.pi * k / CAM_YAWS, gain, k)
            return None if best is None else best[1:]

    # ----- furniture as objects -----
    def _feature_labels(self):
        """(labels, kinds): the furniture and lamp pieces (cached per map version), see features()."""
        if getattr(self, '_feature_cache', (None,))[0] == self.version:
            return self._feature_cache[1]
        furn, lamps = self._furniture_and_lamp_cells()
        labels = np.zeros(self.occ.shape, np.int32)
        kinds = {}
        for mask, kind in ((furn, 'furniture'), (lamps, 'lamp')):
            if not mask.any():
                continue
            joined, n = ndimage.label(ndimage.binary_dilation(mask), structure=np.ones((3, 3), bool))
            parts = np.where(mask, joined, 0)
            for k in range(1, n + 1):
                cells = parts == k
                if cells.sum() * RES * RES < FEATURE_MIN_M2:
                    continue
                fid = len(kinds) + 1
                labels[cells] = fid
                kinds[fid] = kind
        self._feature_cache = (self.version, (labels, kinds))
        return labels, kinds

    def _furniture_and_lamp_cells(self):
        """(furniture, lamps) cells: not part of a wall (within WALL_NEAR_M of a tall column); lamps hang and are not
        furniture or a door top. A lamp stays a lamp once mapped (lamp_seen) until something standing is mapped there:
        its OctoMap cells come and go (seed 111, 6 Dec: 1 to 12 cells for the same lamp, rays past its edges to the
        ceiling clearing the cells it only partly fills)."""
        near_wall = ndimage.distance_transform_edt(~self.tall) * RES <= WALL_NEAR_M if self.tall.any() else \
            np.zeros_like(self.tall)
        furn = (self.furniture | self.low) & ~self.tall & ~near_wall
        lamps = ((self.overhead | self.hanging | self.lamp_seen) & ~furn & ~self.tall & ~near_wall
                 & ~self._lintels(self.hanging, self.occ))
        return furn, lamps

    def features(self) -> list:
        """
        The furniture as objects for Mission Control and the search: connected furniture cells that are not part of
        a wall (within WALL_NEAR_M of a tall column), joined across one-cell gaps, and the lamps (hanging, not a door
        top), each at least FEATURE_MIN_M2. Each: {'id', 'kind' (table: mostly raised; low: flown over height;
        furniture; lamp), 'label', 'centre', 'box' [x0, y0, x1, y1], 'area_m2', 'top_m', 'under_m',
        'top_unseen_m2', 'under_unseen_m2'}. Drawing only: every obstacle cell still blocks routes.
        """
        with self.lock:
            labels, kinds = self._feature_labels()
            out = []
            for fid, kind in kinds.items():
                cells = labels == fid
                idx = np.argwhere(cells)
                (i0, j0), (i1, j1) = idx.min(0), idx.max(0)
                x0, y0 = self.centre((i0, j0))
                x1, y1 = self.centre((i1, j1))
                tops = self.top[cells]
                tops = tops[tops > 0]
                unders = self.under[cells]
                raised = unders > 0
                top = float(np.percentile(tops, 90)) if len(tops) else None
                under = float(np.median(unders[raised])) if raised.any() else None
                if kind == 'furniture':
                    if raised.mean() >= 0.5:
                        kind = 'table'
                    elif self.low[cells].mean() >= 0.5:
                        kind = 'low'
                name = {'table': 'Table', 'low': 'Low furniture', 'furniture': 'Furniture', 'lamp': 'Lamp'}[kind]
                area = RES * RES
                out.append({'id': f'feature-{fid}', 'kind': kind,
                            'label': name + (f' {top:.1f} m' if top is not None and kind != 'lamp' else ''),
                            'centre': [round(float((x0 + x1) / 2), 2), round(float((y0 + y1) / 2), 2)],
                            'box': [round(float(x0 - RES / 2), 2), round(float(y0 - RES / 2), 2),
                                    round(float(x1 + RES / 2), 2), round(float(y1 + RES / 2), 2)],
                            'area_m2': round(float(cells.sum()) * area, 2),
                            'top_m': None if top is None else round(top, 2),
                            'under_m': None if under is None else round(under, 2),
                            'top_unseen_m2': round(float((cells & (self.top > 0) & ~self.searched_top).sum()) * area, 2),
                            'under_unseen_m2': round(float((cells & (self.under > 0) & ~self.searched_under).sum())
                                                     * area, 2)})
            return out

    def ghost_walls(self) -> np.ndarray:
        """Obstacle cells, not furniture or hanging, that lidar rays at the drones' height keep passing through
        (wall_evidence at or below GHOST_EVIDENCE): walls recorded where SLAM's pose was off. Drawing only."""
        return (self.occ & ~self.furniture & ~self.low & ~self.hanging & ~self.overhead
                & (self.wall_evidence <= GHOST_EVIDENCE))

    def feature_mask(self, feature_id: str):
        """The cells of one of features()' pieces ('feature-N'), or None if the map has changed it away."""
        with self.lock:
            labels, kinds = self._feature_labels()
            fid = int(feature_id.rsplit('-', 1)[1])
            return (labels == fid) if fid in kinds else None

    def wall_map(self) -> np.ndarray:
        """Obstacle cells drawn as walls: tall columns, and anything within WALL_NEAR_M of one (doors' jambs, a wall's
        unseen top), without fragments under WALL_SPECK_CELLS. Drawing only, like features()."""
        occ = self.occ & ~self.ghost & ~self.ghost_walls()
        near = (ndimage.distance_transform_edt(~self.tall) * RES <= WALL_NEAR_M) if self.tall.any() else \
            np.zeros_like(occ)
        wall = occ & (self.tall | near)
        labels, n = ndimage.label(wall, structure=np.ones((3, 3), bool))
        if n:
            sizes = ndimage.sum(wall, labels, index=np.arange(1, n + 1))
            wall &= np.isin(labels, 1 + np.flatnonzero(sizes >= WALL_SPECK_CELLS))
        return wall

    # ----- for Mission Control -----
    def snapshot(self, step: int = 2) -> dict:
        """The map at step*RES resolution: codes 0 unknown, 1 seen empty, 2 searched, 3 frontier, 4 occupied
        (a coarse cell takes its highest code, so obstacles are never hidden)."""
        with self.lock:
            d = self.derived()
            code = np.zeros(self.occ.shape, np.uint8)
            code[d['free']] = 1
            code[d['free'] & self.searched] = 2
            code[d['frontier']] = 3
            code[d['occ']] = 4
            h, w = code.shape[0] // step * step, code.shape[1] // step * step
            coarse = code[:h, :w].reshape(h // step, step, w // step, step).max(axis=(1, 3))
            r = self.risk()
            level = r['level'][:h, :w].reshape(h // step, step, w // step, step).max(axis=(1, 3))
            # The kind of the most serious zone in each coarse cell (kind codes rank by level, then as listed).
            rank = np.zeros(r['kind'].shape, np.int16)
            for k, lvl in RISK_LEVEL.items():
                rank[r['kind'] == k] = lvl * 10 + (10 - k)
            top = rank[:h, :w].reshape(h // step, step, w // step, step).max(axis=(1, 3))
            kind = np.where(top > 0, 10 - top % 10, 0)
            # Furniture surfaces (tops, floor under tables): 1 searched, 2 not yet (a coarse cell shows the worse).
            surf = np.zeros(self.occ.shape, np.uint8)
            surf[((self.top > 0) & self.searched_top) | ((self.under > 0) & self.searched_under)] = 1
            surf[((self.top > 0) & ~self.searched_top) | ((self.under > 0) & ~self.searched_under)] = 2
            surf = surf[:h, :w].reshape(h // step, step, w // step, step).max(axis=(1, 3))
            walls = self.wall_map()[:h, :w].reshape(h // step, step, w // step, step).any(axis=(1, 3))
            return {'origin': [float(self.k0[0] * RES), float(self.k0[1] * RES)], 'res': RES * step,
                    'surfaces': ''.join(map(str, surf.ravel().tolist())),
                    'walls': ''.join(map(str, walls.astype(np.uint8).ravel().tolist())),
                    'features': self.features(),
                    'shape': list(coarse.shape), 'codes': ''.join(map(str, coarse.ravel().tolist())),
                    'risk': ''.join(map(str, level.ravel().tolist())), 'kind': ''.join(map(str, kind.ravel().tolist())),
                    'kinds': {str(k): v for k, v in RISK_KINDS.items()},
                    'incidents': [[round(x, 2), round(y, 2)] for x, y in self.incidents]}
