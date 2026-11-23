"""
Click-a-cell navigation on a 2D grid built from the SLAM map.

The SLAM OctoMap (map frame) is flattened to a 2D grid at cruise height: a cell is blocked when
any occupied 3D cell lies within +-band of the cruise altitude, and walls are grown by the drone's
radius. Routes only use cells the lidar has seen to be empty: rays of the SLAM stack's /map_scan
scans are traced at cruise height. Treating unseen space as free sent a route out through a gap in
a half-seen outer wall and round the outside of the building (ThinkBook, 2026-11-23).

A goal cell (from /grid_navigator/goal, e.g. clicked in Mission Control) is planned with A* from
the drone's current SLAM position, the path is cut down to its corners, and the corners are flown
one by one through drone_flight's /target_setpoint_coordinates action, whose 3D-VFH still avoids
anything the grid missed. The route is replanned at every corner with the map seen so far. A cell
that cannot be reached is refused instead of flown at: a goal outside the PX4 test room used to
leave the drone sliding along the wall for minutes.

The grid, the drone, the planned path and the status are written to snapshot_path (JSON) for
Mission Control's PX4 page.
"""

import heapq
import json
import math
import os
from pathlib import Path
import time

from action_msgs.msg import GoalStatus
from custom_action_interfaces.action import TargetSetpointCoordinates
from drone_measurements.msg import Keyframe
from geometry_msgs.msg import PointStamped
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import (qos_profile_sensor_data, QoSDurabilityPolicy, QoSHistoryPolicy,
                       QoSProfile, QoSReliabilityPolicy)
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Empty

NEIGHBOURS = [(-1, -1), (-1, 0), (-1, 1), (0, -1), (0, 1), (1, -1), (1, 0), (1, 1)]


class Grid:
    """A 2D occupancy grid: blocked[row, col], row = y index, col = x index."""

    def __init__(self, origin, resolution, occupied, blocked, seen=None):  # noqa: D107
        self.origin = (float(origin[0]), float(origin[1]))
        self.resolution = float(resolution)
        self.occupied = occupied
        self.blocked = blocked
        self.seen = np.ones_like(blocked) if seen is None else seen

    @property
    def shape(self):
        """Return (rows, cols)."""
        return self.blocked.shape

    def cell(self, x, y):
        """Return (row, col) of a map-frame point (may be outside the grid)."""
        return (int(math.floor((y - self.origin[1]) / self.resolution)),
                int(math.floor((x - self.origin[0]) / self.resolution)))

    def centre(self, cell):
        """Return the map-frame (x, y) of a cell's centre."""
        row, col = cell
        return (self.origin[0] + (col + 0.5) * self.resolution,
                self.origin[1] + (row + 0.5) * self.resolution)

    def inside(self, cell):
        """Return True if the cell lies in the grid."""
        return 0 <= cell[0] < self.shape[0] and 0 <= cell[1] < self.shape[1]

    def free(self, cell):
        """Return True if the cell is in the grid, seen to be empty, and the drone fits there."""
        return self.inside(cell) and self.seen[cell] and not self.blocked[cell]


def cell_keys(xy, resolution):
    """Return integer (kx, ky) cell keys of map-frame points, independent of any grid origin."""
    return np.floor(np.asarray(xy, dtype=float).reshape((-1, 2)) / resolution).astype(np.int64)


def ray_keys(origin_xy, ends_xy, resolution, stop_short=0.25):
    """Return the unique keys of cells crossed by 2D rays from origin to each end (not the end)."""
    ends = np.asarray(ends_xy, dtype=float).reshape((-1, 2))
    if not len(ends):
        return np.empty((0, 2), dtype=np.int64)
    origin = np.asarray(origin_xy, dtype=float)
    length = np.linalg.norm(ends - origin, axis=1)
    steps = max(2, int(math.ceil(length.max() / (resolution / 2))))
    t = np.linspace(0.0, 1.0, steps)
    # Stop each ray stop_short before its end: the end is the obstacle that was hit.
    scale = np.clip((length - stop_short) / np.maximum(length, 1e-9), 0.0, 1.0)
    samples = origin + (ends - origin)[:, None, :] * (t[None, :, None] * scale[:, None, None])
    return np.unique(cell_keys(samples.reshape((-1, 2)), resolution), axis=0)


def build_grid(cells_xyz, cruise_z, band, resolution, inflation, seen_keys=None, margin=1.0):
    """
    Flatten occupied 3D cells near cruise height into a grid, walls grown by inflation (m).

    seen_keys are the cell keys (see cell_keys) seen to be empty; None treats every cell as seen.
    """
    cells = np.asarray(cells_xyz, dtype=float).reshape((-1, 3))
    near = cells[np.abs(cells[:, 2] - cruise_z) <= band]
    if not len(cells):
        raise ValueError('the SLAM map is empty')
    lo = cells[:, :2].min(axis=0) - margin
    hi = cells[:, :2].max(axis=0) + margin
    lo = np.floor(lo / resolution) * resolution
    cols, rows = (np.ceil((hi - lo) / resolution).astype(int) + 1)
    occupied = np.zeros((rows, cols), dtype=bool)
    if len(near):
        idx = np.floor((near[:, :2] - lo) / resolution).astype(int)
        occupied[idx[:, 1], idx[:, 0]] = True
    seen = None
    if seen_keys is not None:
        seen = np.zeros_like(occupied)
        offset = np.round(lo / resolution).astype(np.int64)
        keys = np.asarray(seen_keys, dtype=np.int64).reshape((-1, 2)) - offset
        keep = (keys[:, 0] >= 0) & (keys[:, 0] < cols) & (keys[:, 1] >= 0) & (keys[:, 1] < rows)
        seen[keys[keep, 1], keys[keep, 0]] = True
    return Grid(lo, resolution, occupied, inflate(occupied, inflation / resolution), seen)


def inflate(occupied, radius_cells):
    """Return occupied grown by a disc of radius_cells."""
    blocked = occupied.copy()
    r = int(math.ceil(radius_cells))
    rows, cols = occupied.shape
    for dy in range(-r, r + 1):
        for dx in range(-r, r + 1):
            if (dx or dy) and dx * dx + dy * dy <= radius_cells * radius_cells:
                src = occupied[max(0, -dy):rows - max(0, dy), max(0, -dx):cols - max(0, dx)]
                blocked[max(0, dy):rows - max(0, -dy), max(0, dx):cols - max(0, -dx)] |= src
    return blocked


def nearest_free(grid, cell, max_cells=6):
    """Return the free cell closest to cell (itself if free), within max_cells, or None."""
    if grid.free(cell):
        return cell
    best = None
    for r in range(1, max_cells + 1):
        for dy in range(-r, r + 1):
            for dx in range(-r, r + 1):
                candidate = (cell[0] + dy, cell[1] + dx)
                if max(abs(dy), abs(dx)) == r and grid.free(candidate):
                    d = dy * dy + dx * dx
                    if best is None or d < best[0]:
                        best = (d, candidate)
        if best:
            return best[1]
    return None


def astar(grid, start, goal):
    """Return the 8-connected cell path from start to goal through free cells, or None."""
    if not grid.free(start) or not grid.free(goal):
        return None
    came, cost = {start: None}, {start: 0.0}
    heap = [(0.0, start)]
    while heap:
        _, current = heapq.heappop(heap)
        if current == goal:
            path = []
            while current is not None:
                path.append(current)
                current = came[current]
            return path[::-1]
        for dy, dx in NEIGHBOURS:
            nxt = (current[0] + dy, current[1] + dx)
            # No corner cutting: a diagonal step needs both side cells free.
            sides_free = grid.free((current[0] + dy, current[1])) and grid.free(
                (current[0], current[1] + dx))
            if not grid.free(nxt) or (dy and dx and not sides_free):
                continue
            step = math.hypot(dy, dx)
            if cost[current] + step < cost.get(nxt, math.inf):
                cost[nxt] = cost[current] + step
                came[nxt] = current
                estimate = math.hypot(goal[0] - nxt[0], goal[1] - nxt[1])
                heapq.heappush(heap, (cost[nxt] + estimate, nxt))
    return None


def line_free(grid, a, b):
    """Return True if the straight segment between two cells crosses only free cells."""
    steps = int(max(abs(b[0] - a[0]), abs(b[1] - a[1])) * 2) + 1
    for i in range(steps + 1):
        t = i / steps
        cell = (int(round(a[0] + (b[0] - a[0]) * t)), int(round(a[1] + (b[1] - a[1]) * t)))
        if not grid.free(cell):
            return False
    return True


def corners(grid, path):
    """Cut a cell path down to the cells where it must turn (string pulling)."""
    if len(path) <= 2:
        return path[1:]
    out, anchor = [], path[0]
    for i in range(1, len(path)):
        if not line_free(grid, anchor, path[i]):
            anchor = path[i - 1]
            out.append(anchor)
    out.append(path[-1])
    return out


def plan(grid, start_xy, goal_xy):
    """Return (waypoints [(x, y)], None) to fly from start to goal, or (None, reason)."""
    goal_cell = grid.cell(*goal_xy)
    if not grid.inside(goal_cell):
        return None, 'that cell is outside the mapped area'
    if grid.blocked[goal_cell]:
        return None, 'that cell is a wall or too close to one for the drone'
    if not grid.seen[goal_cell]:
        return None, 'the lidar has not seen that cell yet'
    start = nearest_free(grid, grid.cell(*start_xy))
    if start is None:
        return None, 'the drone is not in a free cell of the map'
    path = astar(grid, start, goal_cell)
    if path is None:
        return None, 'no route: that cell cannot be reached from the drone'
    waypoints = [grid.centre(c) for c in corners(grid, path)]
    waypoints[-1] = (float(goal_xy[0]), float(goal_xy[1]))
    return waypoints, None


def snapshot(grid, drone, waypoints, active, goal, status):
    """Return the JSON-ready state for Mission Control's grid view."""
    out = {'updated': time.time(), 'status': status, 'drone': drone, 'goal': goal,
           'waypoints': [[round(x, 3), round(y, 3)] for x, y in waypoints], 'waypoint': active}
    if grid is not None:
        out.update(origin=[round(v, 4) for v in grid.origin], resolution=grid.resolution,
                   rows=int(grid.shape[0]), cols=int(grid.shape[1]),
                   occupied=np.flatnonzero(grid.occupied).tolist(),
                   blocked=np.flatnonzero(grid.blocked & ~grid.occupied).tolist(),
                   unseen=np.flatnonzero(~grid.seen & ~grid.blocked).tolist())
    return out


