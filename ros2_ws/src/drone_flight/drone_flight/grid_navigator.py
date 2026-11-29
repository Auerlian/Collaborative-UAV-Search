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
from tf2_ros import Buffer, TransformException, TransformListener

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


class GridNavigator(Node):
    """Plan clicked grid goals with A* and fly them through drone_flight."""

    def __init__(self):  # noqa: D107
        super().__init__('grid_navigator')
        p = self.declare_parameter
        self.cruise_z = float(p('cruise_z', 1.5).value)  # drone_flight first climbs to ~1.35 m
        self.band = float(p('band', 0.6).value)
        self.resolution = float(p('resolution', 0.2).value)
        self.inflation = float(p('inflation', 0.45).value)
        self.snapshot_path = str(p('snapshot_path', '').value)
        self.drone_name = str(p('drone_name', 'drone1').value)
        latched = QoSProfile(history=QoSHistoryPolicy.KEEP_LAST, depth=1,
                             reliability=QoSReliabilityPolicy.RELIABLE,
                             durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        cells_topic = p('cells_topic', '/octomap_point_cloud_centers').value
        pose_topic = p('pose_topic', '/mission_planner/drone1/slam_pose').value
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(PointCloud2, cells_topic, self.on_cells, latched)
        self.create_subscription(Odometry, pose_topic, self.on_pose, qos_profile_sensor_data)
        self.create_subscription(PointStamped, '/grid_navigator/goal', self.on_goal, 10)
        self.create_subscription(Empty, '/grid_navigator/cancel', self.on_cancel, 10)
        self.create_subscription(Keyframe, p('scan_topic', '/keyframe_result').value, self.on_scan, 10)
        self.action = ActionClient(self, TargetSetpointCoordinates,
                                   p('action', '/drone1/target_setpoint_coordinates').value)
        self.grid, self.drone, self.goal, self.cells, self.quat = None, None, None, None, None
        self.seen_keys = set()
        self.waypoints, self.active, self.goal_handle = [], -1, None
        self.status = 'waiting for the SLAM map'
        self.run = 0  # bumped on every new goal or cancel, so stale callbacks are ignored
        self.create_timer(0.1, self._poll_tf_pose)
        self.create_timer(float(p('snapshot_period', 0.5).value), self.write_snapshot)

    def _poll_tf_pose(self):
        try:
            tf = self.tf_buffer.lookup_transform('map', f'{self.drone_name}/base_link', rclpy.time.Time())
        except TransformException:
            return
        t, q = tf.transform.translation, tf.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.drone = {'x': t.x, 'y': t.y, 'z': t.z, 'yaw': yaw}
        self.quat = (q.x, q.y, q.z, q.w)
        self.seen_keys.update(map(tuple, cell_keys([(t.x, t.y)], self.resolution).tolist()))

    def on_cells(self, msg):
        self.cells = point_cloud2.read_points_numpy(msg, field_names=('x', 'y', 'z'))
        self.rebuild()
        if self.grid is not None and self.status == 'waiting for the SLAM map':
            self.status = 'ready: click a cell'

    def rebuild(self):
        """Rebuild the grid from the latest SLAM map and the cells seen so far."""
        if self.cells is None:
            return
        try:
            self.grid = build_grid(self.cells, self.cruise_z, self.band, self.resolution,
                                   self.inflation, seen_keys=list(self.seen_keys))
        except ValueError:
            pass

    def on_pose(self, msg):
        q = msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        p = msg.pose.pose.position
        self.drone = {'x': p.x, 'y': p.y, 'z': p.z, 'yaw': yaw}
        self.quat = (q.x, q.y, q.z, q.w)
        # The drone is where it is: that cell is empty whatever the lidar says.
        self.seen_keys.update(map(tuple, cell_keys([(p.x, p.y)], self.resolution).tolist()))

    def on_scan(self, msg):
        """Mark the cells crossed by this scan's rays at cruise height as seen and empty."""
        if msg.robot_id != self.drone_name or self.drone is None or self.quat is None:
            return
        x, y, z, w = self.quat
        rotation = np.array([
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
        points = point_cloud2.read_points_numpy(msg.downsampled_cloud, field_names=('x', 'y', 'z'))
        here = np.array([self.drone['x'], self.drone['y'], self.drone['z']])
        points = np.asarray(points, dtype=float).reshape((-1, 3)) @ rotation.T + here
        ends = points[np.abs(points[:, 2] - self.cruise_z) <= self.band, :2]
        self.seen_keys.update(map(tuple, ray_keys(here[:2], ends, self.resolution).tolist()))

    def on_goal(self, msg):
        goal = (msg.point.x, msg.point.y)
        self.get_logger().info(f'Grid goal x={goal[0]:.2f} y={goal[1]:.2f}')
        self.rebuild()
        if self.grid is None or self.drone is None:
            self.status = 'refused: no SLAM map or drone pose yet'
            return
        waypoints, reason = plan(self.grid, (self.drone['x'], self.drone['y']), goal)
        if waypoints is None:
            self.status = f'refused: {reason}'
            self.get_logger().warning(self.status)
            return
        self.cancel_current()
        self.run += 1
        self.goal, self.waypoints, self.active = list(goal), waypoints, 0
        self.status = f'flying: waypoint 1 of {len(waypoints)}'
        self.send(self.run)

    def on_cancel(self, _msg):
        self.run += 1
        self.cancel_current()
        self.waypoints, self.active = [], -1
        self.status = 'cancelled: holding position'

    def cancel_current(self):
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()
            self.goal_handle = None

    def send(self, run):
        if run != self.run or not 0 <= self.active < len(self.waypoints):
            return
        if not self.action.wait_for_server(timeout_sec=2.0):
            self.status = 'failed: drone_flight is not running'
            return
        x, y = self.waypoints[self.active]
        goal = TargetSetpointCoordinates.Goal()
        goal.x, goal.y, goal.z = float(x), float(y), float(self.cruise_z)
        self.action.send_goal_async(goal).add_done_callback(lambda f: self.on_accepted(f, run))

    def on_accepted(self, future, run):
        handle = future.result()
        if run != self.run:
            handle.cancel_goal_async()
            return
        if not handle.accepted:
            self.status = 'failed: drone_flight rejected the waypoint (no map or pose)'
            return
        self.goal_handle = handle
        handle.get_result_async().add_done_callback(lambda f: self.on_result(f, run))

    def on_result(self, future, run):
        if run != self.run:
            return
        self.goal_handle = None
        result = future.result()
        if result.status != GoalStatus.STATUS_SUCCEEDED:
            self.status = f'stopped at waypoint {self.active + 1}: {result.result.result}'
            return
        self.active += 1
        if self.active >= len(self.waypoints):
            self.status = 'arrived: holding at the goal'
            self.active = -1
            return
        # Replan from here with everything seen on the way: walls found in flight change the route.
        self.rebuild()
        waypoints, reason = plan(self.grid, (self.drone['x'], self.drone['y']), self.goal)
        if waypoints is None:
            self.status = f'stopped: {reason}'
            self.active = -1
            return
        self.waypoints, self.active = waypoints, 0
        self.status = f'flying: waypoint 1 of {len(self.waypoints)}'
        self.send(run)

    def write_snapshot(self):
        if not self.snapshot_path:
            return
        self.rebuild()
        data = snapshot(self.grid, self.drone, self.waypoints, self.active, self.goal, self.status)
        data['cruise_z'] = self.cruise_z
        path = Path(self.snapshot_path)
        tmp = path.with_suffix('.tmp')
        try:
            tmp.write_text(json.dumps(data))
            os.replace(tmp, path)
        except OSError as error:
            self.get_logger().warning(f'cannot write {path}: {error}', throttle_duration_sec=10.0)


def main(args=None):
    rclpy.init(args=args)
    node = GridNavigator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
