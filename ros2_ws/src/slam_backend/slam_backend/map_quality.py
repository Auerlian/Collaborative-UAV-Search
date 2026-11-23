"""
Score a SLAM map against the Gazebo world it was built in.

The world SDF says exactly where every wall is, so "the OctoMap looks messy" becomes numbers:

* cells: share of occupied OctoMap cells within a tolerance of a real surface, and how many are
  strays (more than 0.5 m from anything), split into below-floor, above-walls and in-room;
* walls: share of each wall's mid-plane that has an occupied cell near it (coverage);
* poses: SLAM position error against Gazebo ground truth over the run.

Offline, from a bag recorded during a SLAM run::

    python3 -m slam_backend.map_quality --bag run/bag \
        --world ros2_ws/src/drone_slam_sim/worlds/three_rooms.sdf --out run/score

It writes score.json and map_quality.png (top-down map coloured by error over the true walls,
and the position error over time).
"""

import argparse
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

GOOD_M = 0.25   # a 0.2 m cell holding a surface has its centre within 0.17 m of it
STRAY_M = 0.5


def pose_matrix(text):
    """Return the 4x4 matrix of an SDF ``x y z roll pitch yaw`` pose (identity when empty)."""
    values = [float(v) for v in (text or '').split()] or [0.0] * 6
    values += [0.0] * (6 - len(values))
    matrix = np.eye(4)
    matrix[:3, :3] = Rotation.from_euler('xyz', values[3:6]).as_matrix()
    matrix[:3, 3] = values[:3]
    return matrix


def _grid(lo, hi, spacing):
    count = max(2, int(math.ceil((hi - lo) / spacing)) + 1)
    return np.linspace(lo, hi, count)


def box_surface(size, spacing):
    """Return points on the six faces of a box centred on the origin."""
    half = np.asarray(size, dtype=float) / 2.0
    faces = []
    for axis in range(3):
        a, b = [i for i in range(3) if i != axis]
        u, v = np.meshgrid(_grid(-half[a], half[a], spacing), _grid(-half[b], half[b], spacing))
        for sign in (-1.0, 1.0):
            face = np.zeros((u.size, 3))
            face[:, a], face[:, b], face[:, axis] = u.ravel(), v.ravel(), sign * half[axis]
            faces.append(face)
    return np.vstack(faces)


def box_midplane(size, spacing):
    """Return points on the plane through a thin box, across its two long sides (a wall's face)."""
    size = np.asarray(size, dtype=float)
    thin = int(np.argmin(size))
    a, b = [i for i in range(3) if i != thin]
    u, v = np.meshgrid(_grid(-size[a] / 2, size[a] / 2, spacing),
                       _grid(-size[b] / 2, size[b] / 2, spacing))
    plane = np.zeros((u.size, 3))
    plane[:, a], plane[:, b] = u.ravel(), v.ravel()
    return plane


def cylinder_surface(radius, length, spacing):
    """Return points on the side and caps of a z-axis cylinder centred on the origin."""
    angles = np.linspace(0.0, 2 * np.pi, max(8, int(2 * np.pi * radius / spacing)), endpoint=False)
    heights = _grid(-length / 2, length / 2, spacing)
    a, h = np.meshgrid(angles, heights)
    side = np.column_stack([radius * np.cos(a.ravel()), radius * np.sin(a.ravel()), h.ravel()])
    rings = [np.column_stack([r * np.cos(angles), r * np.sin(angles), np.full(angles.size, z)])
             for r in _grid(0.0, radius, spacing) for z in (-length / 2, length / 2)]
    return np.vstack([side, *rings])


def transform(points, matrix):
    """Apply a 4x4 transform to (N, 3) points."""
    return points @ matrix[:3, :3].T + matrix[:3, 3]


class World:
    """Solid surfaces (sampled), wall mid-planes and horizontal planes from a world SDF."""

    def __init__(self, sdf_path, spacing=0.05):
        world = ET.parse(sdf_path).getroot().find('world')
        solids, walls, self.planes = [], [], []
        for model in world.iter('model'):
            model_pose = pose_matrix(model.findtext('pose'))
            for link in model.findall('link'):
                link_pose = model_pose @ pose_matrix(link.findtext('pose'))
                for collision in link.findall('collision'):
                    pose = link_pose @ pose_matrix(collision.findtext('pose'))
                    geometry = collision.find('geometry')
                    box, cylinder, plane = (geometry.find(t) for t in ('box', 'cylinder', 'plane'))
                    if box is not None:
                        size = [float(v) for v in box.findtext('size').split()]
                        solids.append(transform(box_surface(size, spacing), pose))
                        if min(size) <= 0.3 and sorted(size)[1] >= 1.0:
                            walls.append(transform(box_midplane(size, 0.2), pose))
                    elif cylinder is not None:
                        solids.append(transform(cylinder_surface(
                            float(cylinder.findtext('radius')), float(cylinder.findtext('length')),
                            spacing), pose))
                    elif plane is not None:
                        self.planes.append(float(pose[2, 3]))
        self.solid = np.vstack(solids) if solids else np.empty((0, 3))
        self.walls = np.vstack(walls) if walls else np.empty((0, 3))
        self._tree = cKDTree(self.solid) if len(self.solid) else None
        self.top = float(self.solid[:, 2].max()) if len(self.solid) else 0.0

    def distance(self, points):
        """Return each point's distance to the nearest surface (solid or plane)."""
        points = np.asarray(points, dtype=float).reshape((-1, 3))
        best = np.full(len(points), np.inf)
        if self._tree is not None and len(points):
            best = self._tree.query(points)[0]
        for z in self.planes:
            best = np.minimum(best, np.abs(points[:, 2] - z))
        return best


def score_cells(world, cells):
    """Score occupied cell centres (world frame) against the world's surfaces."""
    cells = np.asarray(cells, dtype=float).reshape((-1, 3))
    if not len(cells):
        return {'cells': 0}
    d = world.distance(cells)
    floor = min(world.planes) if world.planes else float(cells[:, 2].min())
    stray = d > STRAY_M
    covered = None
    if len(world.walls):
        near = cKDTree(cells).query(world.walls, distance_upper_bound=0.3)[0]
        covered = float(np.mean(np.isfinite(near)))
    return {
        'cells': int(len(cells)),
        'within_0.25m': round(float(np.mean(d <= GOOD_M)), 4),
        'stray_over_0.5m': round(float(np.mean(stray)), 4),
        'stray_below_floor': int(np.sum(stray & (cells[:, 2] < floor - STRAY_M))),
        'stray_above_walls': int(np.sum(stray & (cells[:, 2] > world.top + STRAY_M))),
        'stray_in_rooms': int(np.sum(stray & (cells[:, 2] >= floor - STRAY_M)
                                     & (cells[:, 2] <= world.top + STRAY_M))),
        'distance_p50_m': round(float(np.percentile(d, 50)), 3),
        'distance_p95_m': round(float(np.percentile(d, 95)), 3),
        'distance_max_m': round(float(d.max()), 3),
        'wall_coverage': None if covered is None else round(covered, 4),
    }


def score_poses(times, estimated, truth_times, truth):
    """Return position error statistics of estimated positions against interpolated truth."""
    times, estimated = np.asarray(times, float), np.asarray(estimated, float).reshape((-1, 3))
    truth_times, truth = np.asarray(truth_times, float), np.asarray(truth, float).reshape((-1, 3))
    keep = (times >= truth_times[0]) & (times <= truth_times[-1])
    times, estimated = times[keep], estimated[keep]
    if not len(times):
        return {'poses': 0}, np.empty(0), np.empty(0)
    reference = np.column_stack([np.interp(times, truth_times, truth[:, i]) for i in range(3)])
    error = np.linalg.norm(estimated - reference, axis=1)
    vertical = np.abs(estimated[:, 2] - reference[:, 2])
    return {
        'poses': int(len(times)),
        'position_rmse_m': round(float(np.sqrt(np.mean(error ** 2))), 3),
        'position_max_m': round(float(error.max()), 3),
        'position_final_m': round(float(error[-1]), 3),
        'vertical_max_m': round(float(vertical.max()), 3),
    }, times, error


def attitude_errors(times, q_estimated, truth_times, q_truth, world_rotation):
    """Return the angle [deg] between estimated (map frame) and true attitude at each time."""
    times, truth_times = np.asarray(times, float), np.asarray(truth_times, float)
    if not len(times) or not len(truth_times):
        return np.empty(0)
    nearest = np.clip(np.searchsorted(truth_times, times), 0, len(truth_times) - 1)
    estimated = Rotation.from_matrix(world_rotation) * Rotation.from_quat(q_estimated)
    truth = Rotation.from_quat(np.asarray(q_truth)[nearest])
    return np.degrees((truth.inv() * estimated).magnitude())


def read_bag(bag_path, topics):
    """Return {topic: [(stamp_seconds, message), ...]} for the given topics of a bag."""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag_path), storage_id=''),
                rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    reader.set_filter(rosbag2_py.StorageFilter(topics=[t for t in topics if t in types]))
    out = {t: [] for t in topics}
    while reader.has_next():
        topic, data, _ = reader.read_next()
        message = deserialize_message(data, get_message(types[topic]))
        header = getattr(message, 'header', None)
        if header is None and getattr(message, 'transforms', None):  # tf2_msgs/TFMessage
            header = message.transforms[0].header
        stamp = 0.0 if header is None else header.stamp.sec + header.stamp.nanosec * 1e-9
        out[topic].append((stamp, message))
    return out


def odometry_arrays(entries):
    """Return (times, positions, quaternions xyzw) of Odometry messages."""
    times = np.array([t for t, _ in entries])
    position = np.array([[m.pose.pose.position.x, m.pose.pose.position.y, m.pose.pose.position.z]
                         for _, m in entries]).reshape((-1, 3))
    orientation = np.array([[m.pose.pose.orientation.x, m.pose.pose.orientation.y,
                             m.pose.pose.orientation.z, m.pose.pose.orientation.w]
                            for _, m in entries]).reshape((-1, 4))
    return times, position, orientation


def world_from_map(slam, truth):
    """
    Return world_T_map: the yaw and offset that best fit the SLAM path to the true one.

    Both frames are levelled by gravity, so only yaw and translation are fitted (least squares
    over the whole path, as trajectory benchmarks do). Aligning on the first pose alone carried
    that pose's 1-2 degree attitude error 20 m out to room 3 as a 0.35 m height error.
    """
    t_slam, p_slam = slam[0], slam[1]
    t_true, p_true = truth[0], truth[1]
    keep = (t_slam >= t_true[0]) & (t_slam <= t_true[-1])
    source = p_slam[keep]
    target = np.column_stack([np.interp(t_slam[keep], t_true, p_true[:, i]) for i in range(3)])
    if len(source) < 2:
        raise ValueError('too few SLAM poses overlap the ground truth')
    mean_s, mean_t = source.mean(axis=0), target.mean(axis=0)
    a, b = source[:, :2] - mean_s[:2], target[:, :2] - mean_t[:2]
    yaw = math.atan2(np.sum(a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0]),
                     np.sum(a[:, 0] * b[:, 0] + a[:, 1] * b[:, 1]))
    result = np.eye(4)
    result[:3, :3] = Rotation.from_euler('z', yaw).as_matrix()
    result[:3, 3] = mean_t - result[:3, :3] @ mean_s
    return result


def plot(path, world, cells, distance, truth_xy, slam_xy, times, error, title):
    """Write a top-down map coloured by error, and the position error over time."""
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    figure, (top, err) = plt.subplots(
        1, 2, figsize=(15, 7), gridspec_kw={'width_ratios': [1.6, 1]})
    walls = world.solid[(world.solid[:, 2] > 0.3) & (world.solid[:, 2] < 2.7)]
    top.scatter(walls[:, 0], walls[:, 1], s=0.2, c='0.75', label='true walls')
    for limit, colour, label in ((GOOD_M, 'tab:green', f'cell ≤{GOOD_M} m'),
                                 (STRAY_M, 'tab:orange', f'cell ≤{STRAY_M} m'),
                                 (np.inf, 'tab:red', f'cell >{STRAY_M} m')):
        lower = {GOOD_M: -1, STRAY_M: GOOD_M, np.inf: STRAY_M}[limit]
        pick = (distance > lower) & (distance <= limit) & (cells[:, 2] > 0.3)
        top.scatter(cells[pick, 0], cells[pick, 1], s=2, c=colour, label=f'{label} ({pick.sum()})')
    top.plot(truth_xy[:, 0], truth_xy[:, 1], 'k-', lw=1, label='true path')
    top.plot(slam_xy[:, 0], slam_xy[:, 1], 'b--', lw=1, label='SLAM path')
    top.set_aspect('equal')
    top.legend(loc='upper left', fontsize=7, markerscale=4)
    top.set_title(f'{title}: occupied cells above 0.3 m, top-down')
    err.plot(times - times[0] if len(times) else times, error)
    err.set_xlabel('time [s]')
    err.set_ylabel('SLAM position error [m]')
    err.grid(True)
    figure.tight_layout()
    figure.savefig(path, dpi=110)
    plt.close(figure)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[1])
    parser.add_argument('--bag', type=Path, required=True)
    parser.add_argument('--world', type=Path, required=True)
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--drone', default='drone1')
    parser.add_argument('--cells-topic', default='/octomap_point_cloud_centers')
    parser.add_argument('--title', default='SLAM map')
    parser.add_argument('--pose-topic', default=None,
                        help='default /mission_planner/<drone>/slam_pose')
    parser.add_argument('--truth-topic', default=None, help='default /<drone>/ground_truth/odom')
    args = parser.parse_args(argv)
    from sensor_msgs_py import point_cloud2

    pose_topic = args.pose_topic or f'/mission_planner/{args.drone}/slam_pose'
    truth_topic = args.truth_topic or f'/{args.drone}/ground_truth/odom'
    data = read_bag(args.bag, [pose_topic, truth_topic, args.cells_topic])
    if not data[pose_topic] or not data[truth_topic] or not data[args.cells_topic]:
        counts = {t: len(v) for t, v in data.items()}
        raise SystemExit(f'bag lacks data: {counts}')
    slam, truth = odometry_arrays(data[pose_topic]), odometry_arrays(data[truth_topic])
    world_map = world_from_map(slam, truth)
    world = World(args.world)
    cells = point_cloud2.read_points_numpy(
        data[args.cells_topic][-1][1], field_names=('x', 'y', 'z'))
    cells = transform(np.asarray(cells, dtype=float).reshape((-1, 3)), world_map)
    slam_world = transform(slam[1], world_map)
    pose_score, times, error = score_poses(slam[0], slam_world, truth[0], truth[1])
    attitude = attitude_errors(slam[0], slam[2], truth[0], truth[2], world_map[:3, :3])
    if len(attitude):
        pose_score['attitude_max_deg'] = round(float(attitude.max()), 2)
        pose_score['attitude_p95_deg'] = round(float(np.percentile(attitude, 95)), 2)
    score = {'map': score_cells(world, cells), 'poses': pose_score,
             'world_T_map_xyz': np.round(world_map[:3, 3], 3).tolist()}
    args.out.mkdir(parents=True, exist_ok=True)
    (args.out / 'score.json').write_text(json.dumps(score, indent=2))
    plot(args.out / 'map_quality.png', world, cells, world.distance(cells), truth[1], slam_world,
         times, error, args.title)
    print(json.dumps(score, indent=2))


if __name__ == '__main__':
    main()
