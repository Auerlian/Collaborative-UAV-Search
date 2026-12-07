"""Live feed for Mission Control's final demo, and its recording.

Runs beside room_mission_node.py in the Combined Mission launch (same ROS domain, simulation time) and writes,
into ``--out`` (mission_runs/missions/<run>/live/):

    world.json        static layers: rooms, walls and furniture, Fan's search grid, the true targets
    state.json        every 0.25 s: drones (Gazebo truth, navigation pose, speed, room, role, task, battery),
                      the mission's tasks and coverage, mission control (hazards, incidents), targets found
    octomap.json      the occupied cells the navigators avoid (the LiDAR OctoMap), when it changes
    cam_<n>.jpg       each drone's latest camera frame
    frames.jsonl      the recording: one state line every 0.5 s of simulation time
    octomap/<ms>.json and cams/<n>/<ms>.jpg   recorded map snapshots (every 5 s) and frames (1 Hz)

Targets are found by the team's chameleon YOLO detector (mission_target_detector.py publishes its boxes on
/mission_live/detections). This node places each box on the floor from the drone's navigation pose and the
camera mount, merges sightings within 1 m into one target, and confirms a target seen twice. The true target
positions are kept only to say whether a confirmed target matches one (a check for the demo, not an input).

    python3 mission_live_feed.py --world world.sdf --drones 3 --out <dir> --mission <mission.json>
"""
from __future__ import annotations

import argparse
from collections import deque
import json
import math
import os
from pathlib import Path
import threading
import time
import xml.etree.ElementTree as ET

import numpy as np

from target_map import attitude, camera_from_sdf, OCTOMAP_STEP_M, pose_between, TARGET_MATCH_M, TargetMap  # noqa: F401,E501  (TargetMap is also imported from here by tests)

STATE_PERIOD_S = 0.25          # wall seconds between state.json writes
RECORD_PERIOD_S = 0.5          # simulation seconds between recorded state lines
CAMERA_RECORD_PERIOD_S = 1.0   # simulation seconds between recorded camera frames per drone
OCTOMAP_RECORD_PERIOD_S = 5.0  # simulation seconds between recorded OctoMap snapshots
CAMERA_WIDTH = 480             # recorded and served frames are scaled to this width
SPEED_WINDOW_S = 1.0


def write_atomic(path: Path, data: bytes) -> None:
    tmp = path.with_name(path.name + '.tmp')
    tmp.write_bytes(data)
    os.replace(tmp, path)


def yaw_of(q) -> float:
    x, y, z, w = q
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def true_targets(world: Path) -> list:
    """The generator's targets (models target_<n>) and their positions, from the SDF."""
    out = []
    root = ET.parse(world).getroot()
    for model in root.iter('model'):
        name = model.get('name', '')
        if not name.startswith('target_'):
            continue
        pose = [float(v) for v in (model.findtext('pose') or '0 0 0 0 0 0').split()]
        out.append({'name': name, 'xy': [round(pose[0], 2), round(pose[1], 2)]})
    return out


def mission_targets(found: dict | None, truth: list) -> dict | None:
    """The mission's own confirmed targets (exploration mode), each marked with the true target it matches, for the
    display only: the mission never sees the true positions."""
    if not found:
        return None
    out = dict(found)
    out['found'] = []
    for t in found.get('found', []):
        match = min(truth, key=lambda r: math.dist(r['xy'], t['xy']), default=None)
        out['found'].append({**t, 'matches': match['name'] if match and math.dist(match['xy'], t['xy']) <= TARGET_MATCH_M
                             else None})
    out['matched_count'] = len({t['matches'] for t in out['found'] if t['matches']})
    return out


def confirmed_count(targets: dict | None) -> int:
    """How many targets a live state shows confirmed."""
    return sum(1 for t in ((targets or {}).get('found') or []) if isinstance(t, dict) and t.get('confirmed'))


def world_layers(world: Path, drones: int) -> dict:
    """Static layers for the five views, from the same map the mission plans on (Fan's GeneratedRegionMap)."""
    import room_mission as rm
    grid = rm.load_world(world)
    rooms = rm.Rooms(grid)
    regions = []
    for rid in sorted(grid.regions):
        info = grid.regions[rid]
        regions.append({'id': int(rid), 'label': rooms.label(rid), 'type': str(info['type']),
                        'bounds': [[round(float(v), 3) for v in corner] for corner in info['bounds']],
                        'doors': [{'to': int(d['to']), 'xy': [round(float(v), 3) for v in d['xy']]}
                                  for d in info.get('doorways', [])]})
    boxes = [[round(float(v), 3) for v in (*lo, *hi)] for lo, hi in grid.boxes]
    # Fan's search grid at the search height: one cell per (i, j) in the layer around the search altitude.
    layer = int(np.argmin([abs((lo + hi) / 2 - rm.SEARCH_ALTITUDE_M) for lo, hi in grid.layers]))
    pick = grid.indices[:, 2] == layer
    nx, ny = int(grid.shape[0]), int(grid.shape[1])
    room_of = np.full((nx, ny), -1, int)
    occupied = np.zeros((nx, ny), bool)
    ij = grid.indices[pick][:, :2]
    room_of[ij[:, 0], ij[:, 1]] = grid.ids[pick]
    occupied[ij[:, 0], ij[:, 1]] = grid.occupied[pick]
    return {
        'schema': 'mission-live-world-v1',
        'world': str(world), 'drones': [f'drone{n + 1}' for n in range(drones)],
        'regions': regions, 'boxes': boxes, 'ceiling_z': float(grid.ceiling_z),
        'search_altitude_m': rm.SEARCH_ALTITUDE_M,
        'grid': {'origin': [round(float(v), 3) for v in grid.origin], 'step': float(grid.step), 'shape': [nx, ny],
                 'layer_m': [float(v) for v in grid.layers[layer]],
                 # row-major over i (x) then j (y); -1 outside every room
                 'room': room_of.reshape(-1).tolist(), 'occupied': occupied.reshape(-1).astype(int).tolist()},
        # The camera of the drone that flies (px4_demo/drone.sdf, 1.2 rad), not the planning model's (Fan's map
        # uses runtime_project/drone.sdf): with the planning model's focal length targets were placed ~20% off.
        'camera': camera_from_sdf(Path(__file__).resolve().parent / 'drones' / 'drone_1.sdf'),
        'targets': true_targets(world),
        'spawn': [round(float(v), 3) for v in grid.spawn],
    }


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('--world', default='world.sdf')
    parser.add_argument('--drones', type=int, default=3)
    parser.add_argument('--out', required=True)
    parser.add_argument('--mission', default='', help="room_mission_node's mission.json")
    args = parser.parse_args(argv)

    import cv2
    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy, qos_profile_sensor_data
    from sensor_msgs.msg import Image
    from std_msgs.msg import String
    from visualization_msgs.msg import MarkerArray

    out = Path(args.out)
    for sub in ('octomap', 'cams', 'explore'):
        (out / sub).mkdir(parents=True, exist_ok=True)
    names = [f'drone{n + 1}' for n in range(args.drones)]
    world = world_layers(Path(args.world), args.drones)
    write_atomic(out / 'world.json', json.dumps(world, separators=(',', ':')).encode())
    targets = TargetMap(world['camera'], world['targets'])
    regions = [(r['id'], r['label'], r['bounds']) for r in world['regions']]

    def room_at(xy):
        for rid, label, ((x0, y0), (x1, y1)) in regions:
            if x0 <= xy[0] < x1 and y0 <= xy[1] < y1:
                return rid, label
        return None, None

    rclpy.init()
    node = Node('mission_live_feed', parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, True)])
    lock = threading.Lock()
    truth, nav, history, nav_history = {}, {}, {n: deque() for n in names}, {n: deque(maxlen=200) for n in names}
    detections, cam_t, last_cam_record = {}, {}, {}
    octo = {'points': None, 'version': 0, 'changed': False, 'recorded_t': -1e9}

    def sim_now() -> float:
        return node.get_clock().now().nanoseconds * 1e-9

    def stamp_s(header) -> float:
        return header.stamp.sec + header.stamp.nanosec * 1e-9

    def on_truth(msg, name):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        t = stamp_s(msg.header) or sim_now()
        with lock:
            truth[name] = (p.x, p.y, p.z, yaw_of((q.x, q.y, q.z, q.w)))
            h = history[name]
            h.append((t, p.x, p.y, p.z))
            while h and t - h[0][0] > SPEED_WINDOW_S * 3:
                h.popleft()

    def on_nav(msg, name):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        pose = (p.x, p.y, p.z, yaw_of((q.x, q.y, q.z, q.w)))
        with lock:
            nav[name] = pose
            nav_history[name].append((stamp_s(msg.header) or sim_now(), pose + attitude((q.x, q.y, q.z, q.w))[1:]))

    def on_image(msg, name):
        if msg.encoding not in ('rgb8', 'bgr8') or not msg.width:
            return
        frame = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :msg.width * 3]
        frame = frame.reshape(msg.height, msg.width, 3)
        if msg.encoding == 'rgb8':
            frame = frame[:, :, ::-1]
        scale = CAMERA_WIDTH / msg.width
        small = cv2.resize(frame, (CAMERA_WIDTH, int(round(msg.height * scale))), interpolation=cv2.INTER_AREA)
        ok, jpg = cv2.imencode('.jpg', small, [cv2.IMWRITE_JPEG_QUALITY, 72])
        if not ok:
            return
        t = stamp_s(msg.header) or sim_now()
        write_atomic(out / f'cam_{name}.jpg', jpg.tobytes())
        with lock:
            cam_t[name] = round(t, 2)
            record = t - last_cam_record.get(name, -1e9) >= CAMERA_RECORD_PERIOD_S
            if record:
                last_cam_record[name] = t
        if record:
            folder = out / 'cams' / name
            folder.mkdir(exist_ok=True)
            (folder / f'{int(t * 1000)}.jpg').write_bytes(jpg.tobytes())

    def on_octomap(msg):
        pts = [(p.x, p.y, p.z) for m in msg.markers if m.ns == 'map' for p in m.points]
        if not pts:
            pts = [(p.x, p.y, p.z) for m in msg.markers for p in m.points]
        cells = np.unique(np.round(np.asarray(pts, float).reshape(-1, 3) / OCTOMAP_STEP_M).astype(np.int32), axis=0)
        with lock:
            octo['points'] = cells
            octo['version'] += 1
            octo['changed'] = True
            targets.set_occupancy(cells)

    def pose_at(name, t):
        """The navigation pose (x, y, z, yaw, roll, pitch) at t (the drone's own estimate, not Gazebo truth)."""
        return pose_between([(s, *p) for s, p in nav_history[name]], t)

    def on_detections(msg):
        try:
            d = json.loads(msg.data)
        except ValueError:
            return
        name = d.get('drone')
        if name not in names:
            return
        with lock:
            detections[name] = d
            pose = pose_at(name, float(d.get('stamp', 0.0)))
            if pose is not None:
                for box in d.get('boxes', []):
                    targets.add(name, float(d.get('stamp', 0.0)), pose, box, int(d.get('w', 0)), int(d.get('h', 0)))

    from tf2_ros import Buffer, TransformException, TransformListener

    tf_buf = Buffer()
    TransformListener(tf_buf, node)
    last_tf_ns = {}

    def poll_slam_tf():
        for name in names:
            try:
                tf = tf_buf.lookup_transform('map', f'{name}/base_link', rclpy.time.Time())
            except TransformException:
                continue
            stamp_ns = tf.header.stamp.sec * 1_000_000_000 + tf.header.stamp.nanosec
            if last_tf_ns.get(name) == stamp_ns and stamp_ns > 0:
                continue
            last_tf_ns[name] = stamp_ns
            t_tr, q = tf.transform.translation, tf.transform.rotation
            pose = (t_tr.x, t_tr.y, t_tr.z, yaw_of((q.x, q.y, q.z, q.w)))
            t_s = (stamp_ns * 1e-9) if stamp_ns > 0 else sim_now()
            with lock:
                nav[name] = pose
                nav_history[name].append((t_s, pose + attitude((q.x, q.y, q.z, q.w))[1:]))

    node.create_timer(0.05, poll_slam_tf)
    for n, name in enumerate(names, start=1):
        node.create_subscription(Odometry, f'/evaluation/drone_{n}/ground_truth',
                                 lambda m, name=name: on_truth(m, name), qos_profile_sensor_data)
        node.create_subscription(Image, f'/drone_{n}/image', lambda m, name=name: on_image(m, name),
                                 qos_profile_sensor_data)
    latched = QoSProfile(history=QoSHistoryPolicy.KEEP_LAST, depth=1, reliability=QoSReliabilityPolicy.RELIABLE,
                         durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(MarkerArray, '/occupied_cells_vis_array', on_octomap, latched)
    node.create_subscription(String, '/mission_live/detections', on_detections, 10)
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()

    def speed(name):
        h = history[name]
        if len(h) < 2:
            return 0.0
        t1, *p1 = h[-1]
        older = [item for item in h if t1 - item[0] >= SPEED_WINDOW_S]
        t0, *p0 = older[-1] if older else h[0]
        return math.dist(p1[:2], p0[:2]) / (t1 - t0) if t1 > t0 else 0.0

    def read_mission():
        if not args.mission:
            return None
        try:
            return json.loads(Path(args.mission).read_text())
        except (OSError, ValueError):
            return None

    explore_src = Path(args.mission).with_name('explore.json') if args.mission else None
    explore_seen = {'mtime': None, 'recorded_t': -1e9}

    def copy_explore(now):
        """The exploration mission's map of what the drones have seen (explore.json): served, and recorded."""
        try:
            mtime = explore_src.stat().st_mtime if explore_src else None
        except OSError:
            return
        if mtime is None or mtime == explore_seen['mtime']:
            return
        explore_seen['mtime'] = mtime
        try:
            data = explore_src.read_bytes()
        except OSError:
            return
        write_atomic(out / 'explore.json', data)
        if now - explore_seen['recorded_t'] >= OCTOMAP_RECORD_PERIOD_S:
            explore_seen['recorded_t'] = now
            (out / 'explore' / f'{int(now * 1000)}.json').write_bytes(data)

    frames = open(out / 'frames.jsonl', 'a', buffering=1)
    snapshot_stop = threading.Event()
    if args.mission:
        try:
            from task_map_snapshots import watch as watch_task_snapshots
            threading.Thread(target=watch_task_snapshots, args=(Path(args.mission).parent, snapshot_stop),
                             daemon=True, name='task-map-snapshots').start()
        except ImportError as error:
            node.get_logger().warning(f'Task-map snapshots unavailable: {error}')
    last_record = -1e9
    last_key = (False, 0)
    started = time.time()
    node.get_logger().info(f'live feed for {", ".join(names)} -> {out}')
    try:
        while rclpy.ok():
            time.sleep(STATE_PERIOD_S)
            now = sim_now()
            mission = read_mission() or {}
            mc = mission.get('mission_control') or {}
            labels = {t['task']: t['label'] for t in mission.get('tasks', [])}
            with lock:
                drones = {}
                for name in names:
                    g, p = truth.get(name), nav.get(name)
                    where = g or p
                    rid, label = room_at(where[:2]) if where else (None, None)
                    md = (mission.get('drones') or {}).get(name) or {}
                    cd = (mc.get('drones') or {}).get(name) or {}
                    state = cd.get('state')
                    if md.get('crashed'):
                        state = 'lost'
                    elif md.get('landed'):
                        state = 'landed'
                    elif state is None and md.get('airborne'):
                        state = 'flying'
                    drones[name] = {
                        'truth': [round(v, 3) for v in g] if g else None,
                        'nav': [round(v, 3) for v in p] if p else None,
                        'speed': round(speed(name), 3),
                        'room': rid, 'room_label': label,
                        'task': md.get('task'), 'task_label': labels.get(md.get('task')),
                        'job': md.get('job'), 'leg': md.get('leg'), 'legs': md.get('legs'), 'goal': md.get('goal'),
                        'role': md.get('role') or cd.get('role'), 'profile': cd.get('profile_name'), 'battery': cd.get('battery'),
                        'state': state,
                        # the mapped risk zone it is in, and what mission control allows on its leg
                        'zone': md.get('zone'), 'zone_level': md.get('zone_level'), 'leg_speed': md.get('leg_speed'),
                        'altitude': md.get('altitude'), 'leg_zones': md.get('leg_zones'),
                        # Mission Control's drone controls: sent home by hand, and who it is waiting for
                        'recalled': bool(md.get('recalled')), 'waiting_for': md.get('waiting_for'),
                        'wait_context': md.get('wait_context'),
                        'loc_lost': bool(md.get('loc_lost')),
                    }
                state = {
                    'schema': 'mission-live-v1', 'sim_t': round(now, 2), 'wall': round(time.time(), 2),
                    'uptime_s': round(time.time() - started, 1),
                    'mission_t': mission.get('t'), 'run_id': mission.get('run_id'),
                    'finished': bool(mission.get('finished')),
                    'drones': drones, 'tasks': mission.get('tasks', []),
                    'hazards': mc.get('hazards', {}), 'revealed': mc.get('revealed', []),
                    'incidents': mc.get('incidents', []), 'decisions': (mc.get('decisions') or [])[-12:],
                    'notes': (mission.get('notes') or [])[-12:],
                    'targets': mission_targets(mission.get('targets'), world['targets']) or targets.summary(),
                    'mode': mission.get('mode', 'rooms'), 'phase': mission.get('phase'),
                    'full_search': mission.get('full_search'), 'explore': mission.get('explore'),
                    'frontiers': mission.get('frontiers'), 'risk': mission.get('risk'),
                    'explore_share': mission.get('explore_share'), 'work_m2': mission.get('work_m2'),
                    'detections': {k: {kk: v.get(kk) for kk in ('stamp', 'w', 'h', 'boxes', 'infer_ms')}
                                   for k, v in detections.items()},
                    'cameras': dict(cam_t), 'octomap_version': octo['version'],
                }
                cells = octo['points'] if octo['changed'] else None
                octo['changed'] = False
                record_octo = cells is not None and now - octo['recorded_t'] >= OCTOMAP_RECORD_PERIOD_S
                if record_octo:
                    octo['recorded_t'] = now
            raw = json.dumps(state, separators=(',', ':'), default=str).encode()
            write_atomic(out / 'state.json', raw)
            if cells is not None:
                octomap = json.dumps({'step': OCTOMAP_STEP_M, 'sim_t': round(now, 2), 'version': state['octomap_version'],
                                      'cells': cells.reshape(-1).tolist()}, separators=(',', ':')).encode()
                write_atomic(out / 'octomap.json', octomap)
                if record_octo:
                    (out / 'octomap' / f'{int(now * 1000)}.json').write_bytes(octomap)
            copy_explore(now)
            # A confirmation or the mission's end is recorded at once, not at the next 0.5 s: the mission ends the
            # moment its last target is confirmed, so that state came 0.45 s after the last frame and was never
            # recorded (seed 111, 7 Dec: the replay ended at 2/3 on a 3/3 run)
            key = (state['finished'], confirmed_count(state['targets']))
            if now > 0 and (now - last_record >= RECORD_PERIOD_S or key != last_key):
                last_record, last_key = now, key
                frames.write(raw.decode() + '\n')
    except KeyboardInterrupt:
        pass
    finally:
        snapshot_stop.set()
        frames.close()
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
