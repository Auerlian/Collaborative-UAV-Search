"""Score a manually flown baseline run: the pilot presses C when they see a target, and the simulator checks it.

    python3 manual_baseline.py --world world.sdf --out mission_runs/baselines/<run> --pilot P1

Runs beside manual_pilot.py (run_manual_baseline.py starts both). The person is the detector: there is no YOLO and no
SLAM. When the pilot presses C, the scorer looks at what a segmentation camera, mounted exactly where the drone's
camera is, saw over the last second. Every target is labelled in the world (label_targets), so the label map says
which targets were really in the picture and how many of their pixels were not hidden by walls or furniture. A
target counts as found if at least MIN_PIXELS of it were visible within TARGET_MAX_RANGE_M (the autonomous detector's
range). A press with no new target in view is recorded as a false claim.

The clock is simulation time and starts at take-off (the drone first above 0.7 m, as CrashWatch counts airborne).
The run ends when every target is found, the drone crashes (CrashWatch), or --time-limit passes. Results go to
<out>/baseline.json, rewritten every second. /manual_baseline/status tells the pilot's window how many targets are
found and what the last press found, never where the targets are.
"""
from __future__ import annotations

import argparse
from collections import deque
import copy
import hashlib
import json
import math
from pathlib import Path
import threading
import time
from types import SimpleNamespace
import xml.etree.ElementTree as ET

import numpy as np

from mission_flight import CrashWatch
from target_map import TARGET_HEIGHT_M, TARGET_MAX_RANGE_M

ROOT = Path(__file__).resolve().parent
DRONE = 'drone1'
AIRBORNE_M = 0.7               # CrashWatch's airborne height: the clock starts here
POSE_MATCH_S = 1.0             # a press needs a pose this close in time
POSE_TOPIC = '/evaluation/drone_1/ground_truth'   # Gazebo's pose of drone_1, in the world frame the targets use
STATUS_TOPIC = '/manual_baseline/status'
CLAIM_TOPIC = '/manual_baseline/claim'
SEGMENTATION_TOPIC = '/drone_1/target_check'      # Gazebo publishes <topic>/labels_map
LABELS_TOPIC = SEGMENTATION_TOPIC + '/labels_map'
CHECK_WIDTH, CHECK_HEIGHT, CHECK_RATE_HZ = 320, 240, 5   # half the pilot's 640x480, at the camera's 5 Hz
MIN_PIXELS = 30                # at 320x240: about 120 pixels of the pilot's view, roughly an 8 x 15 pixel figure
LOOKBACK_S = 1.0               # a press counts what the check camera saw in the second before it
LABEL_PLUGIN = {'filename': 'gz-sim-label-system', 'name': 'gz::sim::systems::Label'}


# ----- world and drone set-up (run_manual_baseline.py calls these) -----
def label_targets(world: Path) -> list[dict]:
    """Give every target_<n> model in the world its own segmentation label (1, 2, ...; 0 is background), in place.

    Returns the targets as [{'name', 'label', 'xyz'}]. The label system only tags the model for segmentation
    cameras; it changes nothing the drone's own camera or lidar see.
    """
    tree = ET.parse(world)
    truth = []
    for model in tree.getroot().iter('model'):
        name = model.get('name', '')
        if not name.startswith('target_'):
            continue
        label = len(truth) + 1
        for old in [p for p in model.findall('plugin') if p.get('name') == LABEL_PLUGIN['name']]:
            model.remove(old)
        ET.SubElement(ET.SubElement(model, 'plugin', LABEL_PLUGIN), 'label').text = str(label)
        pose = [float(v) for v in (model.findtext('pose') or '0 0 0 0 0 0').split()]
        truth.append({'name': name, 'label': label, 'xyz': [round(v, 3) for v in pose[:3]]})
    if len(truth) > 255:
        raise ValueError('more than 255 targets: labels are one byte')
    tree.write(world, encoding='unicode', xml_declaration=True)
    return truth


def labelled_targets(world: Path) -> list[dict]:
    """The targets label_targets labelled, read back from the world."""
    truth = []
    for model in ET.parse(world).getroot().iter('model'):
        plugin = next((p for p in model.findall('plugin') if p.get('name') == LABEL_PLUGIN['name']), None)
        if model.get('name', '').startswith('target_') and plugin is not None:
            pose = [float(v) for v in (model.findtext('pose') or '0 0 0').split()]
            truth.append({'name': model.get('name'), 'label': int(plugin.findtext('label')), 'xyz': pose[:3]})
    return truth


def add_check_camera(model_in: Path, model_out: Path) -> None:
    """Copy the drone model with a semantic segmentation camera beside its rgbcam: same mount, same field of view."""
    tree = ET.parse(model_in)
    rgb = tree.getroot().find(".//sensor[@name='rgbcam']")
    link = tree.getroot().find(".//link[@name='rgbcam_link']")
    if rgb is None or link is None:
        raise ValueError(f'{model_in} has no rgbcam sensor in rgbcam_link')
    sensor = ET.SubElement(link, 'sensor', {'name': 'target_check', 'type': 'segmentation'})
    ET.SubElement(sensor, 'pose').text = rgb.findtext('pose', '0 0 0 0 0 0')
    ET.SubElement(sensor, 'topic').text = SEGMENTATION_TOPIC
    ET.SubElement(sensor, 'update_rate').text = str(CHECK_RATE_HZ)
    camera = ET.SubElement(sensor, 'camera')
    ET.SubElement(camera, 'segmentation_type').text = 'semantic'
    ET.SubElement(camera, 'horizontal_fov').text = rgb.findtext('camera/horizontal_fov')
    image = ET.SubElement(camera, 'image')
    ET.SubElement(image, 'width').text = str(CHECK_WIDTH)
    ET.SubElement(image, 'height').text = str(CHECK_HEIGHT)
    clip = rgb.find('camera/clip')
    if clip is not None:
        camera.append(copy.deepcopy(clip))
    ET.SubElement(sensor, 'always_on').text = '1'
    ET.SubElement(sensor, 'visualize').text = 'false'
    model_out.parent.mkdir(parents=True, exist_ok=True)
    tree.write(model_out, encoding='unicode', xml_declaration=True)


def target_pixels(labels: np.ndarray) -> dict[int, int]:
    """Visible pixels of each label in an H x W label map, background (0) left out."""
    values, counts = np.unique(np.asarray(labels), return_counts=True)
    return {int(v): int(c) for v, c in zip(values, counts) if v != 0}


def labels_from_image(msg) -> np.ndarray:
    """Gazebo 8's semantic labels map, bridged as a 3-byte image: the label is byte 2 of each pixel (as the
    dataset exporter's decode_semantic_label_map found)."""
    raw = np.frombuffer(bytes(msg.data), np.uint8).reshape(msg.height, msg.step)
    return raw[:, :msg.width * 3].reshape(msg.height, msg.width, 3)[:, :, 2]


# ----- scoring -----
class ScoreKeeper:
    """Everything except ROS: poses, check frames, presses, crash and timing. Times are simulation seconds."""

    def __init__(self, truth: list, time_limit_s: float, min_pixels: int = MIN_PIXELS):
        self.truth = {t['label']: t for t in truth}
        self.targets_total = len(truth)
        self.time_limit_s = float(time_limit_s)
        self.min_pixels = int(min_pixels)
        self.lock = threading.Lock()
        self.history = deque(maxlen=600)              # (t, x, y, z, yaw), world frame
        self.frames = deque(maxlen=60)                # (t, {label: pixels}) from the check camera
        self.drone = SimpleNamespace(crashed=False, airborne=False, tilted_since=None, low_since=None)
        self.tilt_deg = None
        self.takeoff_t = self.takeoff_wall = None
        self.end_t = self.end_wall = None
        self.outcome = None                           # 'all found', 'crashed', 'time limit', 'stopped'
        self.crash = None
        self.path_m = 0.0
        self.max_speed = 0.0
        self.found = {}                               # label -> {name, t, pixels, distance_m}
        self.claims = []                              # every press, with what it found
        self.notes = []

    # ----- inputs -----
    def on_pose(self, t: float, x: float, y: float, z: float, yaw: float) -> None:
        with self.lock:
            if self.history:
                pt, px, py, pz, _ = self.history[-1]
                step = math.dist((px, py, pz), (x, y, z))
                if self.takeoff_t is not None and self.outcome is None:
                    self.path_m += step
                    if t - pt > 0.05:
                        self.max_speed = max(self.max_speed, step / (t - pt))
            self.history.append((t, x, y, z, yaw))

    def pose_at(self, t: float):
        """The pose (x, y, z, yaw) closest to t, within POSE_MATCH_S, else None."""
        with self.lock:
            hist = list(self.history)
        if not hist:
            return None
        best = min(hist, key=lambda h: abs(h[0] - t))
        return best[1:] if abs(best[0] - t) <= POSE_MATCH_S else None

    def latest(self):
        with self.lock:
            return self.history[-1] if self.history else None

    def on_labels(self, t: float, pixels: dict[int, int]) -> None:
        with self.lock:
            self.frames.append((t, pixels))

    def on_tilt(self, deg: float) -> None:
        self.tilt_deg = deg

    def distance(self, label: int, pose) -> float | None:
        if pose is None or label not in self.truth:
            return None
        x, y, z = self.truth[label]['xyz']
        return math.dist(pose[:3], (x, y, z + TARGET_HEIGHT_M / 2))

    def on_claim(self, t: float) -> dict:
        """The pilot pressed C at simulation time t: which targets were really in view?"""
        with self.lock:
            frames = [(ft, px) for ft, px in self.frames if t - LOOKBACK_S <= ft <= t + 0.05]
        claim = {'t': round(t, 3), 't_from_takeoff': self.since_takeoff(t), 'frames': len(frames)}
        if self.outcome is not None or self.takeoff_t is None:
            claim.update(result='ignored', text='Not flying: press ignored')
            self.claims.append(claim)
            return claim
        if not frames:
            claim.update(result='no check image', text='No check image yet: press again')
            self.claims.append(claim)
            return claim
        best = {}                                     # label -> (pixels, frame time), the best view in the window
        for ft, px in frames:
            for label, count in px.items():
                if label in self.truth and count > best.get(label, (0, None))[0]:
                    best[label] = (count, ft)
        seen, small = {}, {}
        for label, (count, ft) in best.items():
            reach = self.distance(label, self.pose_at(ft))
            if count >= self.min_pixels and reach is not None and reach <= TARGET_MAX_RANGE_M:
                seen[label] = (count, reach)
            else:
                small[label] = (count, reach)
        new = {k: v for k, v in seen.items() if k not in self.found}
        claim['visible'] = {self.truth[k]['name']: {'pixels': v[0], 'distance_m': round(v[1], 2)}
                            for k, v in seen.items()}
        claim['too_small'] = {self.truth[k]['name']: {'pixels': v[0], 'distance_m': None if v[1] is None
                                                      else round(v[1], 2)} for k, v in small.items()}
        if new:
            for label, (count, reach) in new.items():
                self.found[label] = {'name': self.truth[label]['name'], 't': t, 'pixels': count,
                                     'distance_m': round(reach, 2)}
            n = len(self.found)
            claim.update(result='found', targets=[self.truth[k]['name'] for k in new],
                         text=f'TARGET FOUND: {n} of {self.targets_total}')
            self.note(t, f'found {", ".join(claim["targets"])}: {n} of {self.targets_total}')
        elif seen:
            claim.update(result='already found', text='Already found that one')
        else:
            claim.update(result='false', text='No target there' + (': too small or far to count' if small else ''))
        self.claims.append(claim)
        return claim

    # ----- each tick -----
    def tick(self, now: float, wall: float) -> None:
        pose = self.latest()
        z = pose[3] if pose else None
        if self.takeoff_t is None and z is not None and z > AIRBORNE_M:
            self.takeoff_t, self.takeoff_wall = now, wall
            self.note(now, 'took off: the clock starts')
        if self.outcome is not None:
            return
        why = CrashWatch.check(self.drone, now, self.tilt_deg, z)
        if why:
            self.drone.crashed = True
            self.crash = why
            self.end(now, wall, 'crashed', why)
        elif self.targets_total and len(self.found) >= self.targets_total:
            self.end(max(f['t'] for f in self.found.values()), wall, 'all found',
                     f'all {self.targets_total} targets found')
        elif self.takeoff_t is not None and now - self.takeoff_t >= self.time_limit_s:
            self.end(now, wall, 'time limit', f'time limit of {self.time_limit_s:.0f} s reached')

    def end(self, t: float, wall: float, outcome: str, why: str) -> None:
        self.end_t, self.end_wall, self.outcome = t, wall, outcome
        self.note(t, f'run over: {why}')

    def note(self, t: float, text: str) -> None:
        self.notes.append({'t': round(t, 3), 'note': text})

    # ----- outputs -----
    def since_takeoff(self, t):
        return None if t is None or self.takeoff_t is None else round(t - self.takeoff_t, 2)

    def status(self, now: float) -> dict:
        """For the pilot's window: what the pilot is allowed to know."""
        last = self.claims[-1] if self.claims else None
        return {'t': self.since_takeoff(self.end_t if self.end_t is not None else now),
                'airborne': self.takeoff_t is not None, 'found': len(self.found), 'total': self.targets_total,
                'outcome': self.outcome, 'crash': self.crash, 'time_limit_s': self.time_limit_s,
                'claim': {'n': len(self.claims), 'text': last['text'], 'result': last['result']} if last else None}

    def record(self, now: float, wall: float) -> dict:
        found = sorted(({**f, 't_from_takeoff': self.since_takeoff(f['t'])} for f in self.found.values()),
                       key=lambda f: f['t'])
        end_wall = self.end_wall if self.end_wall is not None else wall
        sim = (self.end_t if self.end_t is not None else now) - self.takeoff_t if self.takeoff_t is not None else None
        real = end_wall - self.takeoff_wall if self.takeoff_wall is not None else None
        return {
            'outcome': self.outcome or ('flying' if self.takeoff_t is not None else 'waiting for take-off'),
            'targets_total': self.targets_total, 'found_count': len(self.found), 'found': found,
            'claims_count': sum(c['result'] in ('found', 'already found', 'false') for c in self.claims),
            'false_claims': sum(c['result'] == 'false' for c in self.claims),
            'time_to_all_s': self.since_takeoff(self.end_t) if self.outcome == 'all found' else None,
            'sim_s_since_takeoff': round(sim, 2) if sim is not None else None,
            'wall_s_since_takeoff': round(real, 2) if real is not None else None,
            'real_time_factor': round(sim / real, 3) if sim and real else None,
            'takeoff_sim_t': self.takeoff_t, 'end_sim_t': self.end_t,
            'path_m': round(self.path_m, 2), 'max_speed_mps': round(self.max_speed, 2), 'crash': self.crash,
            'rule': {'min_pixels': self.min_pixels, 'check_image': [CHECK_WIDTH, CHECK_HEIGHT],
                     'max_range_m': TARGET_MAX_RANGE_M, 'lookback_s': LOOKBACK_S},
            'claims': self.claims, 'notes': self.notes,
        }


def write_json(path: Path, data: dict) -> None:
    tmp = path.with_suffix(path.suffix + '.tmp')
    tmp.write_text(json.dumps(data, indent=1, default=str))
    tmp.replace(path)


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('--world', type=Path, required=True, help='the world with labelled targets (label_targets)')
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--pilot', required=True, help='who is flying (any label, e.g. an initial)')
    parser.add_argument('--time-limit', type=float, default=900.0, help='simulation seconds after take-off')
    parser.add_argument('--min-pixels', type=int, default=MIN_PIXELS, help='visible target pixels a press needs')
    parser.add_argument('--settings', default='{}', help='JSON of the run settings to keep with the result')
    args = parser.parse_args(argv)

    import rclpy
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import qos_profile_sensor_data
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Image
    from std_msgs.msg import String
    from px4_msgs.msg import VehicleAttitude

    truth = labelled_targets(args.world)
    if not truth:
        parser.error(f'{args.world} has no labelled targets: run label_targets on it first')
    keeper = ScoreKeeper(truth, args.time_limit, args.min_pixels)
    args.out.mkdir(parents=True, exist_ok=True)
    header = {'kind': 'manual-baseline', 'pilot': args.pilot, 'drones': 1, 'time_limit_s': args.time_limit,
              'started_utc': time.strftime('%Y-%m-%dT%H:%M:%SZ', time.gmtime()), 'world': str(args.world),
              'world_sha256': hashlib.sha256(args.world.read_bytes()).hexdigest(),
              'settings': json.loads(args.settings)}

    rclpy.init()
    node = Node('manual_baseline', parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, True)])
    status_pub = node.create_publisher(String, STATUS_TOPIC, 10)

    def sim_now() -> float:
        return node.get_clock().now().nanoseconds * 1e-9

    def stamp_of(msg) -> float:
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        return stamp if stamp > 0 else sim_now()

    def on_pose(msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        keeper.on_pose(stamp_of(msg), p.x, p.y, p.z, yaw)

    def on_attitude(msg):
        w, x, y, z = (float(v) for v in msg.q)
        keeper.on_tilt(math.degrees(math.acos(max(-1.0, min(1.0, 1.0 - 2.0 * (x * x + y * y))))))

    def on_labels(msg):
        keeper.on_labels(stamp_of(msg), target_pixels(labels_from_image(msg)))

    def on_claim(msg):
        try:
            t = float(json.loads(msg.data)['t'])
        except (ValueError, KeyError, TypeError):
            t = sim_now()
        claim = keeper.on_claim(t)
        node.get_logger().info(f'press at {t:.1f} s: {claim["text"]}')

    last_write = [0.0]

    def tick():
        now, wall = sim_now(), time.time()
        if now <= 0.0:
            return                                  # no /clock yet
        keeper.tick(now, wall)
        status_pub.publish(String(data=json.dumps(keeper.status(now))))
        if wall - last_write[0] >= 1.0 or keeper.outcome is not None:
            last_write[0] = wall
            write_json(args.out / 'baseline.json', {**header, **keeper.record(now, wall)})

    node.create_timer(0.2, tick)
    node.create_subscription(Odometry, POSE_TOPIC, on_pose, qos_profile_sensor_data)
    node.create_subscription(VehicleAttitude, f'/{DRONE}/fmu/out/vehicle_attitude', on_attitude, qos_profile_sensor_data)
    node.create_subscription(Image, LABELS_TOPIC, on_labels, qos_profile_sensor_data)
    node.create_subscription(String, CLAIM_TOPIC, on_claim, 10)
    node.get_logger().info(f'scoring a manual baseline: {len(truth)} targets, pilot {args.pilot}, record {args.out}')

    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        now = sim_now()
        if keeper.outcome is None and keeper.takeoff_t is not None:
            keeper.end(now, time.time(), 'stopped', 'stopped before the end')
        write_json(args.out / 'baseline.json', {**header, **keeper.record(now, time.time())})
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
