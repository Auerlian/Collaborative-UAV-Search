"""Score a manually flown baseline run with the same target rule as the autonomous mission.

    python3 manual_baseline.py --world world.sdf --out mission_runs/baselines/<run> --pilot alex

Runs beside manual_pilot.py (run_manual_baseline.py starts both). There is no SLAM in a manual run: the person
flies from the camera. So the drone's pose comes from the simulator (/evaluation/drone_1/ground_truth), and the
detector's boxes (/mission_live/detections) are confirmed with the autonomous mission's TargetMap: 3 sightings from
2 viewpoints 1 m apart with mean confidence 0.6. Two checks of the mission's are left out, because they need the
SLAM map: that the floor point has been seen empty by the lidar, and that no mapped wall blocks the view. With the
true pose instead of a SLAM estimate, a box is placed at least as accurately as in the mission.

The clock is simulation time and starts at take-off (the drone first above 0.7 m, as CrashWatch counts airborne).
The run ends when every target is confirmed, the drone crashes (CrashWatch), or --time-limit passes. Results go to
<out>/baseline.json, rewritten every second. /manual_baseline/status tells the pilot's window how many targets are
confirmed, never where the true targets are.
"""
from __future__ import annotations

import argparse
from collections import deque
import hashlib
import json
import math
from pathlib import Path
import threading
import time
from types import SimpleNamespace

from mission_flight import CrashWatch
from target_map import TargetMap, camera_from_sdf

ROOT = Path(__file__).resolve().parent
DRONE = 'drone1'
AIRBORNE_M = 0.7               # CrashWatch's airborne height: the clock starts here
POSE_MATCH_S = 1.0             # a detection needs a pose this close in time (RosTransport.pose_at)
POSE_TOPIC = '/evaluation/drone_1/ground_truth'   # Gazebo's pose of drone_1, in the world frame the targets use
STATUS_TOPIC = '/manual_baseline/status'


class ScoreKeeper:
    """Everything except ROS: poses, targets, crash and timing. Times are simulation seconds."""

    def __init__(self, camera: dict | None, truth: list, targets_total: int, time_limit_s: float):
        self.targets = TargetMap(camera, truth)       # truth only marks which true target a confirmed one matches
        self.targets_total = int(targets_total)
        self.time_limit_s = float(time_limit_s)
        self.lock = threading.Lock()
        self.history = deque(maxlen=600)              # (t, x, y, z, yaw), world frame
        self.drone = SimpleNamespace(crashed=False, airborne=False, tilted_since=None, low_since=None)
        self.tilt_deg = None
        self.takeoff_t = self.takeoff_wall = None
        self.end_t = self.end_wall = None
        self.outcome = None                           # 'all found', 'crashed', 'time limit'
        self.crash = None
        self.path_m = 0.0
        self.max_speed = 0.0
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

    def on_detections(self, t: float, boxes, width: int, height: int) -> None:
        """One detector frame (as ExploreRunner.on_detections). Sightings after the run has ended do not count."""
        pose = self.pose_at(t)
        if self.drone.crashed or pose is None or self.outcome is not None:
            return
        before = self.targets.summary()['found_count']
        for box in boxes:
            self.targets.add(DRONE, t, pose, box, width, height)
        found = self.targets.summary()
        if found['found_count'] > before:
            xy = found['found'][-1]['xy']
            self.note(t, f'confirmed target {found["found_count"]} of {self.targets_total} at ({xy[0]:.1f}, {xy[1]:.1f})')

    def on_tilt(self, deg: float) -> None:
        self.tilt_deg = deg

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
        elif self.targets.summary()['found_count'] >= self.targets_total:
            last = max(t['confirmed_t'] for t in self.targets.summary()['found'])
            self.end(last, wall, 'all found', f'all {self.targets_total} targets confirmed')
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
        count = self.targets.summary()['found_count']
        return {'t': self.since_takeoff(self.end_t if self.end_t is not None else now), 'airborne': self.takeoff_t is not None,
                'found': count, 'total': self.targets_total, 'outcome': self.outcome, 'crash': self.crash,
                'time_limit_s': self.time_limit_s}

    def record(self, now: float, wall: float) -> dict:
        summary = self.targets.summary()
        found = [dict(t, t_from_takeoff=self.since_takeoff(t['confirmed_t'])) for t in summary['found']]
        end_wall = self.end_wall if self.end_wall is not None else wall
        sim = (self.end_t if self.end_t is not None else now) - self.takeoff_t if self.takeoff_t is not None else None
        real = end_wall - self.takeoff_wall if self.takeoff_wall is not None else None
        return {
            'outcome': self.outcome or ('flying' if self.takeoff_t is not None else 'waiting for take-off'),
            'targets_total': self.targets_total, 'found_count': summary['found_count'],
            'matched_count': summary['matched_count'], 'false_confirmations': summary['found_count'] - summary['matched_count'],
            'found': found, 'candidates': summary['candidates'],
            'time_to_all_s': self.since_takeoff(self.end_t) if self.outcome == 'all found' else None,
            'sim_s_since_takeoff': round(sim, 2) if sim is not None else None,
            'wall_s_since_takeoff': round(real, 2) if real is not None else None,
            'real_time_factor': round(sim / real, 3) if sim and real else None,
            'takeoff_sim_t': self.takeoff_t, 'end_sim_t': self.end_t,
            'path_m': round(self.path_m, 2), 'max_speed_mps': round(self.max_speed, 2), 'crash': self.crash,
            'notes': self.notes,
        }


def world_info(world: Path) -> tuple[list, dict]:
    """The true targets (for matching only) and what identifies the world."""
    from mission_live_feed import true_targets
    return true_targets(world), {'world': str(world), 'world_sha256': hashlib.sha256(world.read_bytes()).hexdigest()}


def write_json(path: Path, data: dict) -> None:
    tmp = path.with_suffix(path.suffix + '.tmp')
    tmp.write_text(json.dumps(data, indent=1, default=str))
    tmp.replace(path)


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('--world', type=Path, required=True)
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--pilot', required=True, help='who is flying (any label, e.g. an initial)')
    parser.add_argument('--time-limit', type=float, default=900.0, help='simulation seconds after take-off')
    parser.add_argument('--targets', type=int, default=None, help='hidden targets (default: count in --world)')
    parser.add_argument('--settings', default='{}', help='JSON of the run settings to keep with the result')
    args = parser.parse_args(argv)

    import rclpy
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import qos_profile_sensor_data
    from nav_msgs.msg import Odometry
    from std_msgs.msg import String
    from px4_msgs.msg import VehicleAttitude

    truth, identity = world_info(args.world)
    total = args.targets if args.targets is not None else len(truth)
    keeper = ScoreKeeper(camera_from_sdf(ROOT / 'drones' / 'drone_1.sdf'), truth, total, args.time_limit)
    args.out.mkdir(parents=True, exist_ok=True)
    header = {'kind': 'manual-baseline', 'pilot': args.pilot, 'drones': 1, 'time_limit_s': args.time_limit,
              'started_utc': time.strftime('%Y-%m-%dT%H:%M:%SZ', time.gmtime()), **identity,
              'settings': json.loads(args.settings)}

    rclpy.init()
    node = Node('manual_baseline', parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, True)])
    status_pub = node.create_publisher(String, STATUS_TOPIC, 10)

    def sim_now() -> float:
        return node.get_clock().now().nanoseconds * 1e-9

    def on_pose(msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        keeper.on_pose(stamp if stamp > 0 else sim_now(), p.x, p.y, p.z, yaw)

    def on_attitude(msg):
        w, x, y, z = (float(v) for v in msg.q)
        keeper.on_tilt(math.degrees(math.acos(max(-1.0, min(1.0, 1.0 - 2.0 * (x * x + y * y))))))

    def on_detections(msg):
        try:
            d = json.loads(msg.data)
        except ValueError:
            return
        if d.get('drone') == DRONE:
            keeper.on_detections(float(d.get('stamp', 0.0)), d.get('boxes', []), int(d.get('w', 0)), int(d.get('h', 0)))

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
    node.create_subscription(String, '/mission_live/detections', on_detections, 10)
    node.get_logger().info(f'scoring a manual baseline: {total} targets, pilot {args.pilot}, record {args.out}')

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
