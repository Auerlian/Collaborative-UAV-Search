"""Run the exploration mission with ROS 2 and the PX4 fleet.

    python3 room_mission_node.py --world world.sdf --drones 3 --out <folder>

The world file supplies the target count. The drones learn the building from their shared map.
"""
from __future__ import annotations

import argparse
from collections import deque
import json
import math
import os
from pathlib import Path
import sys
import threading
import time

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT))

import numpy as np  # noqa: E402
import rclpy  # noqa: E402
from rclpy.action import ActionClient  # noqa: E402
from rclpy.executors import MultiThreadedExecutor  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.parameter import Parameter  # noqa: E402
from rcl_interfaces.srv import SetParameters  # noqa: E402
from rclpy.qos import (qos_profile_sensor_data, QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile,  # noqa: E402
                       QoSReliabilityPolicy)
from custom_action_interfaces.action import TargetSetpointCoordinates  # noqa: E402
from px4_msgs.msg import VehicleAttitude, VehicleCommand, VehicleStatus  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402
from sensor_msgs.msg import CameraInfo, PointCloud2  # noqa: E402
from sensor_msgs_py import point_cloud2  # noqa: E402
from std_msgs.msg import String  # noqa: E402
from tf2_ros import Buffer, TransformException, TransformListener  # noqa: E402
GOAL_STATUS = {4: 'SUCCEEDED', 5: 'ABORTED', 6: 'ABORTED'}  # action_msgs GoalStatus: SUCCEEDED, CANCELED, ABORTED


class RosTransport:
    """The MissionRunner's view of the fleet, backed by ROS topics and drone_flight action clients."""

    def __init__(self, node: Node, fleet):
        self.node = node
        self.lock = threading.Lock()
        self.poses, self.cameras, self.results, self.clients = {}, {}, {}, {}
        self.handles, self.param_clients, self.tilts = {}, {}, {}
        self.history = {uav: deque(maxlen=300) for uav in fleet}   # (stamp s, x, y, z, yaw): detections' poses
        self.land_pubs, self.system_ids = {}, {}
        self.fleet = list(fleet)
        self._last_tf_stamp = {}
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, node)
        status_ver = int(getattr(VehicleStatus, 'MESSAGE_VERSION', 0) or 0)
        status_suffix = f'_v{status_ver}' if status_ver > 0 else ''
        cmd_ver = int(getattr(VehicleCommand, 'MESSAGE_VERSION', 0) or 0)
        cmd_suffix = f'_v{cmd_ver}' if cmd_ver > 0 else ''
        for index, uav in enumerate(fleet):
            n = uav.removeprefix('drone')
            self.system_ids[uav] = int(n)
            # PX4's own attitude: the runner takes a drone that tips over out of the mission (CrashWatch).
            px4 = f'/drone{n}/fmu'
            node.create_subscription(VehicleAttitude, f'{px4}/out/vehicle_attitude',
                                     lambda m, u=uav: self._attitude(u, m), qos_profile_sensor_data)
            # Landing: mission control's "landed" and the mission's end land the drone for real.
            node.create_subscription(VehicleStatus, f'{px4}/out/vehicle_status{status_suffix}',
                                     lambda m, u=uav, d_num=int(n): self.system_ids.__setitem__(
                                         u, int(getattr(m, 'system_id', 0) or d_num)),
                                     qos_profile_sensor_data)
            self.land_pubs[uav] = node.create_publisher(VehicleCommand, f'{px4}/in/vehicle_command{cmd_suffix}', 10)
            # camera_info comes with every frame and is tiny; subscribing to three image streams is wasted load.
            node.create_subscription(CameraInfo, f'/drone_{n}/camera_info', lambda m, u=uav: self._camera(u),
                                     qos_profile_sensor_data)
            self.clients[uav] = ActionClient(node, TargetSetpointCoordinates, f'/drone{n}/target_setpoint_coordinates')
            self.param_clients[uav] = node.create_client(SetParameters, f'/drone_flight_{n}/set_parameters')
        node.create_timer(0.05, self._poll_tf_poses)

    def _poll_tf_poses(self):
        for uav in self.fleet:
            try:
                tf = self.tf_buffer.lookup_transform('map', f'{uav}/base_link', rclpy.time.Time())
            except TransformException:
                continue
            stamp = tf.header.stamp.sec * 1_000_000_000 + tf.header.stamp.nanosec
            if stamp <= 0:
                stamp = self.node.get_clock().now().nanoseconds
            if self._last_tf_stamp.get(uav) == stamp:
                continue
            self._last_tf_stamp[uav] = stamp
            t, q = tf.transform.translation, tf.transform.rotation
            yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            with self.lock:
                self.poses[uav] = ((t.x, t.y, t.z), (q.x, q.y, q.z, q.w), stamp, time.monotonic())
                self.history[uav].append((stamp * 1e-9, t.x, t.y, t.z, yaw))

    def _pose(self, uav, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        stamp = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        with self.lock:
            self.poses[uav] = ((p.x, p.y, p.z), (q.x, q.y, q.z, q.w), stamp, time.monotonic())
            self.history[uav].append((stamp * 1e-9, p.x, p.y, p.z, yaw))

    def pose_at(self, uav, stamp_s):
        """The drone's own pose (x, y, z, yaw) closest to stamp_s, within 1 s, else None."""
        with self.lock:
            hist = list(self.history.get(uav, ()))
        if not hist:
            return None
        best = min(hist, key=lambda h: abs(h[0] - stamp_s))
        return best[1:] if abs(best[0] - stamp_s) <= 1.0 else None

    def _attitude(self, uav, msg):
        w, x, y, z = (float(v) for v in msg.q)
        # Angle between body down and world down: the (2, 2) element of the rotation, from the quaternion.
        cos_tilt = max(-1.0, min(1.0, 1.0 - 2.0 * (x * x + y * y)))
        with self.lock:
            self.tilts[uav] = (math.degrees(math.acos(cos_tilt)), time.monotonic())

    def land(self, uav):
        """Command PX4 to land where the drone is (AUTO_LAND); drone_flight's offboard stream no longer steers it."""
        msg = VehicleCommand()
        msg.timestamp = int(self.node.get_clock().now().nanoseconds / 1000)
        msg.command = VehicleCommand.VEHICLE_CMD_NAV_LAND
        msg.target_system = self.system_ids.get(uav, 0)
        msg.target_component, msg.source_system, msg.source_component = 1, 1, 1
        msg.from_external = True
        self.cancel(uav)
        for _ in range(3):
            self.land_pubs[uav].publish(msg)

    def tilt_deg(self, uav):
        """PX4's tilt of the drone from level in degrees, or None if not heard in the last second."""
        with self.lock:
            entry = self.tilts.get(uav)
        if entry is None or time.monotonic() - entry[1] > 1.0:
            return None
        return entry[0]

    def _camera(self, uav):
        with self.lock:
            self.cameras[uav] = time.monotonic()

    def pose(self, uav):
        with self.lock:
            entry = self.poses.get(uav)
        if entry is None:
            return None
        xyz, quat, stamp, received = entry
        return xyz, quat, stamp, time.monotonic() - received

    def camera_age(self, uav):
        with self.lock:
            seen = self.cameras.get(uav)
        return math.inf if seen is None else time.monotonic() - seen

    def send_goal(self, uav, xyz, yaw=None, direct=False, max_speed=0.0):
        goal = TargetSetpointCoordinates.Goal()
        goal.x, goal.y, goal.z = (float(v) for v in xyz)
        goal.use_yaw, goal.yaw, goal.direct = yaw is not None, float(yaw or 0.0), bool(direct)
        goal.max_speed = float(max_speed or 0.0)   # per leg (doors slow, searching, transit)
        with self.lock:
            self.results[uav] = None
            self.handles.pop(uav, None)  # Never cancel the handle from the previous leg.
        client = self.clients[uav]
        if not client.server_is_ready():
            with self.lock:
                self.results[uav] = 'REJECTED'   # navigator not up yet: retried like a stale-pose rejection
            return
        client.send_goal_async(goal).add_done_callback(lambda f, u=uav: self._accepted(u, f))

    def _accepted(self, uav, future):
        handle = future.result()
        if not handle.accepted:
            with self.lock:
                self.results[uav] = 'REJECTED'
            return
        with self.lock:
            self.handles[uav] = handle
        handle.get_result_async().add_done_callback(lambda f, u=uav: self._done(u, f))

    def _done(self, uav, future):
        with self.lock:
            self.results[uav] = GOAL_STATUS.get(future.result().status, 'ABORTED')

    def cancel(self, uav):
        """Stop the drone's current goal (drone_flight holds position)."""
        with self.lock:
            handle = self.handles.pop(uav, None)
        if handle is None:
            return False
        handle.cancel_goal_async()
        return True

    def set_max_speed(self, uav, mps):
        # Intentionally ignored: drone_flight uses its Bayesian-optimized adaptive speed equation.
        return

    def goal_result(self, uav):
        with self.lock:
            result = self.results.get(uav)
            if result is not None:
                self.results[uav] = None
        return result


class MissionNode(Node):
    def __init__(self, args):
        # Simulation time: Gazebo and PX4 run in lockstep, and under load the simulation ran at 0.26-0.43x real
        # time. On the wall clock, legs then "timed out" while flying normally, measured pace and the battery were a
        # third of the truth, and rooms failed (Gazebo deploys 2026-11-24). Timers run on it too.
        super().__init__('room_mission', parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.fleet = [f'drone{i}' for i in range(1, args.drones + 1)]
        self.transport = RosTransport(self, self.fleet)
        self.runner = self.explore_runner(args)
        self.started = False
        self.status_pub = self.create_publisher(String, '/room_mission/status', 10)
        self.create_timer(0.5, self.tick)
        self.last_notes = 0
        self.get_logger().info(f'mission {args.run_id}: exploration, {self.runner.targets_total} hidden targets, '
                               f'fleet {", ".join(self.fleet)}, record {args.out}')

    def explore_runner(self, args):
        """The exploration mission and its inputs: the SLAM map, the lidar scans and the detector's boxes."""
        from explore_runner import ExploreRunner
        from target_map import camera_from_sdf
        total = args.targets if args.targets is not None else count_targets(Path(args.world))
        runner = ExploreRunner(self.fleet, self.transport, run_id=args.run_id, out_dir=Path(args.out),
                               clock=self.sim_seconds, targets_total=total, full_search=args.full_search)
        runner.set_camera(camera_from_sdf(ROOT / 'drones' / 'drone_1.sdf'))     # the drone's own camera
        latched = QoSProfile(history=QoSHistoryPolicy.KEEP_LAST, depth=1, reliability=QoSReliabilityPolicy.RELIABLE,
                             durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(PointCloud2, '/octomap_point_cloud_centers', self.on_octomap, latched)
        from drone_measurements.msg import Keyframe
        self.create_subscription(Keyframe, '/keyframe_result', self.on_scan, 10)
        self.create_subscription(String, '/mission_live/detections', self.on_detections, 10)
        return runner

    def on_octomap(self, msg):
        cells = point_cloud2.read_points_numpy(msg, field_names=('x', 'y', 'z'))
        self.runner.on_octomap(np.asarray(cells, float).reshape(-1, 3))

    def on_scan(self, msg):
        """A lidar scan (base frame), placed with the drone's own pose at its stamp: its rays mark empty space."""
        if msg.robot_id not in self.fleet:
            return
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        pose = self.transport.pose_at(msg.robot_id, stamp)     # scans arrive late: not the current pose
        if pose is None:
            return
        px, py, pz, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        rotation = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])    # level: PX4 holds tilt under ~5 deg
        points = np.asarray(point_cloud2.read_points_numpy(msg.downsampled_cloud, field_names=('x', 'y', 'z')),
                            float).reshape(-1, 3)
        self.runner.on_scan((px, py), points @ rotation.T + np.array([px, py, pz]))

    def on_detections(self, msg):
        try:
            d = json.loads(msg.data)
        except ValueError:
            return
        uav = d.get('drone')
        if uav not in self.fleet:
            return
        stamp = float(d.get('stamp', 0.0))
        pose = self.transport.pose_at(uav, stamp)
        self.runner.on_detections(uav, stamp, pose, d.get('boxes', []), int(d.get('w', 0)), int(d.get('h', 0)))

    def sim_seconds(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def tick(self):
        if not self.started:
            if self.sim_seconds() <= 0.0:
                return                     # no /clock yet
            self.runner.t0 = self.sim_seconds()   # mission time starts with the simulation clock
            self.started = True
        self.runner.tick()
        summary = self.runner.summary()
        notes = self.runner.notes
        for note in notes[self.last_notes:]:
            self.get_logger().info(note['note'])
        self.last_notes = len(notes)
        self.status_pub.publish(String(data=json.dumps({k: summary[k] for k in ('t', 'finished', 'tasks')})))
        if self.runner.finished and not getattr(self, 'announced', False):
            self.announced = True
            t = summary['targets']
            self.get_logger().info(f'MISSION FINISHED: {t["found_count"]} of {t["total"]} targets found, '
                                   f'{summary["explore"]["searched_m2"]} m^2 searched. '
                                   'Stop the launch to end the simulation.')


def count_targets(world: Path) -> int:
    """How many targets are hidden: the one thing the exploration mission is told about the world."""
    import xml.etree.ElementTree as ET
    return sum(1 for m in ET.parse(world).getroot().iter('model') if m.get('name', '').startswith('target_'))


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--world', required=True)
    parser.add_argument('--drones', type=int, default=3)
    parser.add_argument('--run-id', default=time.strftime('mission-%Y%m%dT%H%M%S'))
    parser.add_argument('--out', default=None)
    parser.add_argument('--mode', choices=('explore',), default='explore', help=argparse.SUPPRESS)
    parser.add_argument('--full-search', action='store_true',
                        help='explore: search every reachable space instead of stopping when all targets are found')
    parser.add_argument('--targets', type=int, default=None, help='explore: hidden targets (default: count in --world)')
    args = parser.parse_args(argv)
    args.out = args.out or str(ROOT / 'mission_runs' / 'missions' / args.run_id)
    # Explicit domain: never inherit a value changed by an imported module (see room_mission.py).
    rclpy.init(domain_id=int(os.environ.get('ROS_DOMAIN_ID', '0')))
    node = MissionNode(args)
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.runner.write_record()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
