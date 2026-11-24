"""ROS 2 node: run a search mission on the PX4 + SLAM fleet.

    python3 room_mission_node.py --world world.sdf --drones 3 --mode explore [--full-search] --out <folder>
    python3 room_mission_node.py --world world.sdf --drones 3 --mode rooms --rooms all --out <folder>

--mode explore (explore_runner.py): the drones know nothing about the building but the number of hidden targets.
They explore it from their own SLAM map (/occupied_cells_vis_array's cloud /octomap_point_cloud_centers and the
/map_scan scans), search its floor with their cameras, and confirm targets from the chameleon detector's boxes
(/mission_live/detections). The mission ends when every target is found (or, with --full-search, when nothing is
left to explore or search). The world file is read only for the number of targets and, with a deployed fleet plan,
for the simulated environment's hazard rooms (which a drone learns on entering them).

--mode rooms (room_mission_runner.py, the earlier mission): room tasks and routes planned on the generated world.

Run with ROS Jazzy and the workspace sourced, in the Combined fleet's ROS domain. Per drone it uses
`/droneN/target_setpoint_coordinates` (drone_flight), `/mission_planner/droneN/slam_pose` and `/drone_N/camera_info`.
Publishes `/room_mission/coverage` (MarkerArray: blue = not yet seen, green = seen) and `/room_mission/status`.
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
from geometry_msgs.msg import Point  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402
from sensor_msgs.msg import CameraInfo, PointCloud2  # noqa: E402
from sensor_msgs_py import point_cloud2  # noqa: E402
from std_msgs.msg import ColorRGBA, String  # noqa: E402
from visualization_msgs.msg import Marker, MarkerArray  # noqa: E402

import room_mission as rm  # noqa: E402
from room_mission_runner import MissionRunner  # noqa: E402

SEEN = (0.14, 0.81, 0.43)       # Fan's rviz_visualizer PALETTE 'checked'
UNSEEN = (0.17, 0.49, 0.94)     # PALETTE 'unchecked'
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
        for index, uav in enumerate(fleet):
            n = uav.removeprefix('drone')
            # PX4's own attitude: the runner takes a drone that tips over out of the mission (CrashWatch).
            px4 = '/fmu' if index == 0 else f'/px4_{index}/fmu'
            node.create_subscription(VehicleAttitude, f'{px4}/out/vehicle_attitude',
                                     lambda m, u=uav: self._attitude(u, m), qos_profile_sensor_data)
            # Landing: mission control's "landed" and the mission's end land the drone for real.
            node.create_subscription(VehicleStatus, f'{px4}/out/vehicle_status_v1',
                                     lambda m, u=uav: self.system_ids.__setitem__(u, int(m.system_id)),
                                     qos_profile_sensor_data)
            self.land_pubs[uav] = node.create_publisher(VehicleCommand, f'{px4}/in/vehicle_command', 10)
            node.create_subscription(Odometry, f'/mission_planner/drone{n}/slam_pose',
                                     lambda m, u=uav: self._pose(u, m), qos_profile_sensor_data)
            # camera_info comes with every frame and is tiny; subscribing to three image streams is wasted load.
            node.create_subscription(CameraInfo, f'/drone_{n}/camera_info', lambda m, u=uav: self._camera(u),
                                     qos_profile_sensor_data)
            self.clients[uav] = ActionClient(node, TargetSetpointCoordinates, f'/drone{n}/target_setpoint_coordinates')
            # The navigator's parameters: mission control sets each drone's speed limit (risk profile).
            self.param_clients[uav] = node.create_client(SetParameters, f'/drone{n}/drone_flight/set_parameters')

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
        if handle is not None:
            handle.cancel_goal_async()

    def set_max_speed(self, uav, mps):
        client = self.param_clients[uav]
        if not client.service_is_ready():
            self.node.get_logger().warning(f'{uav}: navigator parameters not reachable; speed limit not set')
            return
        request = SetParameters.Request()
        request.parameters = [Parameter('max_speed_mps', Parameter.Type.DOUBLE, float(mps)).to_parameter_msg()]
        client.call_async(request)
        self.node.get_logger().info(f'{uav}: speed limit {mps:.2f} m/s (risk profile)')

    def goal_result(self, uav):
        with self.lock:
            result = self.results.get(uav)
            if result is not None:
                self.results[uav] = None
        return result


