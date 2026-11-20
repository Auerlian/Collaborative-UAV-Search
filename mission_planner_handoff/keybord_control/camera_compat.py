"""REP-103 fixed transforms for the onboard Gazebo camera.

The SDF camera publishes its original image topic and native CameraInfo with an
optical frame id.  This small node supplies the explicit base / sensor / optical
TF chain; it does not copy image payloads or alter the legacy topic API.
"""

from __future__ import annotations

import math
import os
from typing import Any, Sequence

from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from tf2_ros import StaticTransformBroadcaster

from .math3d import euler_to_quaternion


# Pose of the ROS optical child in the Gazebo sensor parent.  Gazebo camera:
# +X forward, +Y left, +Z up.  ROS optical: +Z forward, +X right, +Y down.
SENSOR_FROM_OPTICAL_QUATERNION_XYZW = (-0.5, 0.5, -0.5, 0.5)
ROTATION_SENSOR_FROM_OPTICAL = (
    (0.0, 0.0, 1.0),
    (-1.0, 0.0, 0.0),
    (0.0, -1.0, 0.0),
)
ROTATION_OPTICAL_FROM_SENSOR = (
    (0.0, -1.0, 0.0),
    (0.0, 0.0, -1.0),
    (1.0, 0.0, 0.0),
)


def camera_frame_names(drone: int) -> dict[str, str]:
    prefix = f"drone_{drone}"
    return {
        "base": f"{prefix}/base_link",
        "sensor": f"{prefix}/camera_sensor_frame",
        "optical": f"{prefix}/camera_optical_frame",
    }


def camera_topic_names(drone: int) -> dict[str, str]:
    prefix = f"/drone_{drone}"
    return {
        "image": f"{prefix}/image",
        "camera_info": f"{prefix}/camera_info",
    }


def _transform(
    parent: str,
    child: str,
    translation: Sequence[float],
    quaternion_xyzw: Sequence[float],
) -> TransformStamped:
    transform = TransformStamped()
    transform.header.frame_id = parent
    transform.child_frame_id = child
    transform.transform.translation.x = float(translation[0])
    transform.transform.translation.y = float(translation[1])
    transform.transform.translation.z = float(translation[2])
    transform.transform.rotation.x = float(quaternion_xyzw[0])
    transform.transform.rotation.y = float(quaternion_xyzw[1])
    transform.transform.rotation.z = float(quaternion_xyzw[2])
    transform.transform.rotation.w = float(quaternion_xyzw[3])
    return transform


class CameraCompatibilityNode(Node):
    """Broadcast the fixed camera frame chain without changing legacy APIs."""

    def __init__(self, drone: int, camera_pose_xyz_rpy: Sequence[float]) -> None:
        if len(camera_pose_xyz_rpy) != 6:
            raise ValueError("camera pose must contain x y z roll pitch yaw")
        pose = tuple(float(value) for value in camera_pose_xyz_rpy)
        if not all(math.isfinite(value) for value in pose):
            raise ValueError("camera pose contains a non-finite value")

        super().__init__(f"camera_compat_drone_{drone}_{os.getpid()}")
        self.drone = int(drone)
        self.pose = pose
        self.frames = camera_frame_names(drone)
        self.topics = camera_topic_names(drone)

        self.static_broadcaster = StaticTransformBroadcaster(self)
        self._publish_static_transforms()
        self.get_logger().info(
            f"camera TF active: {self.frames['base']} -> {self.frames['sensor']} -> "
            f"{self.frames['optical']}"
        )

    def _publish_static_transforms(self) -> None:
        x, y, z, roll, pitch, yaw = self.pose
        body_from_sensor = euler_to_quaternion(roll, pitch, yaw)
        transforms = [
            _transform(
                self.frames["base"],
                self.frames["sensor"],
                (x, y, z),
                body_from_sensor,
            ),
            _transform(
                self.frames["sensor"],
                self.frames["optical"],
                (0.0, 0.0, 0.0),
                SENSOR_FROM_OPTICAL_QUATERNION_XYZW,
            ),
        ]
        stamp = self.get_clock().now().to_msg()
        for transform in transforms:
            transform.header.stamp = stamp
        self.static_broadcaster.sendTransform(transforms)

    def contract_record(self) -> dict[str, Any]:
        return {
            "topics": dict(self.topics),
            "frames": dict(self.frames),
            "body_to_sensor_pose_xyz_rpy": list(self.pose),
            "sensor_from_optical_quaternion_xyzw": list(
                SENSOR_FROM_OPTICAL_QUATERNION_XYZW
            ),
            "rotation_sensor_from_optical": [
                list(row) for row in ROTATION_SENSOR_FROM_OPTICAL
            ],
            "rotation_optical_from_sensor": [
                list(row) for row in ROTATION_OPTICAL_FROM_SENSOR
            ],
            "semantics": {
                "gazebo_sensor": "+X forward, +Y left, +Z up",
                "ros_optical": "+Z forward, +X right, +Y down",
            },
        }
