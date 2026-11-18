"""Offline checks for pose math, fixed-camera geometry, and migrated layout."""

from __future__ import annotations

import hashlib
import json
import math
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

from keybord_control.camera_compat import (
    ROTATION_OPTICAL_FROM_SENSOR,
    ROTATION_SENSOR_FROM_OPTICAL,
    SENSOR_FROM_OPTICAL_QUATERNION_XYZW,
)
from keybord_control.common import PROJECT_ROOT, RUNTIME_ROOT
from keybord_control.math3d import (
    euler_to_quaternion,
    quaternion_slerp,
    quaternion_to_euler,
    relative_pose,
)
from keybord_control.simulation import (
    WORLD_CHOICES,
    bridge_topics,
    fixed_camera_information,
    make_world,
)


def test_relative_pose_handles_nonzero_initial_yaw() -> None:
    origin_q = euler_to_quaternion(0.0, 0.0, math.pi / 2.0)
    position, orientation = relative_pose((1.0, 2.0, 0.0), origin_q, (1.0, 3.0, 0.0), origin_q)
    np.testing.assert_allclose(position, (1.0, 0.0, 0.0), atol=1e-9)
    np.testing.assert_allclose(orientation, (0.0, 0.0, 0.0, 1.0), atol=1e-9)


def test_slerp_uses_shortest_arc_across_euler_wrap() -> None:
    before = euler_to_quaternion(0.0, 0.0, math.radians(179.0))
    after = euler_to_quaternion(0.0, 0.0, math.radians(-179.0))
    midpoint = quaternion_slerp(before, after, 0.5)
    _, _, yaw = quaternion_to_euler(midpoint)
    assert abs(abs(yaw) - math.pi) < 1e-8


def test_camera_upgrade_preserves_imaging_and_changes_only_intended_mount_fields() -> None:
    working = ET.parse(RUNTIME_ROOT / "drone.sdf").getroot()
    archived = ET.parse(
        PROJECT_ROOT / "current_others" / "sources" / "Collaborative-UAV-Search-main" / "drone.sdf"
    ).getroot()
    working_sensor = working.find(".//link[@name='base_link']/sensor[@name='rgbcam']")
    archived_sensor = archived.find(".//link[@name='base_link']/sensor[@name='rgbcam']")
    assert working_sensor is not None and archived_sensor is not None
    working_fields = {
        "update_rate": working_sensor.findtext("update_rate"),
        "width": working_sensor.findtext("camera/image/width"),
        "height": working_sensor.findtext("camera/image/height"),
    }
    archived_fields = {
        "update_rate": archived_sensor.findtext("update_rate"),
        "width": archived_sensor.findtext("camera/image/width"),
        "height": archived_sensor.findtext("camera/image/height"),
    }
    assert working_fields == {"update_rate": "10", "width": "640", "height": "480"}
    assert archived_fields == {"update_rate": "5", "width": "320", "height": "240"}

    for element_path in ("topic", "camera/horizontal_fov", "camera/clip"):
        working_element = working_sensor.find(element_path)
        archived_element = archived_sensor.find(element_path)
        assert working_element is not None and archived_element is not None
        assert ET.tostring(working_element) == ET.tostring(archived_element)
    working_pose = [float(value) for value in working_sensor.findtext("pose", "").split()]
    archived_pose = [float(value) for value in archived_sensor.findtext("pose", "").split()]
    assert working_pose == [0.2, 0.0, -0.02, 0.0, 0.0, 0.0]
    assert archived_pose == [0.2, 0.0, -0.02, 0.0, 0.35, 0.0]
    assert working_pose[:4] + working_pose[5:] == archived_pose[:4] + archived_pose[5:]
    assert working_sensor.findtext("gz_frame_id") == "drone_0/camera_optical_frame"
    assert working_sensor.findtext("camera/camera_info_topic") == "/drone_0/camera_info"
    assert working_sensor.findtext("camera/optical_frame_id") == "drone_0/camera_optical_frame"
    joint_names = " ".join(
        f"{joint.get('name', '')} {joint.findtext('parent', '')} {joint.findtext('child', '')}"
        for joint in working.findall(".//joint")
    ).lower()
    assert "camera" not in joint_names and "rgbcam" not in joint_names and "gimbal" not in joint_names

    run_camera = fixed_camera_information(RUNTIME_ROOT / "drone.sdf")
    assert run_camera["parent_link"] == "base_link"
    assert run_camera["sensor_name"] == "rgbcam"
    assert run_camera["pose_xyz_rpy"] == [0.2, 0.0, -0.02, 0.0, 0.0, 0.0]
    assert run_camera["topic_template"] == "/drone_N/image"
    assert run_camera["camera_info_topic_template"] == "/drone_N/camera_info"
    assert run_camera["image_frame_id_template"] == "drone_N/camera_optical_frame"
    assert run_camera["camera_info_frame_id_template"] == "drone_N/camera_optical_frame"
    assert run_camera["optical_frame_template"] == "drone_N/camera_optical_frame"
    assert run_camera["width"] == 640 and run_camera["height"] == 480
    assert run_camera["image_format"] == "R8G8B8"
    assert run_camera["horizontal_fov_rad"] == 1.2
    assert run_camera["near_clip_m"] == 0.1 and run_camera["far_clip_m"] == 30.0
    assert run_camera["update_rate_hz"] == 10.0
    assert run_camera["physical_calibration_performed"] is False
    assert run_camera["gimbal_or_camera_joint"] is False


def test_optical_transform_maps_ros_forward_to_gazebo_forward() -> None:
    sensor_from_optical = np.asarray(ROTATION_SENSOR_FROM_OPTICAL)
    optical_from_sensor = np.asarray(ROTATION_OPTICAL_FROM_SENSOR)
    np.testing.assert_allclose(sensor_from_optical @ optical_from_sensor, np.eye(3), atol=1e-12)
    np.testing.assert_allclose(sensor_from_optical @ np.array((0.0, 0.0, 1.0)), (1.0, 0.0, 0.0))
    np.testing.assert_allclose(sensor_from_optical @ np.array((1.0, 0.0, 0.0)), (0.0, -1.0, 0.0))
    np.testing.assert_allclose(sensor_from_optical @ np.array((0.0, 1.0, 0.0)), (0.0, 0.0, -1.0))
    np.testing.assert_allclose(SENSOR_FROM_OPTICAL_QUATERNION_XYZW, (-0.5, 0.5, -0.5, 0.5))


def test_every_selectable_world_is_furnished_and_uses_new_target_path(tmp_path: Path) -> None:
    expected_target = str(RUNTIME_ROOT / "models" / "target" / "meccha_chameleon.glb")
    expected_worlds = {
        "generated": {
            "furniture": 38,
            "targets": 4,
            "frames": 3,
            "floor_size": "20.100 15.100 0.100",
            "seed": 0,
        },
        "camera-positive": {
            "furniture": 13,
            "targets": 1,
            "frames": 3,
            "floor_size": "10.100 8.100 0.100",
            "seed": 9,
        },
        "camera-negative": {
            "furniture": 13,
            "targets": 1,
            "frames": 3,
            "floor_size": "10.100 8.100 0.100",
            "seed": 9,
        },
    }
    for selection, path in WORLD_CHOICES.items():
        root = ET.parse(path).getroot()
        world = root.find("world")
        assert world is not None, selection
        expected = expected_worlds[selection]
        assert len(world.findall("include")) == expected["furniture"], selection
        assert len(
            [model for model in world.findall("model") if model.get("name", "").startswith("target_")]
        ) == expected["targets"], selection
        assert len(world.findall("frame")) == expected["frames"], selection
        assert (
            world.findtext("model[@name='floor']/link/collision/geometry/box/size")
            == expected["floor_size"]
        ), selection
        assert expected_target in path.read_text(encoding="utf-8")
        sidecar = json.loads(path.with_suffix(".json").read_text(encoding="utf-8"))
        assert sidecar["seed"] == expected["seed"], selection
        if selection == "generated":
            assert sidecar["world_sha256"] == hashlib.sha256(path.read_bytes()).hexdigest()
        launched = tmp_path / f"{selection}.sdf"
        make_world(RUNTIME_ROOT / "drone.sdf", 1, path).write(launched, encoding="unicode")
        assert launched.is_file()
        assert ET.parse(launched).find(".//model[@name='drone_0']") is not None


def test_gazebo_bridge_uses_supervisor_private_actuator_topics() -> None:
    arguments = bridge_topics(1)
    command_remap = (
        "/drone_0/gazebo/command/twist:="
        "/manual_control/drone_0/actuator/cmd_vel"
    )
    enable_remap = "/drone_0/enable:=/manual_control/drone_0/actuator/enable"
    assert command_remap in arguments
    assert enable_remap in arguments
    assert "/drone_0/gazebo/command/twist:=/drone_0/cmd_vel" not in arguments
    assert "/drone_0/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo" in arguments


def test_migration_copy_was_hash_verified() -> None:
    report = json.loads(
        (PROJECT_ROOT / "current_others" / "logs" / "migration_copy_verification.json").read_text(
            encoding="utf-8"
        )
    )
    assert report and all(item["match"] for item in report.values())
    assert all(not item["missing"] and not item["hash_mismatches"] for item in report.values())


def test_legacy_photo_counts_and_uniqueness() -> None:
    legacy = PROJECT_ROOT / "raw_photo" / "legacy"
    onboard = list((legacy / "onboard_sessions").glob("*/images/*.png"))
    earlier = list((legacy / "source_main_drone_sessions").glob("*/images/*.png"))
    synthetic = list((legacy / "synthetic_camera").rglob("*.png"))
    assert (len(onboard), len(earlier), len(synthetic)) == (19, 18, 1)
    hashes = []
    for path in onboard + earlier + synthetic:
        hashes.append(hashlib.sha256(path.read_bytes()).hexdigest())
    assert len(hashes) == len(set(hashes))

