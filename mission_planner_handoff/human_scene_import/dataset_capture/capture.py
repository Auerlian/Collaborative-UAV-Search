#!/usr/bin/env python3
"""Synchronized Gazebo RGB / instance / 2-D box capture controller.

The formal pilot path never writes a candidate frame.  A frame is committed
only after the four rendered products and four CameraInfo messages have an
identical simulation timestamp, the mask / visible-box cross-check passes,
the requested pilot goal is demonstrated, the UAV-volume geometry checks
pass, and the training camera has been restored to its home pose.
"""

from __future__ import annotations

from dataclasses import asdict
from datetime import datetime, timezone
from io import BytesIO
from pathlib import Path
from typing import Any, Callable
import argparse
import csv
import hashlib
import json
import math
import os
import shutil
import signal
import subprocess
import sys
import tempfile
import threading
import time
import uuid
import xml.etree.ElementTree as ET

import numpy as np
from PIL import Image as PillowImage, ImageDraw

from gz.msgs10.annotated_axis_aligned_2d_box_v_pb2 import AnnotatedAxisAligned2DBox_V
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.camera_info_pb2 import CameraInfo
from gz.msgs10.image_pb2 import Image
from gz.msgs10.pose_pb2 import Pose
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.msgs10.world_control_pb2 import WorldControl
from gz.msgs10.world_stats_pb2 import WorldStatistics
from gz.transport13 import Node

from annotation_exporter import (
    AnnotationFrame,
    AnnotationPolicy,
    build_frame_annotations,
    decode_gazebo_rgb,
    decode_labeled_boxes,
    decode_semantic_label_map,
    write_bytes_exclusive_atomic,
    write_label_map_png_exclusive,
    write_yolo_labels_exclusive,
)
from common import atomic_write_json, atomic_write_text, load_config, sha256_file, utc_now
from prepare_capture_world import prepare


STREAM_TYPES: dict[str, tuple[type, str]] = {
    "rgb": (Image, "rgb"),
    "mask": (Image, "instance_labels"),
    "visible_boxes": (AnnotatedAxisAligned2DBox_V, "visible_boxes"),
    "full_boxes": (AnnotatedAxisAligned2DBox_V, "full_boxes"),
    "rgb_info": (CameraInfo, "rgb_camera_info"),
    "instance_info": (CameraInfo, "instance_camera_info"),
    "visible_info": (CameraInfo, "visible_camera_info"),
    "full_info": (CameraInfo, "full_camera_info"),
}
REQUIRED_STREAMS = frozenset(STREAM_TYPES)


class CaptureError(RuntimeError):
    """A candidate cannot be accepted without inventing evidence."""


def _stamp(message: Any) -> tuple[int, int]:
    return int(message.header.stamp.sec), int(message.header.stamp.nsec)


def _stamp_dict(stamp: tuple[int, int]) -> dict[str, int]:
    return {"sec": stamp[0], "nsec": stamp[1]}


def _clone(message: Any) -> Any:
    result = type(message)()
    result.CopyFrom(message)
    return result


def _quaternion_from_yaw(yaw: float) -> list[float]:
    return [0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)]


def _angle_difference(a: float, b: float) -> float:
    return math.atan2(math.sin(a - b), math.cos(a - b))


def _yaw_from_quaternion(q: Any) -> float:
    return math.atan2(
        2.0 * (float(q.w) * float(q.z) + float(q.x) * float(q.y)),
        1.0 - 2.0 * (float(q.y) ** 2 + float(q.z) ** 2),
    )


def _header_data(message: Any) -> dict[str, list[str]]:
    result: dict[str, list[str]] = {}
    for item in message.header.data:
        result.setdefault(str(item.key), []).extend(str(value) for value in item.value)
    return {key: sorted(set(values)) for key, values in result.items()}


def _png_bytes(array: np.ndarray, mode: str) -> bytes:
    buffer = BytesIO()
    PillowImage.fromarray(array, mode=mode).save(buffer, format="PNG", optimize=False)
    return buffer.getvalue()


def _sha256_bytes(payload: bytes) -> str:
    return hashlib.sha256(payload).hexdigest()


def _relative(path: Path, root: Path) -> str:
    return str(path.resolve().relative_to(root.resolve()))


def _camera_info_dict(message: CameraInfo) -> dict[str, Any]:
    return {
        "stamp": _stamp_dict(_stamp(message)),
        "header_data_unique": _header_data(message),
        "width": int(message.width),
        "height": int(message.height),
        "distortion_model": int(message.distortion.model),
        "D": [float(value) for value in message.distortion.k],
        "K": [float(value) for value in message.intrinsics.k],
        "P": [float(value) for value in message.projection.p],
        "R": [float(value) for value in message.rectification_matrix],
    }


class GazeboCaptureSession:
    """Own one private Gazebo partition and its synchronized subscriptions."""

    def __init__(
        self,
        config: dict[str, Any],
        runtime_root: Path,
        server_log: Path,
    ) -> None:
        self.config = config
        self.runtime_root = runtime_root
        self.server_log_path = server_log
        self.partition = f"uav_dataset_{os.getpid()}_{uuid.uuid4().hex[:12]}"
        self.environment = os.environ.copy()
        self.environment["GZ_PARTITION"] = self.partition
        self.environment["GZ_IP"] = "127.0.0.1"
        model_path = runtime_root / "package" / ".runtime" / "models"
        self.environment["GZ_SIM_RESOURCE_PATH"] = str(model_path)
        self.process: subprocess.Popen[bytes] | None = None
        self.log_handle: Any | None = None
        self.node: Node | None = None
        self.trigger_publisher: Any | None = None
        self.lock = threading.RLock()
        self.stats: WorldStatistics | None = None
        self.poses: Pose_V | None = None
        self.frames: dict[tuple[int, int], dict[str, Any]] = {}
        self.last_accepted_stamp: tuple[int, int] | None = None

    @property
    def world_name(self) -> str:
        return str(self.config["world"]["name"])

    def start(self) -> None:
        os.environ["GZ_PARTITION"] = self.partition
        os.environ["GZ_IP"] = "127.0.0.1"
        os.environ["GZ_SIM_RESOURCE_PATH"] = self.environment["GZ_SIM_RESOURCE_PATH"]
        self.server_log_path.parent.mkdir(parents=True, exist_ok=True)
        self.log_handle = self.server_log_path.open("wb")
        self.process = subprocess.Popen(
            ["gz", "sim", "-s", "-v", "3", str(self.runtime_root / "capture_world.sdf")],
            env=self.environment,
            stdout=self.log_handle,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )
        self.node = Node()
        self._subscribe()
        timeout = float(self.config["capture"]["startup_timeout_s"])
        self._wait_for(self._ready, timeout, "Gazebo topics/services did not become ready")
        topics = self.config["camera"]["topics"]
        self.trigger_publisher = self.node.advertise(topics["trigger"], Boolean)
        self._wait_for(
            lambda: len(self.node.topic_info(topics["trigger"])[1]) >= 4,
            timeout,
            "The shared trigger did not acquire four sensor subscribers",
        )

    def _subscribe(self) -> None:
        assert self.node is not None
        world = self.world_name
        self.node.subscribe(
            WorldStatistics,
            f"/world/{world}/stats",
            lambda message: self._set_state("stats", message),
        )
        self.node.subscribe(
            Pose_V,
            f"/world/{world}/pose/info",
            lambda message: self._set_state("poses", message),
        )
        topics = self.config["camera"]["topics"]
        for stream, (message_type, topic_key) in STREAM_TYPES.items():
            self.node.subscribe(
                message_type,
                topics[topic_key],
                self._frame_callback(stream),
            )

    def _set_state(self, field: str, message: Any) -> None:
        with self.lock:
            setattr(self, field, _clone(message))

    def _frame_callback(self, stream: str) -> Callable[[Any], None]:
        def callback(message: Any) -> None:
            key = _stamp(message)
            with self.lock:
                self.frames.setdefault(key, {})[stream] = _clone(message)
                if len(self.frames) > 16:
                    for old in sorted(self.frames)[:-12]:
                        self.frames.pop(old, None)

        return callback

    def _ready(self) -> bool:
        if self.process is None or self.process.poll() is not None or self.node is None:
            return False
        with self.lock:
            if self.stats is None or self.poses is None:
                return False
        topics = set(self.node.topic_list())
        required_topics = {
            self.config["camera"]["topics"][topic_key]
            for _, topic_key in STREAM_TYPES.values()
        }
        services = set(self.node.service_list())
        world = self.world_name
        return required_topics <= topics and {
            f"/world/{world}/set_pose",
            f"/world/{world}/control",
        } <= services

    def _wait_for(self, predicate: Callable[[], bool], timeout: float, error: str) -> None:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if self.process is not None and self.process.poll() is not None:
                raise CaptureError(
                    f"Gazebo exited with code {self.process.returncode}; see {self.server_log_path}"
                )
            if predicate():
                return
            time.sleep(0.01)
        raise CaptureError(error)

    def _current_pose(self, model_name: str) -> Pose | None:
        with self.lock:
            poses = _clone(self.poses) if self.poses is not None else None
        if poses is None:
            return None
        matches = [pose for pose in poses.pose if pose.name == model_name]
        if len(matches) != 1:
            return None
        return matches[0]

    def set_body_pose(self, pose_xyzyaw: list[float]) -> dict[str, Any]:
        if len(pose_xyzyaw) != 4:
            raise CaptureError(f"body pose must be [x,y,z,yaw], got {pose_xyzyaw}")
        x, y, z, yaw = (float(value) for value in pose_xyzyaw)
        request = Pose()
        request.name = self.config["camera"]["rig_model_name"]
        request.position.x, request.position.y, request.position.z = x, y, z
        request.orientation.z = math.sin(yaw / 2.0)
        request.orientation.w = math.cos(yaw / 2.0)
        assert self.node is not None
        transport_result = self.node.request(
            f"/world/{self.world_name}/set_pose",
            request,
            Pose,
            Boolean,
            int(self.config["capture"]["service_timeout_ms"]),
        )

        def applied() -> bool:
            observed = self._current_pose(request.name)
            if observed is None:
                return False
            observed_yaw = _yaw_from_quaternion(observed.orientation)
            return (
                abs(float(observed.position.x) - x) <= 1e-4
                and abs(float(observed.position.y) - y) <= 1e-4
                and abs(float(observed.position.z) - z) <= 1e-4
                and abs(_angle_difference(observed_yaw, yaw)) <= 1e-4
            )

        self._wait_for(
            applied,
            float(self.config["capture"]["sensor_timeout_s"]),
            f"set_pose was not observable for {request.name}",
        )
        observed = self._current_pose(request.name)
        assert observed is not None
        return {
            "request_transport_result": bool(transport_result[0]),
            "verified": True,
            "observed_position_m": [
                float(observed.position.x),
                float(observed.position.y),
                float(observed.position.z),
            ],
            "observed_yaw_rad": _yaw_from_quaternion(observed.orientation),
        }

    def advance(self, steps: int) -> dict[str, Any]:
        if steps <= 0:
            raise CaptureError("advance steps must be positive")
        with self.lock:
            if self.stats is None:
                raise CaptureError("No WorldStatistics available")
            initial_iteration = int(self.stats.iterations)
            initial_stamp = (int(self.stats.sim_time.sec), int(self.stats.sim_time.nsec))
        request = WorldControl()
        request.pause = True
        request.multi_step = int(steps)
        assert self.node is not None
        transport_result = self.node.request(
            f"/world/{self.world_name}/control",
            request,
            WorldControl,
            Boolean,
            int(self.config["capture"]["service_timeout_ms"]),
        )

        def advanced() -> bool:
            with self.lock:
                return bool(
                    self.stats is not None
                    and int(self.stats.iterations) >= initial_iteration + steps
                    and bool(self.stats.paused)
                )

        self._wait_for(
            advanced,
            float(self.config["capture"]["sensor_timeout_s"]) + 10.0,
            f"World did not advance {steps} verified paused iterations",
        )
        with self.lock:
            assert self.stats is not None
            final_iteration = int(self.stats.iterations)
            final_stamp = (int(self.stats.sim_time.sec), int(self.stats.sim_time.nsec))
        return {
            "requested_steps": steps,
            "initial_iteration": initial_iteration,
            "final_iteration": final_iteration,
            "initial_sim_stamp": _stamp_dict(initial_stamp),
            "final_sim_stamp": _stamp_dict(final_stamp),
            "request_transport_result": bool(transport_result[0]),
            "paused_verified": True,
        }

    def _trigger_complete_frame(
        self,
        after_stamp: tuple[int, int] | None,
    ) -> tuple[tuple[int, int], dict[str, Any]]:
        with self.lock:
            self.frames.clear()
        trigger = Boolean()
        trigger.data = True
        assert self.trigger_publisher is not None
        if not self.trigger_publisher.publish(trigger):
            raise CaptureError("Failed to publish the shared sensor trigger")

        chosen: list[tuple[int, int]] = []

        def complete() -> bool:
            with self.lock:
                keys = [
                    stamp
                    for stamp, streams in self.frames.items()
                    if REQUIRED_STREAMS <= set(streams)
                    and (after_stamp is None or stamp > after_stamp)
                ]
            if keys:
                chosen[:] = [max(keys)]
                return True
            return False

        self._wait_for(
            complete,
            float(self.config["capture"]["sensor_timeout_s"]),
            "Did not receive all eight sensor products at one newer timestamp",
        )
        key = chosen[0]
        with self.lock:
            result = {name: _clone(message) for name, message in self.frames[key].items()}
        stamps = {_stamp(result[name]) for name in REQUIRED_STREAMS}
        if stamps != {key}:
            raise CaptureError(f"Internal exact-stamp check failed: {sorted(stamps)}")
        return key, result

    def capture_synchronized(self) -> dict[str, Any]:
        settle_steps = int(self.config["capture"]["settle_steps"])
        first_advance = self.advance(settle_steps)
        warm_stamp, _ = self._trigger_complete_frame(self.last_accepted_stamp)
        second_advance = self.advance(settle_steps)
        final_stamp, streams = self._trigger_complete_frame(warm_stamp)
        with self.lock:
            assert self.stats is not None
            stats = _clone(self.stats)
        stats_stamp = (int(stats.sim_time.sec), int(stats.sim_time.nsec))
        if final_stamp != stats_stamp:
            raise CaptureError(
                f"Frame stamp {final_stamp} differs from verified world stats {stats_stamp}"
            )
        self.last_accepted_stamp = final_stamp
        reported_step_size = float(stats.step_size.sec) + float(stats.step_size.nsec) / 1e9
        step_size_source = "WorldStatistics.step_size"
        if reported_step_size <= 0.0:
            evidence = second_advance
            initial = evidence["initial_sim_stamp"]
            final = evidence["final_sim_stamp"]
            elapsed_s = (
                float(final["sec"] - initial["sec"])
                + float(final["nsec"] - initial["nsec"]) / 1e9
            )
            iteration_delta = int(evidence["final_iteration"]) - int(evidence["initial_iteration"])
            if elapsed_s <= 0.0 or iteration_delta <= 0:
                raise CaptureError("WorldStatistics omitted step_size and verified deltas cannot derive it")
            step_size = elapsed_s / iteration_delta
            step_size_source = "derived from verified WorldStatistics sim-time / iteration delta"
        else:
            step_size = reported_step_size
        return {
            "stamp": final_stamp,
            "streams": streams,
            "iteration": int(stats.iterations),
            "paused": bool(stats.paused),
            "step_size_s": step_size,
            "step_size_source": step_size_source,
            "reported_world_stats_step_size_s": reported_step_size,
            "warmup_stamp": warm_stamp,
            "advances": [first_advance, second_advance],
        }

    def restore_home(self) -> dict[str, Any]:
        home = [float(value) for value in self.config["camera"]["home_body_pose"]]
        pose_result = self.set_body_pose(home)
        advance_result = self.advance(2)
        return {
            "home_pose_requested": home,
            "home_pose_verified": bool(pose_result["verified"]),
            "pose_service_transport_result": pose_result["request_transport_result"],
            "verified_iteration": advance_result["final_iteration"],
            "paused_verified": advance_result["paused_verified"],
        }

    def stop(self) -> None:
        process = self.process
        if process is not None and process.poll() is None:
            try:
                os.killpg(process.pid, signal.SIGINT)
                process.wait(timeout=12)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGTERM)
                try:
                    process.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait(timeout=5)
        if self.log_handle is not None:
            self.log_handle.flush()
            self.log_handle.close()
            self.log_handle = None

    def __enter__(self) -> "GazeboCaptureSession":
        try:
            self.start()
        except BaseException:
            self.stop()
            raise
        return self

    def __exit__(self, exc_type: Any, exc: Any, traceback: Any) -> None:
        self.stop()


def sensor_pose_from_body(config: dict[str, Any], body: list[float]) -> list[float]:
    x, y, z, yaw = body
    dx, dy, dz = (float(value) for value in config["camera"]["body_to_sensor_xyz_m"])
    return [
        x + math.cos(yaw) * dx - math.sin(yaw) * dy,
        y + math.sin(yaw) * dx + math.cos(yaw) * dy,
        z + dz,
        yaw,
    ]


def aabb_in_frustum(
    aabb: list[float], sensor: list[float], camera: dict[str, Any]
) -> bool:
    """Conservative corner / centre test used only to classify absent labels."""
    x0, y0, z0, x1, y1, z1 = (float(value) for value in aabb)
    points = [
        (x, y, z)
        for x in (x0, x1, (x0 + x1) / 2.0)
        for y in (y0, y1, (y0 + y1) / 2.0)
        for z in (z0, z1, (z0 + z1) / 2.0)
    ]
    sx, sy, sz, yaw = sensor
    hfov = float(camera["horizontal_fov_rad"]) / 2.0
    vfov = float(camera["vertical_fov_rad"]) / 2.0
    near, far = float(camera["near_clip_m"]), float(camera["far_clip_m"])
    for px, py, pz in points:
        dx, dy, dz = px - sx, py - sy, pz - sz
        forward = math.cos(yaw) * dx + math.sin(yaw) * dy
        left = -math.sin(yaw) * dx + math.cos(yaw) * dy
        if near <= forward <= far:
            if abs(math.atan2(left, forward)) <= hfov and abs(math.atan2(dz, forward)) <= vfov:
                return True
    return False


def load_truth(config: dict[str, Any], id_map_rows: list[dict[str, Any]]) -> dict[int, dict[str, Any]]:
    layout = json.loads(Path(config["paths"]["layout_json"]).read_text(encoding="utf-8"))
    people = {person["human_id"]: person for person in layout["people"]}
    with Path(config["paths"]["coordinates_csv"]).open(encoding="utf-8-sig", newline="") as handle:
        coordinate_rows = {row["human_id"]: row for row in csv.DictReader(handle)}
    result: dict[int, dict[str, Any]] = {}
    for identity in id_map_rows:
        label_id = int(identity["label_id"])
        human_id = identity["human_id"]
        person = people[human_id]
        row = coordinate_rows[human_id]
        result[label_id] = {
            **identity,
            "frame": "gazebo_world",
            "origin_m": [float(row[f"origin_{axis}_m"]) for axis in "xyz"],
            "centre_m": [float(row[f"centre_{axis}_m"]) for axis in "xyz"],
            "aabb_m": [float(value) for value in person["box_m"]],
            "world_rpy_rad": [float(value) for value in person["rpy_rad"]],
        }
    if set(result) != set(range(1, 121)):
        raise CaptureError("Truth table does not contain the exact labels 1..120")
    return result


def _candidate_body_pose(candidate: dict[str, Any]) -> list[float]:
    value = (
        candidate.get("body_pose")
        or candidate.get("body_pose_world")
        or candidate.get("body_pose_world_xyzyaw")
    )
    if isinstance(value, dict):
        if "xyzyaw" in value:
            value = value["xyzyaw"]
        elif "position_m" in value:
            value = [*value["position_m"], value.get("yaw_rad", 0.0)]
    if not isinstance(value, (list, tuple)) or len(value) != 4:
        raise CaptureError(f"Sampler candidate has no valid body_pose: {candidate}")
    return [float(item) for item in value]


def _geometry_from_candidate(candidate: dict[str, Any]) -> dict[str, Any]:
    source = candidate.get("geometry_validation", candidate)
    body_collision = source.get("body_collision", {})
    reachability = source.get("reachability", {})
    route = reachability.get("selected_route") or {}
    collision = source.get(
        "pose_collision_free",
        source.get("collision_free", body_collision.get("pass", False)),
    )
    reachable = source.get(
        "reachable",
        source.get("path_verified", reachability.get("reachable", False)),
    )
    result = {
        "pose_collision_free": bool(collision),
        "collision_clearance_method": source.get(
            "collision_clearance_method", "UAV expanded-volume AABB geometry"
        ),
        "reachable": bool(reachable),
        "path_verified": bool(
            source.get("path_verified", reachability.get("status") == "geometry_path_validated")
        ),
        "path_length_m": source.get("path_length_m", route.get("route_length_m")),
        "start_pose": source.get(
            "start_pose", source.get("start", route.get("spawn"))
        ),
        "path": source.get("path", route.get("waypoints_body_xyzyaw", [])),
        "method": source.get(
            "method",
            reachability.get("method", "offline A* on UAV-volume inflated geometry"),
        ),
        "body_collision_evidence": body_collision,
        "all_spawn_results": reachability.get("all_spawn_results", []),
        "flight_executed": bool(reachability.get("flight_executed", False)),
        "limitations": source.get(
            "limitations",
            "Geometric reachability; the real UAV dynamics were not flown during capture.",
        ),
    }
    return result


def _target_human_id(goal: dict[str, Any], candidate: dict[str, Any]) -> str | None:
    target = candidate.get("target_human_id") or goal.get("target_human_id")
    if isinstance(candidate.get("target"), dict):
        target = candidate["target"].get("human_id", target)
    return str(target) if target else None


def _geometry_hint(candidate: dict[str, Any]) -> dict[str, Any]:
    target = candidate.get("target")
    target_hint = (
        target.get("geometry_visibility_hint", {})
        if isinstance(target, dict) else {}
    )
    hint = candidate.get(
        "geometry_visibility_hint",
        candidate.get("visibility_hint", target_hint),
    )
    if isinstance(hint, str):
        result = {"state": hint, "reliable": False}
    else:
        result = dict(hint) if isinstance(hint, dict) else {}
    result.setdefault("state", result.get("status"))
    evidence = candidate.get("fully_occluded_target_evidence")
    if isinstance(evidence, dict):
        result["target_in_frustum"] = bool(evidence.get("all_sample_points_in_frustum"))
        result["all_rays_blocked"] = bool(evidence.get("all_sampled_rays_blocked"))
        result["reliable"] = bool(
            evidence.get("all_sample_points_in_frustum")
            and evidence.get("all_sampled_rays_blocked")
            and evidence.get("all_first_blockers_are_structural_walls")
        )
        result["structural_occlusion_evidence"] = evidence
    return result


def _partial_geometry_evidence(candidate: dict[str, Any]) -> tuple[bool, dict[str, Any]]:
    """Require rendered visibility plus mixed clear/blocked audited rays.

    An occluder can remove interior pixels without shrinking the outer 2-D
    box, so equal full/visible extents do not disprove partial occlusion.  The
    sampler's centre-plus-corner rays are accepted only when they contain both
    clear and blocked rays, name at least one blocker, and project the target
    inside the image without truncation.  The synchronized mask remains the
    proof that part of the target is actually rendered.
    """

    hint = _geometry_hint(candidate)
    projection = hint.get("projection") if isinstance(hint.get("projection"), dict) else {}
    try:
        sampled = int(hint.get("sample_points_in_fov", 0))
        clear = int(hint.get("clear_sample_rays", 0))
        blocked = int(hint.get("blocked_sample_rays", 0))
    except (TypeError, ValueError):
        return False, hint
    passed = bool(
        hint.get("occlusion_status_before_truncation", hint.get("state"))
        == "partially_occluded"
        and sampled >= 3
        and 0 < clear < sampled
        and blocked == sampled - clear
        and hint.get("first_blockers")
        and projection.get("intersects_image") is True
        and projection.get("truncated_hint") is False
    )
    evidence = {
        "method": "synchronized visible instance pixels plus mixed clear/blocked target AABB rays",
        "sample_points_in_fov": sampled,
        "clear_sample_rays": clear,
        "blocked_sample_rays": blocked,
        "first_blockers": hint.get("first_blockers", []),
        "projection_intersects_image": projection.get("intersects_image"),
        "projection_truncated_hint": projection.get("truncated_hint"),
        "box_extent_occlusion_ratio_available": False,
        "limitations": "Ray tests use conservative scene collision AABBs; no pixel-perfect hidden-area percentage is claimed.",
    }
    return passed, evidence


def goal_matches(
    goal: dict[str, Any],
    candidate: dict[str, Any],
    annotations: AnnotationFrame,
    truth: dict[int, dict[str, Any]],
) -> tuple[bool, str]:
    exported = set(annotations.exported_label_ids)
    kind = goal["kind"]
    target_id = _target_human_id(goal, candidate)
    human_to_label = {record["human_id"]: label for label, record in truth.items()}
    target_label = human_to_label.get(target_id) if target_id else None
    if kind == "pose":
        if target_label is None:
            return False, "pose goal has no sampler target"
        if truth[target_label]["pose_type"] != goal["pose_type"]:
            return False, "sampler target pose type differs from goal"
        return (target_label in exported, "target has a verified visible box" if target_label in exported else "target is not visibly exportable")
    if kind == "multi":
        minimum = int(goal.get("minimum_visible_humans", 2))
        return (len(exported) >= minimum, f"verified detections={len(exported)}, required={minimum}")
    if kind == "partial_occlusion":
        partial = [
            item.label_id
            for item in annotations.annotations
            if item.yolo_box is not None and item.visibility_state == "partially_occluded"
        ]
        if target_label is not None:
            geometry_partial, evidence = _partial_geometry_evidence(candidate)
            rendered_target = target_label in exported
            passed = target_label in partial or (rendered_target and geometry_partial)
            return (
                passed,
                f"target box_partial={target_label in partial}, rendered_target={rendered_target}, geometry_partial={geometry_partial}, evidence={evidence}",
            )
        return (bool(partial), f"partial labels={partial}")
    if kind == "fully_occluded":
        hint = _geometry_hint(candidate)
        reliable = bool(hint.get("reliable") or hint.get("all_rays_blocked"))
        in_frustum = bool(hint.get("target_in_frustum", hint.get("in_frustum", False)))
        state = hint.get("state")
        passed = (
            target_label is not None
            and target_label not in exported
            and target_label not in annotations.visible_label_ids
            and state == "fully_occluded"
            and reliable
            and in_frustum
        )
        return passed, f"target={target_id}, geometry_hint={hint}, no_visible_target={target_label not in annotations.visible_label_ids if target_label else False}"
    if kind == "negative":
        passed = (
            not annotations.visible_label_ids
            and not exported
            and all(item.visible_sensor_box is None and item.full_sensor_box is None for item in annotations.annotations)
        )
        return passed, "no mask labels and no full/visible boxes" if passed else "rendered human evidence exists"
    return False, f"unsupported goal kind {kind}"


def _annotation_people(
    annotations: AnnotationFrame,
    truth: dict[int, dict[str, Any]],
    sensor_pose: list[float],
    camera: dict[str, Any],
    goal: dict[str, Any],
    candidate: dict[str, Any],
) -> tuple[list[dict[str, Any]], list[dict[str, Any]]]:
    target_id = _target_human_id(goal, candidate)
    hint = _geometry_hint(candidate)
    geometry_partial, geometry_partial_evidence = _partial_geometry_evidence(candidate)
    humans: list[dict[str, Any]] = []
    detections: list[dict[str, Any]] = []
    by_label = {item.label_id: item for item in annotations.annotations}
    for label_id in sorted(truth):
        base = dict(truth[label_id])
        item = by_label[label_id]
        record = item.to_dict()
        state = item.visibility_state
        frustum = aabb_in_frustum(base["aabb_m"], sensor_pose, camera)
        if item.visible_pixels == 0:
            if base["human_id"] == target_id and hint.get("state") == "fully_occluded" and bool(hint.get("reliable") or hint.get("all_rays_blocked")) and frustum:
                state = "fully_occluded"
            elif not frustum:
                state = "out_of_fov"
            else:
                state = "unknown"
        elif (
            goal.get("kind") == "partial_occlusion"
            and base["human_id"] == target_id
            and geometry_partial
            and item.yolo_box is not None
            and not item.truncated
        ):
            state = "partially_occluded"
        human = {
            **base,
            "visibility": state,
            "aabb_frustum_intersection": frustum,
            "visible_pixels": item.visible_pixels,
            "mask_box": record["mask_box"],
            "visible_sensor_box": record["visible_sensor_box"],
            "full_sensor_box": record["full_sensor_box"],
            "truncated": item.truncated,
            "partially_occluded": item.partially_occluded,
            "occlusion_box_ratio": item.occlusion_box_ratio,
            "issues": list(item.issues),
            "visibility_evidence": (
                geometry_partial_evidence
                if state == "partially_occluded"
                and base["human_id"] == target_id
                and geometry_partial
                else {"method": "Gazebo instance mask plus full_2d / visible_2d extent comparison"}
            ),
        }
        humans.append(human)
        if item.yolo_box is not None:
            mask_box = item.mask_box
            assert mask_box is not None
            detection = {
                "class_id": 0,
                "label_id": label_id,
                "human_id": base["human_id"],
                "target_uid": base["target_uid"],
                "room": base["room"],
                "pose_type": base["pose_type"],
                "support": base["support"],
                "visible_pixels": item.visible_pixels,
                "bbox_xyxy_exclusive_px": [
                    mask_box.x_min,
                    mask_box.y_min,
                    mask_box.x_max,
                    mask_box.y_max,
                ],
                "visible_sensor_box": record["visible_sensor_box"],
                "visible_sensor_box_inclusive_px": (
                    [
                        item.visible_sensor_box.x_min,
                        item.visible_sensor_box.y_min,
                        item.visible_sensor_box.x_max - 1.0,
                        item.visible_sensor_box.y_max - 1.0,
                    ]
                    if item.visible_sensor_box is not None
                    else None
                ),
                "full_sensor_box": record["full_sensor_box"],
                "yolo": [
                    item.yolo_box.x_center,
                    item.yolo_box.y_center,
                    item.yolo_box.width,
                    item.yolo_box.height,
                ],
                "visibility": state,
                "truncated": item.truncated,
                "occlusion_ratio_or_null": (
                    None
                    if state == "partially_occluded"
                    and base["human_id"] == target_id
                    and geometry_partial
                    else item.occlusion_box_ratio
                ),
                "visibility_evidence": human["visibility_evidence"],
                "world_truth": {
                    "frame": base["frame"],
                    "origin_m": base["origin_m"],
                    "centre_m": base["centre_m"],
                    "aabb_m": base["aabb_m"],
                },
            }
            detections.append(detection)
    return humans, detections


def _draw_overlay(rgb: np.ndarray, detections: list[dict[str, Any]], sample_id: str) -> bytes:
    image = PillowImage.fromarray(rgb, mode="RGB")
    draw = ImageDraw.Draw(image)
    draw.rectangle((0, 0, 245, 19), fill=(0, 0, 0))
    draw.text((4, 3), f"{sample_id}  verified boxes={len(detections)}", fill=(255, 255, 255))
    colours = [(255, 40, 40), (40, 255, 80), (60, 130, 255), (255, 190, 20)]
    for index, detection in enumerate(detections):
        left, top, right, bottom = detection["bbox_xyxy_exclusive_px"]
        colour = colours[index % len(colours)]
        draw.rectangle((left, top, right - 1, bottom - 1), outline=colour, width=2)
        text = f"0 {detection['human_id']} L{detection['label_id']}"
        text_y = max(0, int(top) - 12)
        draw.rectangle((int(left), text_y, min(639, int(left) + 188), text_y + 11), fill=(0, 0, 0))
        draw.text((int(left) + 1, text_y), text, fill=colour)
    buffer = BytesIO()
    image.save(buffer, format="PNG", optimize=False)
    return buffer.getvalue()


def _camera_contract(
    config: dict[str, Any],
    measured_infos: dict[str, dict[str, Any]],
    sample_poses: list[dict[str, Any]],
) -> dict[str, Any]:
    camera = config["camera"]
    uav_sdf = Path(config["paths"]["uav_sdf"]).resolve()
    uav_sensor = ET.parse(uav_sdf).getroot().find(
        ".//link[@name='base_link']/sensor[@name='rgbcam']"
    )
    if uav_sensor is None:
        raise CaptureError(f"Current UAV SDF has no base_link/rgbcam: {uav_sdf}")
    uav_pose = [float(value) for value in (uav_sensor.findtext("pose") or "").split()]
    if len(uav_pose) != 6 or not all(math.isfinite(value) for value in uav_pose):
        raise CaptureError(f"Current UAV rgbcam has an invalid pose: {uav_sdf}")
    training_rpy = np.asarray(camera["body_to_sensor_rpy_rad"], dtype=float)
    uav_rpy = np.asarray(uav_pose[3:6], dtype=float)

    def rpy_rotation(rpy: np.ndarray) -> np.ndarray:
        roll, pitch, yaw = (float(value) for value in rpy)
        cr, sr = math.cos(roll), math.sin(roll)
        cp, sp = math.cos(pitch), math.sin(pitch)
        cy, sy = math.cos(yaw), math.sin(yaw)
        return np.asarray(
            (
                (cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
                (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
                (-sp, cp * sr, cp * cr),
            ),
            dtype=float,
        )

    training_rotation = rpy_rotation(training_rpy)
    uav_rotation = rpy_rotation(uav_rpy)
    relative_rotation = training_rotation.T @ uav_rotation
    orientation_difference_deg = math.degrees(
        math.acos(float(np.clip((np.trace(relative_rotation) - 1.0) / 2.0, -1.0, 1.0)))
    )
    training_pitch_deg = math.degrees(float(training_rpy[1]))
    uav_pitch_deg = math.degrees(float(uav_rpy[1]))
    translation_difference_m = float(
        np.linalg.norm(
            np.asarray(uav_pose[:3], dtype=float)
            - np.asarray(camera["body_to_sensor_xyz_m"], dtype=float)
        )
    )
    aligned = orientation_difference_deg <= 1e-6 and translation_difference_m <= 1e-9
    intrinsics = camera["intrinsics"]
    active_k = [
        intrinsics["fx"], 0.0, intrinsics["cx"],
        0.0, intrinsics["fy"], intrinsics["cy"],
        0.0, 0.0, 1.0,
    ]
    return {
        "schema_version": "1.0",
        "created_utc": utc_now(),
        "calibrated": False,
        "calibration_statement": "K is an ideal pinhole derivation plus Gazebo CameraInfo measurement; no physical camera calibration was performed.",
        "image_size": {"width": camera["width"], "height": camera["height"]},
        "resolution": [camera["width"], camera["height"]],
        "encoding": camera["encoding"],
        "horizontal_fov_rad": camera["horizontal_fov_rad"],
        "vertical_fov_rad": camera["vertical_fov_rad"],
        "clipping_range_m": [camera["near_clip_m"], camera["far_clip_m"]],
        "update_rate_hz": camera["update_rate_hz"],
        "K": active_k,
        "K_source": intrinsics.get("source", "gazebo_camera_info"),
        "D": camera["distortion"],
        "measured_gazebo_camera_info": measured_infos,
        "pixel_convention": "YOLO edges are half-open from instance pixels; Gazebo visible_2d maxima are inclusive and cross-checked within tolerance.",
        "gazebo_sensor_names": {
            "model": camera["rig_model_name"],
            "link": camera["rig_link_name"],
            "rgb": camera["rgb_sensor_name"],
            "instance": camera["instance_sensor_name"],
            "visible_2d": camera["visible_box_sensor_name"],
            "full_2d": camera["full_box_sensor_name"],
        },
        "topics": camera["topics"],
        "body_to_sensor": {
            "translation_m": camera["body_to_sensor_xyz_m"],
            "rpy_rad": camera["body_to_sensor_rpy_rad"],
        },
        "pose_policy": "World x, y, z and yaw may vary. Sensor roll and pitch remain exactly zero.",
        "sample_camera_poses": sample_poses,
        "optical_frame_transform": {
            "parent": "Gazebo camera sensor frame (+X forward, +Y left, +Z up)",
            "child": "ROS optical frame (+Z forward, +X right, +Y down)",
            "rotation_gazebo_from_optical": [[0, 0, 1], [-1, 0, 0], [0, -1, 0]],
            "rotation_optical_from_gazebo": [[0, -1, 0], [0, 0, -1], [1, 0, 0]],
            "rpy_rad_sensor_to_optical": [-math.pi / 2.0, 0.0, -math.pi / 2.0],
            "quaternion_xyzw_sensor_to_optical": [-0.5, 0.5, -0.5, 0.5],
        },
        "horizontal_axis_validation": {
            "world_optical_axis_formula": "[cos(yaw), sin(yaw), 0]",
            "required_z_component": 0.0,
            "roll_rad": 0.0,
            "pitch_rad": 0.0,
        },
        "current_uav_comparison": {
            "uav_sensor": "rgbcam",
            "uav_topic": uav_sensor.findtext("topic"),
            "uav_sdf": str(uav_sdf),
            "uav_sdf_sha256": sha256_file(uav_sdf),
            "uav_pose_xyz_rpy": uav_pose,
            "training_pose_xyz_rpy": [
                *[float(value) for value in camera["body_to_sensor_xyz_m"]],
                *[float(value) for value in training_rpy],
            ],
            "uav_relative_pitch_rad": uav_pose[4],
            "uav_optical_axis_downward_deg": uav_pitch_deg,
            "training_sensor_optical_axis_downward_deg": training_pitch_deg,
            "body_to_sensor_rotation_uav": uav_rotation.tolist(),
            "body_to_sensor_rotation_training": training_rotation.tolist(),
            "orientation_difference_deg": orientation_difference_deg,
            "translation_difference_m": translation_difference_m,
            "comparison_method": "SO(3) relative rotation angle plus XYZ translation; shared Gazebo-sensor-to-REP-103-optical rotation",
            "unresolved_deployment_difference_deg": orientation_difference_deg,
            "must_resolve_before_real_uav_deployment": not aligned,
            "alignment_status": "MATCH" if aligned else "MISMATCH",
        },
    }


def _load_plan(config_path: Path, seed: int) -> dict[str, Any]:
    from camera_pose_sampler import generate_pilot_plan

    plan = generate_pilot_plan(config_path=config_path, seed=seed)
    if not isinstance(plan, dict) or "samples" not in plan:
        raise CaptureError("camera_pose_sampler did not return a samples plan")
    return plan


def _goal_candidates(goal: dict[str, Any], planned: dict[str, Any]) -> list[dict[str, Any]]:
    candidates = planned.get("candidates")
    if isinstance(candidates, list) and candidates:
        return [dict(item) for item in candidates]
    return [dict(planned)]


def capture_pilot(
    config_path: Path,
    output_root: Path,
    run_name: str,
    seed: int,
    count: int,
) -> Path:
    if count != 10:
        raise CaptureError("Formal pilot mode requires exactly 10 images")
    config = load_config(config_path)
    configured_output = Path(config["paths"]["output_root"]).resolve()
    output_root = output_root.resolve()
    if output_root != configured_output:
        # The CLI is kept configurable, but a caller must still deliberately
        # choose one root; this run records the actual destination.
        config["paths"]["output_root"] = str(output_root)
    output_root.mkdir(parents=True, exist_ok=True)
    final_dir = output_root / run_name
    staging_dir = output_root / f".{run_name}.staging_{os.getpid()}"
    if final_dir.exists() or staging_dir.exists():
        raise FileExistsError(f"Refusing to overwrite an existing run: {final_dir}")
    staging_dir.mkdir(mode=0o755)
    for directory in ("images", "labels", "instance_masks", "overlays", "metadata", "evidence"):
        (staging_dir / directory).mkdir()

    runtime_root = Path(tempfile.mkdtemp(prefix="uav_dataset_runtime_", dir="/tmp"))
    success = False
    try:
        derivation = prepare(config_path, runtime_root)
        id_map_rows = list(derivation.pop("id_map"))
        truth = load_truth(config, id_map_rows)
        plan = _load_plan(config_path, seed)
        planned_samples = list(plan["samples"])
        goals = list(config["pilot"]["goals"])
        if len(planned_samples) != 10 or len(goals) != 10:
            raise CaptureError("Pilot plan and configuration must each have 10 goals")
        if [item.get("goal", {}).get("name", item.get("name")) for item in planned_samples] != [goal["name"] for goal in goals]:
            # Match by name when the sampler includes extra ordering metadata.
            by_name = {item.get("goal", {}).get("name", item.get("name")): item for item in planned_samples}
            planned_samples = [by_name[goal["name"]] for goal in goals]

        id_map_csv = staging_dir / "id_map.csv"
        with id_map_csv.open("x", encoding="utf-8", newline="") as handle:
            writer = csv.DictWriter(handle, fieldnames=["label_id", "human_id", "target_uid", "room", "pose_type", "support"])
            writer.writeheader()
            writer.writerows(id_map_rows)
        shutil.copyfile(config_path, staging_dir / "config_snapshot.yaml")
        atomic_write_text(
            staging_dir / "dataset.yaml",
            "# Pilot artifacts; train/val/test grouping is deferred to the batch stage.\n"
            "names:\n  0: game_figure\n",
        )
        atomic_write_json(staging_dir / "capture_plan.json", plan)
        atomic_write_json(staging_dir / "world_derivation.json", derivation)

        manifest_path = staging_dir / "manifest.jsonl"
        measured_infos: dict[str, dict[str, Any]] = {}
        sample_poses: list[dict[str, Any]] = []
        protected_before = {
            name: sha256_file(Path(path))
            for name, path in {
                "source_world": config["paths"]["source_world"],
                "coordinates_csv": config["paths"]["coordinates_csv"],
                "layout_json": config["paths"]["layout_json"],
                "uav_sdf": config["paths"]["uav_sdf"],
            }.items()
        }
        rejected: list[dict[str, Any]] = []
        session = GazeboCaptureSession(config, runtime_root, staging_dir / "evidence" / "gazebo_server.log")
        with session:
            for sample_index, (goal, planned) in enumerate(zip(goals, planned_samples), start=1):
                sample_id = f"{sample_index:06d}"
                accepted: dict[str, Any] | None = None
                maximum = int(config["capture"]["maximum_candidate_frames_per_goal"])
                for candidate_index, candidate in enumerate(_goal_candidates(goal, planned)[:maximum], start=1):
                    geometry = _geometry_from_candidate(candidate)
                    if bool(config["capture"]["require_collision_free_pose"]) and not geometry["pose_collision_free"]:
                        rejected.append({"goal": goal["name"], "candidate": candidate_index, "reason": "geometry collision check failed"})
                        continue
                    if bool(config["capture"]["require_geometry_path"]) and not (geometry["reachable"] and geometry["path_verified"]):
                        rejected.append({"goal": goal["name"], "candidate": candidate_index, "reason": "geometry path check failed"})
                        continue
                    body_pose = _candidate_body_pose(candidate)
                    pose_result = session.set_body_pose(body_pose)
                    frame_data = session.capture_synchronized()
                    streams = frame_data["streams"]
                    try:
                        rgb = decode_gazebo_rgb(streams["rgb"])
                        mask = decode_semantic_label_map(streams["mask"])
                        visible = decode_labeled_boxes(
                            streams["visible_boxes"], maximum_corner_inclusive=True
                        )
                        full = decode_labeled_boxes(
                            streams["full_boxes"], maximum_corner_inclusive=False
                        )
                        policy = AnnotationPolicy(
                            visible_box_edge_tolerance_px=2.0,
                            minimum_mask_visible_iou=float(config["capture"]["visible_box_iou_threshold"]),
                            full_visible_edge_tolerance_px=float(config["capture"]["partial_bbox_edge_delta_px"]),
                            minimum_visible_pixels=int(config["capture"]["min_visible_pixels"]),
                        )
                        annotations = build_frame_annotations(mask, visible, full, truth, policy=policy)
                        matches, match_reason = goal_matches(goal, candidate, annotations, truth)
                    except Exception as error:
                        annotations = None
                        matches, match_reason = False, f"annotation exception: {type(error).__name__}: {error}"
                        rgb = mask = None
                    restoration = session.restore_home()
                    if annotations is None or rgb is None or mask is None or not annotations.valid or not matches:
                        rejected.append({
                            "goal": goal["name"],
                            "candidate": candidate_index,
                            "reason": match_reason,
                            "annotation_errors": list(annotations.errors) if annotations else [],
                            "stamp": _stamp_dict(frame_data["stamp"]),
                            "restoration": restoration,
                        })
                        continue
                    sensor_pose = sensor_pose_from_body(config, body_pose)
                    humans, detections = _annotation_people(annotations, truth, sensor_pose, config["camera"], goal, candidate)
                    accepted = {
                        "candidate": candidate,
                        "geometry": geometry,
                        "body_pose": body_pose,
                        "sensor_pose": sensor_pose,
                        "pose_result": pose_result,
                        "frame_data": frame_data,
                        "streams": streams,
                        "rgb": rgb,
                        "mask": mask,
                        "annotations": annotations,
                        "humans": humans,
                        "detections": detections,
                        "goal_match_reason": match_reason,
                        "restoration": restoration,
                        "candidate_index": candidate_index,
                    }
                    break
                if accepted is None:
                    raise CaptureError(f"No reliable candidate satisfied pilot goal {goal['name']}")

                body_pose = accepted["body_pose"]
                sensor_pose = accepted["sensor_pose"]
                frame_data = accepted["frame_data"]
                streams = accepted["streams"]
                detections = accepted["detections"]
                annotations = accepted["annotations"]
                image_path = staging_dir / "images" / f"{sample_id}.png"
                label_path = staging_dir / "labels" / f"{sample_id}.txt"
                mask_path = staging_dir / "instance_masks" / f"{sample_id}.png"
                overlay_path = staging_dir / "overlays" / f"{sample_id}.png"
                metadata_path = staging_dir / "metadata" / f"{sample_id}.json"
                image_payload = _png_bytes(accepted["rgb"], "RGB")
                overlay_payload = _draw_overlay(accepted["rgb"], detections, sample_id)
                write_bytes_exclusive_atomic(image_path, image_payload)
                write_yolo_labels_exclusive(label_path, annotations)
                write_label_map_png_exclusive(mask_path, accepted["mask"])
                write_bytes_exclusive_atomic(overlay_path, overlay_payload)
                label_payload = label_path.read_bytes()
                mask_payload = mask_path.read_bytes()
                for key in ("rgb_info", "instance_info", "visible_info", "full_info"):
                    measured_infos.setdefault(key, _camera_info_dict(streams[key]))

                stamp = frame_data["stamp"]
                all_stamps = {name: _stamp_dict(_stamp(streams[name])) for name in REQUIRED_STREAMS}
                body_quaternion = _quaternion_from_yaw(body_pose[3])
                sensor_quaternion = _quaternion_from_yaw(sensor_pose[3])
                metadata = {
                    "schema_version": "1.0",
                    "created_utc": utc_now(),
                    "run_id": run_name,
                    "seed": seed,
                    "sample_id": sample_id,
                    "goal": {
                        **goal,
                        "target_human_id": _target_human_id(goal, accepted["candidate"]),
                        "candidate_index": accepted["candidate_index"],
                        "acceptance_evidence": accepted["goal_match_reason"],
                    },
                    "paths": {
                        "image": _relative(image_path, staging_dir),
                        "label": _relative(label_path, staging_dir),
                        "instance_mask": _relative(mask_path, staging_dir),
                        "overlay": _relative(overlay_path, staging_dir),
                        "metadata": _relative(metadata_path, staging_dir),
                    },
                    "file_hashes": {
                        "image_sha256": _sha256_bytes(image_payload),
                        "label_sha256": _sha256_bytes(label_payload),
                        "mask_sha256": _sha256_bytes(mask_payload),
                        "overlay_sha256": _sha256_bytes(overlay_payload),
                    },
                    "world": {
                        "name": config["world"]["name"],
                        "source_scene_version": config["world"]["source_version"],
                        "source_world_sha256": derivation["source_world_sha256"],
                        "derived_world_sha256": derivation["derived_world_sha256"],
                        "frame": "gazebo_world",
                    },
                    "simulation": {
                        "stamp": _stamp_dict(stamp),
                        "iteration": frame_data["iteration"],
                        "paused": frame_data["paused"],
                        "step_size_s": frame_data["step_size_s"],
                        "step_size_source": frame_data["step_size_source"],
                        "reported_world_stats_step_size_s": frame_data[
                            "reported_world_stats_step_size_s"
                        ],
                    },
                    "camera": {
                        "body_pose_world": {
                            "position_m": body_pose[:3],
                            "rpy_rad": [0.0, 0.0, body_pose[3]],
                            "quaternion_xyzw": body_quaternion,
                        },
                        "sensor_pose_world": {
                            "position_m": sensor_pose[:3],
                            "rpy_rad": [0.0, 0.0, sensor_pose[3]],
                            "quaternion_xyzw": sensor_quaternion,
                        },
                        "world_optical_axis": [math.cos(sensor_pose[3]), math.sin(sensor_pose[3]), 0.0],
                        "world_optical_transform": {
                            "parent": "gazebo_camera_sensor_frame",
                            "child": "ros_camera_optical_frame",
                            "translation_m": [0.0, 0.0, 0.0],
                            "rotation_optical_from_gazebo": [[0, -1, 0], [0, 0, -1], [1, 0, 0]],
                            "quaternion_xyzw_sensor_to_optical": [-0.5, 0.5, -0.5, 0.5],
                        },
                        "optical_frame": {
                            "sensor_to_optical_quaternion_xyzw": [-0.5, 0.5, -0.5, 0.5],
                            "gazebo_axes": "+X forward, +Y left, +Z up",
                            "ros_optical_axes": "+Z forward, +X right, +Y down",
                        },
                        "K": [
                            config["camera"]["intrinsics"]["fx"], 0.0, config["camera"]["intrinsics"]["cx"],
                            0.0, config["camera"]["intrinsics"]["fy"], config["camera"]["intrinsics"]["cy"],
                            0.0, 0.0, 1.0,
                        ],
                        "K_source": config["camera"]["intrinsics"].get("source", "gazebo_camera_info"),
                        "D": config["camera"]["distortion"],
                        "resolution": [config["camera"]["width"], config["camera"]["height"]],
                        "horizontal_fov_rad": config["camera"]["horizontal_fov_rad"],
                        "vertical_fov_rad": config["camera"]["vertical_fov_rad"],
                        "clip_m": [config["camera"]["near_clip_m"], config["camera"]["far_clip_m"]],
                        "encoding": config["camera"]["encoding"],
                        "sensor_names": {
                            "rgb": config["camera"]["rgb_sensor_name"],
                            "instance": config["camera"]["instance_sensor_name"],
                            "visible_2d": config["camera"]["visible_box_sensor_name"],
                            "full_2d": config["camera"]["full_box_sensor_name"],
                        },
                        "measured_camera_info": {name: _camera_info_dict(streams[name]) for name in ("rgb_info", "instance_info", "visible_info", "full_info")},
                    },
                    "actual_visible_human_ids": [
                        truth[label_id]["human_id"]
                        for label_id in annotations.visible_label_ids
                    ],
                    "detections": detections,
                    "humans": accepted["humans"],
                    "geometry_validation": accepted["geometry"],
                    "capture_validation": {
                        "all_stream_stamps": all_stamps,
                        "exact_stamp_match": len({tuple(value.values()) for value in all_stamps.values()}) == 1,
                        "dimensions_pass": accepted["rgb"].shape == (480, 640, 3) and accepted["mask"].shape == (480, 640),
                        "mask_visible_box_match": annotations.valid,
                        "labels_in_id_map": not annotations.errors,
                        "camera_pose_verified": accepted["pose_result"]["verified"],
                        "horizontal_axis_z": 0.0,
                        "roll_rad": 0.0,
                        "pitch_rad": 0.0,
                        "stale_frame_rejected": frame_data["stamp"] > frame_data["warmup_stamp"],
                        "warmup_discarded": True,
                        "warmup_stamp": _stamp_dict(frame_data["warmup_stamp"]),
                        "advance_evidence": frame_data["advances"],
                        "sensor_header_data_unique": {name: _header_data(streams[name]) for name in REQUIRED_STREAMS},
                    },
                    "restoration": accepted["restoration"],
                    "label_policy": {
                        "yolo_class_id": 0,
                        "yolo_class_name": "game_figure",
                        "persistent_label_range": [1, 120],
                        "background_label": 0,
                        "mask_byte_index": 2,
                        "annotation_policy": asdict(annotations.policy),
                    },
                }
                atomic_write_json(metadata_path, metadata)
                metadata_hash = sha256_file(metadata_path)
                manifest_record = {
                    "sample_id": sample_id,
                    "goal": goal["name"],
                    "paths": metadata["paths"],
                    "stamp": metadata["simulation"]["stamp"],
                    "iteration": metadata["simulation"]["iteration"],
                    "visible_human_ids": metadata["actual_visible_human_ids"],
                    "detection_count": len(detections),
                    "hashes": {**metadata["file_hashes"], "metadata_sha256": metadata_hash},
                    "metadata_sha256": metadata_hash,
                }
                with manifest_path.open("a", encoding="utf-8") as handle:
                    handle.write(json.dumps(manifest_record, ensure_ascii=False, separators=(",", ":")) + "\n")
                    handle.flush()
                    os.fsync(handle.fileno())
                sample_poses.append({
                    "sample_id": sample_id,
                    "body_position_m": body_pose[:3],
                    "sensor_position_m": sensor_pose[:3],
                    "yaw_rad": sensor_pose[3],
                    "roll_rad": 0.0,
                    "pitch_rad": 0.0,
                })

        protected_after = {
            name: sha256_file(Path(path))
            for name, path in {
                "source_world": config["paths"]["source_world"],
                "coordinates_csv": config["paths"]["coordinates_csv"],
                "layout_json": config["paths"]["layout_json"],
                "uav_sdf": config["paths"]["uav_sdf"],
            }.items()
        }
        if protected_before != protected_after:
            raise CaptureError(f"Protected source file changed during capture: before={protected_before}, after={protected_after}")
        atomic_write_json(staging_dir / "evidence" / "source_integrity.json", {
            "status": "PASS",
            "before": protected_before,
            "after": protected_after,
            "all_unchanged": True,
        })
        atomic_write_json(staging_dir / "evidence" / "rejected_candidates.json", rejected)
        contract = _camera_contract(config, measured_infos, sample_poses)
        atomic_write_json(staging_dir / "camera_contract.json", contract)
        atomic_write_json(staging_dir / "quality_report.json", {
            "status": "PENDING_VALIDATION",
            "actual_success_count": count,
            "validation_required": True,
            "generated_utc": utc_now(),
        })
        if len(list((staging_dir / "images").glob("*.png"))) != 10:
            raise CaptureError("Commit guard expected exactly 10 formal RGB images")
        os.replace(staging_dir, final_dir)
        success = True
        return final_dir
    finally:
        shutil.rmtree(runtime_root, ignore_errors=True)
        if not success:
            shutil.rmtree(staging_dir, ignore_errors=True)


def _batch_guard(config: dict[str, Any], output_root: Path, enabled: bool) -> None:
    if not enabled:
        raise CaptureError("Batch mode is disabled by default; pass --enable-batch explicitly")
    quality = output_root / "reports" / "capture_quality.json"
    if not quality.exists():
        raise CaptureError("Batch mode requires a prior machine-readable Pilot PASS")
    quality_data = json.loads(quality.read_text(encoding="utf-8"))
    if quality_data.get("status", quality_data.get("overall_status")) != "PASS":
        raise CaptureError("Batch mode requires a prior machine-readable Pilot PASS")
    camera_validation = output_root / "reports" / "camera_alignment_validation.json"
    if not camera_validation.is_file():
        raise CaptureError("Batch mode requires the horizontal UAV camera validation report")
    camera_data = json.loads(camera_validation.read_text(encoding="utf-8"))
    camera_status = str(
        camera_data.get("uav_camera_status")
        or camera_data.get("status")
        or camera_data.get("overall_status")
        or ""
    ).upper()
    if "PASS" not in camera_status:
        raise CaptureError(
            f"Batch mode requires the current UAV horizontal-camera PASS; got {camera_status!r}"
        )


def main() -> int:
    def terminate(_signum: int, _frame: Any) -> None:
        raise KeyboardInterrupt("capture termination requested")

    signal.signal(signal.SIGTERM, terminate)
    signal.signal(signal.SIGHUP, terminate)
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=Path(__file__).with_name("config.yaml"))
    parser.add_argument("--mode", choices=("pilot", "batch"), required=True)
    parser.add_argument("--count", type=int, default=10)
    parser.add_argument("--seed", type=int)
    parser.add_argument("--output", type=Path)
    parser.add_argument("--run-name")
    parser.add_argument("--resume", action="store_true")
    parser.add_argument("--enable-batch", action="store_true")
    args = parser.parse_args()
    config_path = args.config.resolve()
    config = load_config(config_path)
    output_root = (args.output or Path(config["paths"]["output_root"])).resolve()
    seed = int(args.seed if args.seed is not None else config["pilot"]["seed"])
    if args.mode == "batch":
        _batch_guard(config, output_root, args.enable_batch)
        try:
            from batch_capture import capture_batch
        except ImportError:  # pragma: no cover - package-style execution
            from .batch_capture import capture_batch
        run_name = args.run_name or datetime.now(timezone.utc).strftime("batch_%Y%m%d_%H%M%S")
        result = capture_batch(
            config_path, output_root, run_name, seed, args.count, resume=args.resume
        )
        print(f"BATCH CAPTURE PHASE COMPLETE: {result}")
        return 0
    if args.resume:
        raise CaptureError("Pilot mode does not support resume")
    run_name = args.run_name or datetime.now(timezone.utc).strftime("pilot_%Y%m%d_%H%M%S")
    if not run_name.startswith("pilot_") or "/" in run_name or run_name in {".", ".."}:
        raise CaptureError(f"Unsafe pilot run name: {run_name}")
    result = capture_pilot(config_path, output_root, run_name, seed, args.count)
    print(f"PILOT CAPTURE COMPLETE: {result}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
