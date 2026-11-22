"""PyQt5 onboard-camera window, manual input, and lossless image capture."""

from __future__ import annotations

import bisect
import fcntl
from collections import deque
from dataclasses import dataclass
from datetime import datetime, timezone
import json
import math
import os
from pathlib import Path
import signal
import time
from typing import Any
import uuid

import numpy as np
from PIL import Image as PillowImage
from PyQt5.QtCore import QEvent, Qt, QTimer
from PyQt5.QtGui import QImage, QMouseEvent, QPixmap, QPainter, QColor
from PyQt5.QtWidgets import QApplication, QLabel, QVBoxLayout, QWidget
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, String

from .common import LOG_ROOT, RAW_PHOTO_ROOT, control_topic, stamp_to_ns, utc_now, write_json_atomic
from .math3d import (
    normalized_quaternion,
    pose_record,
    quaternion_slerp,
    relative_pose,
)
from .supervisor import STATUS_QOS
from .yolo_detector import LatestFrameDetector, draw_detections


IMAGE_FORMATS = {
    "rgb8": ("RGB", "RGB", 3),
    "bgr8": ("RGB", "BGR", 3),
    "rgba8": ("RGBA", "RGBA", 4),
    "bgra8": ("RGBA", "BGRA", 4),
    "mono8": ("L", "L", 1),
}
MOVEMENT_KEYS = {
    Qt.Key_W,
    Qt.Key_S,
    Qt.Key_A,
    Qt.Key_D,
    Qt.Key_Q,
    Qt.Key_E,
    Qt.Key_R,
    Qt.Key_F,
}


@dataclass(frozen=True)
class CameraFrame:
    """Detached ROS image and its original, unannotated pixels."""

    stamp_ns: int
    stamp_sec: int
    stamp_nanosec: int
    frame_id: str
    width: int
    height: int
    encoding: str
    step: int
    received_monotonic: float
    received_utc: str
    image: PillowImage.Image


@dataclass(frozen=True)
class PoseSample:
    """One body ground-truth sample; quaternion order is x,y,z,w."""

    stamp_ns: int
    position: np.ndarray
    quaternion: np.ndarray
    frame_id: str
    child_frame_id: str
    received_monotonic: float


@dataclass(frozen=True)
class PoseMatch:
    position: np.ndarray
    quaternion: np.ndarray
    frame_id: str
    child_frame_id: str
    details: dict[str, Any]


def decode_image(message: Image) -> PillowImage.Image:
    """Decode supported ROS encodings while honoring the per-row step/padding."""
    if message.encoding not in IMAGE_FORMATS:
        supported = ", ".join(sorted(IMAGE_FORMATS))
        raise ValueError(f"unsupported image encoding {message.encoding!r}; supported: {supported}")
    mode, raw_mode, channels = IMAGE_FORMATS[message.encoding]
    width, height, step = int(message.width), int(message.height), int(message.step)
    if width <= 0 or height <= 0 or step < width * channels:
        raise ValueError("invalid image width, height, or row step")
    expected = step * height
    if len(message.data) != expected:
        raise ValueError(f"image payload has {len(message.data)} bytes; expected {expected}")
    decoded = PillowImage.frombytes(
        mode,
        (width, height),
        bytes(message.data),
        "raw",
        raw_mode,
        step,
        1,
    )
    return decoded.copy()


def _pose_from_record(value: Any) -> tuple[np.ndarray, np.ndarray] | None:
    try:
        position = value["position_m"]
        quaternion = value["quaternion_xyzw"]
        p = np.array((position["x"], position["y"], position["z"]), dtype=float)
        q = normalized_quaternion(
            (quaternion["x"], quaternion["y"], quaternion["z"], quaternion["w"])
        )
    except (KeyError, TypeError, ValueError):
        return None
    if not np.all(np.isfinite(p)):
        return None
    return p, q


def match_pose(
    samples: list[PoseSample], image_stamp_ns: int, max_delta_seconds: float
) -> PoseMatch | None:
    """Interpolate a bracket, otherwise use only a bounded nearest sample."""
    if not samples:
        return None
    maximum_ns = int(max_delta_seconds * 1_000_000_000)
    stamps = [sample.stamp_ns for sample in samples]
    index = bisect.bisect_left(stamps, image_stamp_ns)
    if index < len(samples) and samples[index].stamp_ns == image_stamp_ns:
        sample = samples[index]
        return PoseMatch(
            sample.position.copy(),
            sample.quaternion.copy(),
            sample.frame_id,
            sample.child_frame_id,
            {
                "method": "exact_timestamp",
                "matched_stamp_ns": sample.stamp_ns,
                "time_error_seconds": 0.0,
                "max_allowed_delta_seconds": max_delta_seconds,
            },
        )

    before = samples[index - 1] if index > 0 else None
    after = samples[index] if index < len(samples) else None
    if before is not None and after is not None:
        before_delta = image_stamp_ns - before.stamp_ns
        after_delta = after.stamp_ns - image_stamp_ns
        same_frames = (
            before.frame_id == after.frame_id
            and before.child_frame_id == after.child_frame_id
        )
        span = after.stamp_ns - before.stamp_ns
        if (
            same_frames
            and span > 0
            and before_delta <= maximum_ns
            and after_delta <= maximum_ns
        ):
            fraction = before_delta / span
            position = before.position + fraction * (after.position - before.position)
            quaternion = quaternion_slerp(before.quaternion, after.quaternion, fraction)
            return PoseMatch(
                position,
                quaternion,
                before.frame_id,
                before.child_frame_id,
                {
                    "method": "bracket_position_linear_quaternion_slerp",
                    "before_stamp_ns": before.stamp_ns,
                    "after_stamp_ns": after.stamp_ns,
                    "before_delta_seconds": before_delta / 1_000_000_000,
                    "after_delta_seconds": after_delta / 1_000_000_000,
                    "interpolation_fraction": fraction,
                    "time_error_seconds": 0.0,
                    "max_allowed_delta_seconds": max_delta_seconds,
                },
            )

    candidates = [sample for sample in (before, after) if sample is not None]
    nearest = min(candidates, key=lambda sample: abs(sample.stamp_ns - image_stamp_ns))
    signed_delta_ns = nearest.stamp_ns - image_stamp_ns
    if abs(signed_delta_ns) > maximum_ns:
        return None
    return PoseMatch(
        nearest.position.copy(),
        nearest.quaternion.copy(),
        nearest.frame_id,
        nearest.child_frame_id,
        {
            "method": "bounded_nearest_sample",
            "matched_stamp_ns": nearest.stamp_ns,
            "time_error_seconds": signed_delta_ns / 1_000_000_000,
            "absolute_time_error_seconds": abs(signed_delta_ns) / 1_000_000_000,
            "max_allowed_delta_seconds": max_delta_seconds,
        },
    )


class CaptureRosNode(Node):
    """Bridge ROS messages to the Qt window and publish control intentions."""

    def __init__(self, drone: int) -> None:
        suffix = uuid.uuid4().hex[:8]
        super().__init__(f"capture_gui_drone_{drone}_{os.getpid()}_{suffix}")
        self.drone = drone
        self.sink: CaptureWindow | None = None
        self.intent_publisher = self.create_publisher(
            String, control_topic(drone, "input_intent"), 10
        )
        self.action_publisher = self.create_publisher(
            String, control_topic(drone, "action"), 10
        )
        self.mouse_mode_publisher = self.create_publisher(Bool, control_topic(drone, "mouse_mode"), 10)
        self.create_subscription(
            String, control_topic(drone, "status"), self._on_status, STATUS_QOS
        )
        self.create_subscription(
            String, control_topic(drone, "run_info"), self._on_run_info, STATUS_QOS
        )
        if drone == 0:
            self.create_subscription(String, "/mission_planner/live_viewpoint", self._on_room_state, 1)
            self.create_subscription(String, "/mission_planner/auto_room/status", self._on_auto_room, STATUS_QOS)
        self.create_subscription(
            Odometry,
            f"/evaluation/drone_{drone}/ground_truth",
            self._on_odometry,
            qos_profile_sensor_data,
        )
        self.create_subscription(
            Image,
            f"/drone_{drone}/image",
            self._on_image,
            qos_profile_sensor_data,
        )

    def _json_message(self, message: String, kind: str) -> dict[str, Any] | None:
        try:
            value = json.loads(message.data)
            if not isinstance(value, dict):
                raise ValueError("JSON root is not an object")
            return value
        except (json.JSONDecodeError, ValueError) as exc:
            self.get_logger().warning(f"Ignoring invalid {kind}: {exc}")
            return None

    def _on_status(self, message: String) -> None:
        value = self._json_message(message, "status")
        if value is not None and self.sink is not None:
            self.sink.receive_status(value)

    def _on_run_info(self, message: String) -> None:
        value = self._json_message(message, "run_info")
        if value is not None and self.sink is not None:
            self.sink.receive_run_info(value)

    def _on_room_state(self, message: String) -> None:
        value = self._json_message(message, "live_viewpoint")
        if value is not None and self.sink is not None:
            self.sink.receive_room_state(value)

    def _on_auto_room(self, message: String) -> None:
        value = self._json_message(message, "auto_room/status")
        if value is not None and self.sink is not None:
            self.sink.receive_auto_room(value)

    def _on_odometry(self, message: Odometry) -> None:
        if self.sink is not None:
            self.sink.receive_odometry(message)

    def _on_image(self, message: Image) -> None:
        if self.sink is not None:
            self.sink.receive_image(message)

    def publish_intent(self, value: dict[str, Any]) -> None:
        self.intent_publisher.publish(String(data=json.dumps(value, ensure_ascii=False)))

    def publish_action(self, value: dict[str, Any]) -> None:
        self.action_publisher.publish(String(data=json.dumps(value, ensure_ascii=False)))


class CaptureWindow(QWidget):
    """Single focused operation window for camera, keyboard, mouse, and Space capture."""

    MOUSE_STOP_TIMEOUT = 0.12
    MOUSE_SENSITIVITY_RAD_PER_PIXEL = 0.0020

    def __init__(self, args: Any, ros_node: CaptureRosNode) -> None:
        super().__init__()
        self.args = args
        self.ros_node = ros_node
        self.drone = int(args.drone)
        output_value = getattr(args, "output", None)
        self.output_root = Path(output_value).expanduser().resolve() if output_value else RAW_PHOTO_ROOT
        self.image_max_age = float(getattr(args, "image_max_age", 0.75))
        self.pose_max_delta = float(getattr(args, "pose_max_delta", 0.075))
        if not math.isfinite(self.image_max_age) or self.image_max_age <= 0.0:
            raise ValueError("image_max_age must be finite and positive")
        if not math.isfinite(self.pose_max_delta) or self.pose_max_delta <= 0.0:
            raise ValueError("pose_max_delta must be finite and positive")

        self.source_id = f"capture_gui_drone_{self.drone}_{os.getpid()}_{uuid.uuid4().hex[:8]}"
        self.intent_sequence = 0
        self.action_sequence = 0
        self.pressed_keys: set[int] = set()
        self.input_enabled = True
        self.closing = False
        self.shutdown_complete = False
        self.mouse_dragging = False
        self.mouse_last_x: int | None = None
        self.mouse_last_event_at = -math.inf
        self.mouse_yaw = 0.0
        self.max_mouse_yaw = 0.30
        self.integrated_mouse = bool(getattr(args, "integrated_mouse", False))
        self.integrated_mouse_requested = False
        self.last_mouse_heartbeat = 0.0

        self.status: dict[str, Any] = {}
        self.status_received_at = -math.inf
        self.mode_state: tuple[bool, bool] | None = None
        self.run_info: dict[str, Any] = {}
        self.run_info_signature = ""
        self.active_run_id: str | None = None
        self.room_session_id: str | None = None
        self.live_region_id: int | None = None
        self.auto_room_status: dict[str, Any] = {}
        self.current_frame: CameraFrame | None = None
        self.current_qimage: QImage | None = None
        self.image_arrivals: deque[float] = deque(maxlen=64)
        self.last_image_stamp_ns: int | None = None
        self.clock_rewind_pending = False
        self.pose_samples: list[PoseSample] = []
        self.latest_pose_stamp_ns: int | None = None
        self.latest_pose_received_at = -math.inf

        self.session_path: Path | None = None
        self.session_data: dict[str, Any] | None = None
        self.metadata_path: Path | None = None
        self.next_image_index = 1
        self.saved_stamps: set[int] = set()
        self.saved_count = 0
        self.latest_filename = "-"
        self.observed_frame_ids: set[str] = set()
        self.observed_formats: set[tuple[int, int, str, int]] = set()
        self.detector = LatestFrameDetector(args.weights, args.conf, args.imgsz, args.device, args.detect_fps) if getattr(args, "detect", False) else None
        self.detected_qimage: QImage | None = None
        self.detected_stamp: int | None = None
        title = f"Collaborative UAV Search — drone_{self.drone} Onboard Camera"
        if self.integrated_mouse:
            title += " — KEYBOARD_YAW (press M to switch)"
        self.setWindowTitle(title)
        # The default client area fits one native 640x480 frame plus layout margins.
        self.setMinimumSize(336, 256)
        self.resize(656, 496)
        self.setFocusPolicy(Qt.StrongFocus)
        self.setMouseTracking(True)
        self.image_label = QLabel(self)
        self.image_label.setAlignment(Qt.AlignCenter)
        self.image_label.setStyleSheet("background: #101216;")
        self.image_label.setMinimumSize(320, 240)
        self.image_label.setFocusPolicy(Qt.NoFocus)
        self.image_label.setAttribute(Qt.WA_TransparentForMouseEvents, True)
        layout = QVBoxLayout(self)
        layout.setContentsMargins(8, 8, 8, 8)
        layout.addWidget(self.image_label)

        self.intent_timer = QTimer(self)
        self.intent_timer.setInterval(50)
        self.intent_timer.timeout.connect(self._intent_tick)
        self.intent_timer.start()
        self.mouse_timeout_timer = QTimer(self)
        self.mouse_timeout_timer.setSingleShot(True)
        self.mouse_timeout_timer.setInterval(round(self.MOUSE_STOP_TIMEOUT * 1000))
        self.mouse_timeout_timer.timeout.connect(self._expire_mouse_motion)
        self.terminal_status_timer = QTimer(self)
        self.terminal_status_timer.setInterval(1000)
        self.terminal_status_timer.timeout.connect(self._print_terminal_status)
        self.terminal_status_timer.start()
        self.detection_timer = QTimer(self)
        self.detection_timer.setInterval(40)
        self.detection_timer.timeout.connect(self.render_display)
        if self.detector is not None:
            self.detection_timer.start()
        app = QApplication.instance()
        if app is not None:
            app.applicationStateChanged.connect(self._application_state_changed)

    @property
    def keyboard_active(self) -> bool:
        return bool(self.status.get("keyboard_active", False))

    @property
    def mouse_active(self) -> bool:
        return bool(self.status.get("mouse_yaw_active", False))

    def _focus_valid(self) -> bool:
        return bool(
            self.input_enabled
            and not self.closing
            and self.isVisible()
            and self.isActiveWindow()
            and not self.isMinimized()
        )

    def _set_notice(self, text: str, warning: bool = False, duration: float = 3.0) -> None:
        """Print event feedback without drawing anything over the camera image."""
        del duration
        prefix = "WARNING" if warning else "INFO"
        print(f"[{prefix}] {text}", flush=True)

    def _input_values(self) -> dict[str, float | bool]:
        focused = self._focus_valid()
        if not focused or not self.keyboard_active:
            return {
                "focus": focused,
                "forward": 0.0,
                "left": 0.0,
                "vertical": 0.0,
                "keyboard_yaw": 0.0,
                "mouse_yaw": 0.0,
                "mouse_dragging": False,
            }
        forward = float((Qt.Key_W in self.pressed_keys) - (Qt.Key_S in self.pressed_keys))
        left = float((Qt.Key_A in self.pressed_keys) - (Qt.Key_D in self.pressed_keys))
        vertical = float((Qt.Key_R in self.pressed_keys) - (Qt.Key_F in self.pressed_keys))
        keyboard_yaw = float((Qt.Key_Q in self.pressed_keys) - (Qt.Key_E in self.pressed_keys))
        if self.mouse_active:
            keyboard_yaw = 0.0
        return {
            "focus": True,
            "forward": forward,
            "left": left,
            "vertical": vertical,
            "keyboard_yaw": keyboard_yaw,
            "mouse_yaw": self.mouse_yaw if self.mouse_active and self.mouse_dragging else 0.0,
            "mouse_dragging": bool(self.mouse_active and self.mouse_dragging),
        }

    def publish_intent(self) -> None:
        values = self._input_values()
        value = {
            "source_id": self.source_id,
            "sequence": self.intent_sequence,
            **values,
        }
        self.intent_sequence += 1
        self.ros_node.publish_intent(value)

    def _intent_tick(self) -> None:
        now = time.monotonic()
        # A false mouse-mode message clears supervisor intent, so send it only
        # on transition/exit; repeated false messages would interrupt takeoff.
        if self.integrated_mouse and self.integrated_mouse_requested and now - self.last_mouse_heartbeat >= 0.2:
            self.ros_node.mouse_mode_publisher.publish(Bool(data=True))
            self.last_mouse_heartbeat = now
        if self.mouse_yaw and now - self.mouse_last_event_at >= self.MOUSE_STOP_TIMEOUT:
            self.mouse_yaw = 0.0
        self.publish_intent()

    def _expire_mouse_motion(self) -> None:
        """Stop yaw after 0.12 seconds without a new horizontal drag event."""
        if time.monotonic() - self.mouse_last_event_at >= self.MOUSE_STOP_TIMEOUT - 0.005:
            self.mouse_yaw = 0.0
            self.publish_intent()

    def publish_action(self, action: str) -> None:
        event_id = f"{self.source_id}:{self.action_sequence}:{uuid.uuid4().hex[:8]}"
        self.action_sequence += 1
        self.ros_node.publish_action({"action": action, "event_id": event_id, "issued": time.monotonic(), "run_id": self.active_run_id})

    def release_all_inputs(self, reason: str, release_focus: bool) -> None:
        """Clear every local motion edge and immediately publish a zero intent."""
        self.pressed_keys.clear()
        self.mouse_dragging = False
        self.mouse_last_x = None
        self.mouse_yaw = 0.0
        self.mouse_last_event_at = -math.inf
        self.mouse_timeout_timer.stop()
        if release_focus:
            self.input_enabled = False
        self.publish_intent()
        if reason:
            self._set_notice(reason, warning=False, duration=2.0)

    def receive_status(self, status: dict[str, Any]) -> None:
        run_id = str(status.get("run_id", "")).strip()
        if run_id and run_id != self.active_run_id:
            self._switch_run(run_id, None)
        new_mode = (
            bool(status.get("keyboard_active", False)),
            bool(status.get("mouse_yaw_active", False)),
        )
        if self.mode_state is not None and new_mode != self.mode_state:
            self.release_all_inputs("Control mode changed. Previous keyboard and mouse inputs cleared.", release_focus=False)
        self.mode_state = new_mode
        mode = str(status.get("control_mode",""))
        session = status.get("room_session_id")
        if session and session != self.room_session_id:
            self.room_session_id = session
            self.auto_room_status.clear()
        self.setWindowTitle(f"Collaborative UAV Search — drone_{self.drone}  ·  {mode}  ·  H search/pause · G next viewpoint · X cancel")
        self.setToolTip(str(self.auto_room_status.get("reason") or status.get("auto_reason", "")))
        self.status = status
        self.status_received_at = time.monotonic()

    def receive_auto_room(self, packet: dict[str, Any]) -> None:
        if not self.active_run_id or packet.get("run_id") != self.active_run_id:
            return
        # MA52 runs plan in gazebo_world_debug from the audited SDF; generated worlds plan in map.
        generated = (self.run_info.get("world") or {}).get("selection") == "generated"
        expected = ("map", "generated_sdf") if generated else ("gazebo_world_debug", "sdf_debug")
        if ((packet.get("frame_id"), packet.get("map_source")) != expected
                or packet.get("pose_source") != "gazebo_ground_truth" or self.clock_rewind_pending):
            return
        session = packet.get("room_session_id")
        if not session or (self.room_session_id and session != self.room_session_id):
            return
        if (not self.status.get("room_session_id") and self.live_region_id is not None
                and packet.get("region_id") != self.live_region_id):
            return
        self.room_session_id = session
        self.auto_room_status = packet
        self.render_display()

    def receive_room_state(self, decision: dict[str, Any]) -> None:
        if not self.active_run_id or decision.get("run_id") != self.active_run_id:
            return
        if decision.get("source") == "LIVE_RGB_SIM_POSE_DEBUG" and type(decision.get("region_id")) is int:
            self.live_region_id = decision["region_id"]
        if self.status.get("room_session_id"):
            return
        if self.auto_room_status:
            if (decision.get("region_id") == self.auto_room_status.get("region_id")
                    or decision.get("source") != "LIVE_RGB_SIM_POSE_DEBUG"):
                return
            self.auto_room_status = {}
            self.render_display()

    def receive_run_info(self, run_info: dict[str, Any]) -> None:
        run_id = str(run_info.get("run_id", "")).strip()
        if not run_id:
            self._set_notice("Ignoring run_info with no run_id", warning=True)
            return
        if run_id != self.active_run_id:
            self._switch_run(run_id, run_info)
        self.run_info = run_info
        limits = run_info.get("limits", {})
        try:
            yaw_limit = float(limits.get("yaw_rate_radps", self.max_mouse_yaw))
            if math.isfinite(yaw_limit) and yaw_limit > 0.0:
                self.max_mouse_yaw = yaw_limit
        except (TypeError, ValueError):
            pass
        signature = json.dumps(run_info, ensure_ascii=False, sort_keys=True)
        if signature != self.run_info_signature:
            self.run_info_signature = signature
            self._update_session_from_run_info()

    def _switch_run(self, run_id: str, run_info: dict[str, Any] | None) -> None:
        previous = self.active_run_id
        self.release_all_inputs("Simulation run changed. Inputs cleared.", release_focus=False)
        self._finalize_session("run_changed" if previous else "initial_run_selected")
        self.active_run_id = run_id
        self.room_session_id = None
        self.live_region_id = None
        self.auto_room_status.clear()
        self.image_label.clear()
        self.run_info = run_info or {}
        self.run_info_signature = ""
        self.pose_samples.clear()
        self.latest_pose_stamp_ns = None
        self.saved_stamps.clear()
        self.current_frame = None
        self.current_qimage = None
        self.detected_qimage = None
        self.detected_stamp = None
        if self.detector is not None:
            self.detector.reset()
        self.last_image_stamp_ns = None
        self.clock_rewind_pending = False
        self._create_session(run_id)
        self._set_notice(f"Capture session created: {self.session_path.name}", duration=4.0)

    def _camera_session_record(self) -> dict[str, Any]:
        world = self._world_record()
        configured = world.get("fixed_camera")
        camera = configured if isinstance(configured, dict) else {}
        try:
            width = int(camera["width"])
            height = int(camera["height"])
            hfov = float(camera["horizontal_fov_rad"])
            if width <= 0 or height <= 0 or not math.isfinite(hfov) or not 0.0 < hfov < math.pi:
                raise ValueError("invalid nominal dimensions or field of view")
        except (KeyError, TypeError, ValueError):
            width = height = None
            hfov = None
        if width is not None and height is not None and hfov is not None:
            fx = width / (2.0 * math.tan(hfov / 2.0))
            derived: dict[str, Any] | None = {
                "fx_px": fx,
                "fy_px": fx,
                "cx_px": (width - 1) / 2.0,
                "cy_px": (height - 1) / 2.0,
                "note": "derived with square pixels and centered principal point; nominal only",
            }
        else:
            derived = None
        pose = camera.get("pose_xyz_rpy")
        if not (
            isinstance(pose, (list, tuple))
            and len(pose) == 6
            and all(isinstance(value, (int, float)) and math.isfinite(float(value)) for value in pose)
        ):
            pose = [None] * 6
        return {
            "sensor_name": camera.get("sensor_name"),
            "topic": f"/drone_{self.drone}/image",
            "nominal_intrinsics_from_sdf": {
                "calibrated": False,
                "available": width is not None,
                "source": (
                    "run_info.world.fixed_camera copied from the launched drone.sdf; "
                    "no CameraInfo calibration was performed"
                ),
                "width_px": width,
                "height_px": height,
                "horizontal_fov_rad": hfov,
                "derived_pinhole_assumption": derived,
            },
            "fixed_extrinsic_body_to_camera_sensor": {
                "parent": camera.get("parent_link"),
                "child_sensor_name": camera.get("sensor_name"),
                "translation_m": {"x": pose[0], "y": pose[1], "z": pose[2]},
                "rpy_rad": {"roll": pose[3], "pitch": pose[4], "yaw": pose[5]},
                "source": "run_info.world.fixed_camera.pose_xyz_rpy from the launched drone.sdf",
                "gimbal_or_camera_joint": camera.get("gimbal_or_camera_joint"),
            },
            "nominal_update_rate_hz": camera.get("update_rate_hz"),
            "camera_info_interface": {
                "topic": str(camera.get("camera_info_topic_template", "")).replace(
                    "drone_N", f"drone_{self.drone}"
                ),
                "source": camera.get("camera_info_source"),
                "physical_calibration_performed": camera.get(
                    "physical_calibration_performed", False
                ),
            },
            "frame_chain": {
                "base": str(camera.get("base_frame_template", "")).replace(
                    "drone_N", f"drone_{self.drone}"
                ),
                "sensor": str(camera.get("sensor_frame_template", "")).replace(
                    "drone_N", f"drone_{self.drone}"
                ),
                "optical": str(camera.get("optical_frame_template", "")).replace(
                    "drone_N", f"drone_{self.drone}"
                ),
            },
            "frame_semantics": (
                "Image.header.frame_id is recorded verbatim and the launched SDF assigns the "
                "REP-103 camera_optical_frame (+Z forward, +X right, +Y down). The simulator "
                "publishes base_link -> camera_sensor_frame -> camera_optical_frame on /tf_static."
            ),
        }

    def _create_session(self, run_id: str) -> None:
        self.output_root.mkdir(parents=True, exist_ok=True)
        for _ in range(20):
            stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S_%fZ")
            name = f"session_{stamp}_{uuid.uuid4().hex[:8]}"
            path = self.output_root / name
            try:
                path.mkdir()
                break
            except FileExistsError:
                continue
        else:
            raise RuntimeError("Could not create a unique capture session directory")
        images = path / "images"
        try:
            images.mkdir()
            metadata = path / "metadata.jsonl"
            metadata.touch(exist_ok=False)
            if self.detector is not None:
                (path / "previews").mkdir()
                (path / "detections.jsonl").touch(exist_ok=False)
            self.session_path = path
            self.metadata_path = metadata
            self.saved_count = 0
            self.latest_filename = "-"
            self.next_image_index = 1
            self.observed_frame_ids.clear()
            self.observed_formats.clear()
            self.session_data = {
                "session_id": path.name,
                "run_id": run_id,
                "drone_id": self.drone,
                "created_utc": utc_now(),
                "mode": "manual_collection",
                "pose_source": "gazebo_ground_truth",
                "start_frame": "start_frame",
                "start_frame_origin": self.run_info.get("origin"),
                "origin_reference_for_images": "session.json#start_frame_origin",
                "world": self.run_info.get("world"),
                "pose_log": self.run_info.get("pose_log"),
                "quaternion_order": "x,y,z,w",
                "euler_convention": "R = Rz(yaw) Ry(pitch) Rx(roll); rx=roll, ry=pitch, rz=yaw",
                "position_unit": "meter",
                "angle_unit": "radian",
                "camera": self._camera_session_record(),
                "observed_image_frame_ids": [],
                "observed_image_formats": [],
                "capture_parameters": {
                    "image_max_wall_age_seconds": self.image_max_age,
                    "pose_max_delta_seconds": self.pose_max_delta,
                },
                "input_source_id": self.source_id,
                "images_saved": 0,
                "detector": self.detector.metadata() if self.detector else {"enabled": False},
            }
            write_json_atomic(path / "session.json", self.session_data)
        except BaseException:
            try:
                (path / "metadata.jsonl").unlink(missing_ok=True)
                images.rmdir()
                path.rmdir()
            except OSError:
                pass
            self.session_path = None
            self.metadata_path = None
            self.session_data = None
            raise

    def _update_session_from_run_info(self) -> None:
        if self.session_data is None or self.session_path is None:
            return
        self.session_data["run_id"] = self.active_run_id
        self.session_data["world"] = self.run_info.get("world")
        self.session_data["start_frame_origin"] = self.run_info.get("origin")
        self.session_data["pose_log"] = self.run_info.get("pose_log")
        self.session_data["odometry_topic"] = self.run_info.get("odometry_topic")
        self.session_data["odometry_frame_id"] = self.run_info.get("odometry_frame_id")
        self.session_data["odometry_child_frame_id"] = self.run_info.get("odometry_child_frame_id")
        self.session_data["body_reference_note"] = self.run_info.get("body_reference_note")
        self.session_data["camera"] = self._camera_session_record()
        write_json_atomic(self.session_path / "session.json", self.session_data)

    def _update_session_observations(self, frame: CameraFrame) -> None:
        if self.session_data is None or self.session_path is None:
            return
        image_format = (frame.width, frame.height, frame.encoding, frame.step)
        changed = False
        if frame.frame_id not in self.observed_frame_ids:
            self.observed_frame_ids.add(frame.frame_id)
            self.session_data["observed_image_frame_ids"] = sorted(self.observed_frame_ids)
            changed = True
        if image_format not in self.observed_formats:
            self.observed_formats.add(image_format)
            self.session_data["observed_image_formats"] = [
                {"width": item[0], "height": item[1], "encoding": item[2], "step": item[3]}
                for item in sorted(self.observed_formats)
            ]
            changed = True
        if changed:
            write_json_atomic(self.session_path / "session.json", self.session_data)

    def _finalize_session(self, reason: str) -> None:
        if self.session_data is None or self.session_path is None:
            return
        self.session_data.update(
            {
                "ended_utc": utc_now(),
                "end_reason": reason,
                "images_saved": self.saved_count,
                "latest_filename": self.latest_filename,
                "detector": self.detector.metadata() if self.detector else {"enabled": False},
            }
        )
        try:
            write_json_atomic(self.session_path / "session.json", self.session_data)
        except OSError as exc:
            print(f"Warning: could not update session.json: {exc}", flush=True)
        self.session_path = None
        self.metadata_path = None
        self.session_data = None

    def receive_odometry(self, message: Odometry) -> None:
        stamp_ns = stamp_to_ns(message.header.stamp)
        position = np.array(
            (
                message.pose.pose.position.x,
                message.pose.pose.position.y,
                message.pose.pose.position.z,
            ),
            dtype=float,
        )
        try:
            quaternion = normalized_quaternion(
                (
                    message.pose.pose.orientation.x,
                    message.pose.pose.orientation.y,
                    message.pose.pose.orientation.z,
                    message.pose.pose.orientation.w,
                )
            )
        except ValueError as exc:
            self._set_notice(f"Ignoring invalid ground-truth orientation: {exc}", warning=True)
            return
        if not np.all(np.isfinite(position)):
            self._set_notice("Ignoring ground-truth message with non-finite position", warning=True)
            return
        if self.latest_pose_stamp_ns is not None and stamp_ns + 100_000_000 < self.latest_pose_stamp_ns:
            self.pose_samples.clear()
        sample = PoseSample(
            stamp_ns,
            position,
            quaternion,
            message.header.frame_id,
            message.child_frame_id,
            time.monotonic(),
        )
        stamps = [item.stamp_ns for item in self.pose_samples]
        index = bisect.bisect_left(stamps, stamp_ns)
        if index < len(self.pose_samples) and self.pose_samples[index].stamp_ns == stamp_ns:
            self.pose_samples[index] = sample
        else:
            self.pose_samples.insert(index, sample)
        self.latest_pose_stamp_ns = max(stamp_ns, self.latest_pose_stamp_ns or stamp_ns)
        self.latest_pose_received_at = sample.received_monotonic
        newest = self.pose_samples[-1].stamp_ns
        cutoff = newest - 15_000_000_000
        first_kept = bisect.bisect_left([item.stamp_ns for item in self.pose_samples], cutoff)
        if first_kept:
            del self.pose_samples[:first_kept]
        if len(self.pose_samples) > 1000:
            del self.pose_samples[:-1000]

    def receive_image(self, message: Image) -> None:
        stamp_ns = stamp_to_ns(message.header.stamp)
        if self.last_image_stamp_ns is not None:
            if stamp_ns == self.last_image_stamp_ns:
                return
            if stamp_ns < self.last_image_stamp_ns:
                if stamp_ns + 100_000_000 < self.last_image_stamp_ns:
                    self.clock_rewind_pending = True
                    if self.auto_room_status:
                        self.auto_room_status.clear()
                        self.render_display()
                    self._set_notice("Image clock moved backwards. Waiting for the supervisor to start a new run.", warning=True)
                return
        try:
            image = decode_image(message)
        except ValueError as exc:
            self._set_notice(f"Invalid onboard image rejected: {exc}", warning=True)
            return
        self.last_image_stamp_ns = stamp_ns
        received_at = time.monotonic()
        self.image_arrivals.append(received_at)
        while self.image_arrivals and received_at - self.image_arrivals[0] > 3.0:
            self.image_arrivals.popleft()
        self.current_frame = CameraFrame(
            stamp_ns=stamp_ns,
            stamp_sec=int(message.header.stamp.sec),
            stamp_nanosec=int(message.header.stamp.nanosec),
            frame_id=message.header.frame_id,
            width=int(message.width),
            height=int(message.height),
            encoding=message.encoding,
            step=int(message.step),
            received_monotonic=received_at,
            received_utc=utc_now(),
            image=image,
        )
        display_image = image.convert("RGB")
        pixels = display_image.tobytes()
        self.current_qimage = QImage(
            pixels,
            display_image.width,
            display_image.height,
            display_image.width * 3,
            QImage.Format_RGB888,
        ).copy()
        if self.detector is not None:
            self.detector.submit(self.current_frame)
        try:
            self._update_session_observations(self.current_frame)
        except OSError as exc:
            self._set_notice(f"Could not update camera information for this session: {exc}", warning=True)
        self.render_display()

    def _origin_pose(self) -> tuple[np.ndarray, np.ndarray] | None:
        origin = self.run_info.get("origin")
        if not isinstance(origin, dict):
            return None
        return _pose_from_record(origin.get("world_body_pose"))

    def _relative_pose_record(self, match: PoseMatch) -> dict[str, Any] | None:
        origin = self._origin_pose()
        if origin is None:
            return None
        position, quaternion = relative_pose(origin[0], origin[1], match.position, match.quaternion)
        return pose_record(position, quaternion)

    def _world_record(self) -> dict[str, Any]:
        world = self.run_info.get("world")
        return world if isinstance(world, dict) else {}

    def _capture_record(
        self,
        frame: CameraFrame,
        relative_filename: str,
        key_event_utc: str,
        key_event_monotonic: float,
    ) -> tuple[dict[str, Any], bool]:
        match = match_pose(self.pose_samples, frame.stamp_ns, self.pose_max_delta)
        world = self._world_record()
        pose_ok = match is not None
        world_pose = pose_record(match.position, match.quaternion) if match else None
        relative = self._relative_pose_record(match) if match else None
        pose_match = match.details if match else {
            "method": "no_match",
            "image_stamp_ns": frame.stamp_ns,
            "max_allowed_delta_seconds": self.pose_max_delta,
            "warning": "no exact/bracket/nearest pose inside the configured time bound",
        }
        pose_match["image_stamp_ns"] = frame.stamp_ns
        if match is not None and relative is None:
            pose_match["warning"] = (
                "world pose matched, but the immutable run origin is not available; relative pose is null"
            )
            pose_ok = False
        record = {
            "session_id": self.session_path.name if self.session_path else None,
            "run_id": self.active_run_id,
            "filename": relative_filename,
            "source": "drone_camera",
            "mode": "manual_collection",
            "world": world.get("selection", world.get("scene")),
            "scene": world.get("scene"),
            "seed": world.get("seed"),
            "world_file": world.get("source_file"),
            "world_file_sha256": world.get("source_sha256"),
            "launched_world_sha256": world.get("launched_file_sha256"),
            "drone_id": self.drone,
            "image_header_timestamp": {
                "sec": frame.stamp_sec,
                "nanosec": frame.stamp_nanosec,
                "ns": frame.stamp_ns,
                "source": "sensor_msgs/Image.header.stamp (Gazebo simulation time)",
            },
            "image_received_utc": frame.received_utc,
            "save_key_event_utc": key_event_utc,
            "save_key_event_wall_monotonic": key_event_monotonic,
            "saved_utc": utc_now(),
            "original_frame_id": frame.frame_id,
            "width": frame.width,
            "height": frame.height,
            "encoding": frame.encoding,
            "step": frame.step,
            "pose_source": "gazebo_ground_truth",
            "start_frame": "start_frame",
            "start_frame_origin_reference": "session.json#start_frame_origin",
            "image_time_world_body_pose": world_pose,
            "image_time_relative_start_body_pose": relative,
            "world_pose_log": self.run_info.get("pose_log"),
            "pose_frame_id": match.frame_id if match else None,
            "pose_child_frame_id": match.child_frame_id if match else None,
            "pose_match": pose_match,
            "quaternion_order": "x,y,z,w",
            "euler_convention": "R = Rz(yaw) Ry(pitch) Rx(roll); rx=roll, ry=pitch, rz=yaw",
            "position_unit": "meter",
            "angle_unit": "radian",
            "control_mode_at_save": self.status.get("control_mode", "UNKNOWN"),
            "camera_configuration_reference": "session.json#camera",
            "saved_pixels": "original unannotated ROS image; optional YOLO overlays exist only in GUI/previews",
        }
        return record, pose_ok

    def save_current_frame(
        self,
        key_event_utc: str | None = None,
        key_event_monotonic: float | None = None,
    ) -> bool:
        """Save the displayed new frame once; a missing pose is recorded honestly as null."""
        now = time.monotonic() if key_event_monotonic is None else key_event_monotonic
        event_utc = key_event_utc or utc_now()
        frame, detection, detection_state = self._display_selection()
        if self.session_path is None or self.metadata_path is None or self.active_run_id is None:
            self._set_notice("Cannot save a frame until a simulation run is connected.", warning=True)
            return False
        if self.clock_rewind_pending:
            self._set_notice("Cannot save this frame. The simulation clock reset. Waiting for a new session.", warning=True)
            return False
        if frame is None:
            self._set_notice("Cannot save a frame. No onboard camera image has arrived.", warning=True)
            return False
        age = now - frame.received_monotonic
        if age > self.image_max_age:
            self._set_notice(
                f"Cannot save a stale frame ({age:.2f} s old). Check whether Gazebo is paused.", warning=True
            )
            return False
        if frame.stamp_ns in self.saved_stamps:
            self._set_notice("This frame has already been saved. Wait for the next image.", warning=True)
            return False

        while True:
            filename = f"frame_{self.next_image_index:06d}.png"
            self.next_image_index += 1
            destination = self.session_path / "images" / filename
            try:
                stream = destination.open("xb")
                break
            except FileExistsError:
                continue
        try:
            with stream:
                frame.image.save(stream, format="PNG")
                stream.flush()
                os.fsync(stream.fileno())
        except BaseException:
            destination.unlink(missing_ok=True)
            raise

        relative_filename = destination.relative_to(self.session_path).as_posix()
        try:
            record, pose_ok = self._capture_record(
                frame, relative_filename, event_utc, now
            )
            if self.detector is not None:
                record["yolo"] = {
                    "model": self.detector.metadata(),
                    "result": detection if detection else {
                        "status": "NOT_INFERRED", "reason": detection_state,
                        "image_timestamp_ns": frame.stamp_ns, "detections": None,
                    },
                }
                record["detections_reference"] = "detections.jsonl (join by filename and image_timestamp_ns)"
            line = (json.dumps(record, ensure_ascii=False, sort_keys=True) + "\n").encode("utf-8")
            try:
                with self.metadata_path.open("r+b") as metadata:
                    metadata.seek(0, os.SEEK_END)
                    rollback_offset = metadata.tell()
                    try:
                        metadata.write(line)
                        metadata.flush()
                        os.fsync(metadata.fileno())
                    except BaseException:
                        metadata.seek(rollback_offset)
                        metadata.truncate()
                        metadata.flush()
                        raise
            except BaseException:
                raise
        except BaseException:
            destination.unlink(missing_ok=True)
            raise

        self.saved_stamps.add(frame.stamp_ns)
        self.saved_count += 1
        self.latest_filename = filename
        if self.detector is not None:
            try:
                with (self.session_path / "detections.jsonl").open("a", encoding="utf-8") as handle:
                    handle.write(json.dumps({"filename": relative_filename, "image_timestamp_ns": frame.stamp_ns,
                                             **record["yolo"]}, ensure_ascii=False) + "\n")
                if detection is not None:
                    draw_detections(frame.image, detection).save(self.session_path / "previews" / (destination.stem + ".jpg"), quality=95)
            except OSError as exc:
                self._set_notice(f"Original frame and metadata saved. Could not write detector sidecars: {exc}", warning=True)
        if self.session_data is not None:
            self.session_data["images_saved"] = self.saved_count
            self.session_data["latest_filename"] = relative_filename
            try:
                write_json_atomic(self.session_path / "session.json", self.session_data)
            except OSError as exc:
                self._set_notice(f"Image saved. Could not update the count in session.json: {exc}", warning=True)
        match_details = record["pose_match"]
        method = match_details.get("method", "unknown")
        print(f"Saved: {destination}", flush=True)
        print(
            f"Image timestamp: {frame.stamp_sec}.{frame.stamp_nanosec:09d} "
            f"(ns={frame.stamp_ns}, frame_id={frame.frame_id or '<empty>'})",
            flush=True,
        )
        if pose_ok:
            print(
                f"Pose matched: YES (source=gazebo_ground_truth, method={method}, "
                f"time_error_s={match_details.get('time_error_seconds')})",
                flush=True,
            )
        else:
            print(
                f"Pose matched: NO (method={method}; "
                f"{match_details.get('warning', 'pose unavailable')}). "
                "The image was saved and unavailable pose fields remain null.",
                flush=True,
            )
        return True

    def _latest_relative_status(self) -> str:
        if not self.pose_samples:
            return "pose=WAITING"
        origin = self._origin_pose()
        if origin is None:
            return "pose=WAITING_ORIGIN"
        sample = self.pose_samples[-1]
        position, quaternion = relative_pose(
            origin[0], origin[1], sample.position, sample.quaternion
        )
        record = pose_record(position, quaternion)
        p = record["position_m"]
        e = record["euler_rpy_rad"]
        return (
            f"start_pose_m=({p['x']:+.3f},{p['y']:+.3f},{p['z']:+.3f}) "
            f"rpy_deg=({math.degrees(e['rx']):+.1f},{math.degrees(e['ry']):+.1f},"
            f"{math.degrees(e['rz']):+.1f})"
        )

    def _print_terminal_status(self) -> None:
        """Print one compact status line; the 1 Hz timer is the sole periodic caller."""
        now = time.monotonic()
        image_state = "WAITING"
        if self.current_frame is not None:
            age = now - self.current_frame.received_monotonic
            image_state = f"{'FRESH' if age <= self.image_max_age else 'STALE'}:{age:.2f}s"
        pose_age = now - self.latest_pose_received_at
        pose_state = "WAITING" if not math.isfinite(pose_age) else f"{pose_age:.2f}s"
        status_age = now - self.status_received_at
        connected = math.isfinite(status_age) and status_age <= 1.0
        mode = str(self.status.get("control_mode", "WAITING"))
        observed_rate = 0.0
        if self.current_frame is None:
            camera_state = "camera=WAITING"
        else:
            recent = [stamp for stamp in self.image_arrivals if now - stamp <= 2.5]
            observed_rate = (
                (len(recent) - 1) / (recent[-1] - recent[0])
                if len(recent) >= 2 and recent[-1] > recent[0]
                else 0.0
            )
            camera_state = (
                f"camera={self.current_frame.width}x{self.current_frame.height}/"
                f"{self.current_frame.encoding}@{observed_rate:.1f}Hz"
            )
        print(
            f"[STATUS] {camera_state} mode={mode} "
            f"supervisor={'OK' if connected else 'WAIT/STALE'} "
            f"focus={'ACTIVE' if self._focus_valid() else 'RELEASED'} "
            f"keyboard={'ON' if self.keyboard_active else 'OFF'} "
            f"mouse_yaw={'ON' if self.mouse_active else 'OFF'} image={image_state} "
            f"pose_age={pose_state} saved={self.saved_count} latest={self.latest_filename} "
            f"{self._latest_relative_status()} source=gazebo_ground_truth",
            flush=True,
        )
        if self.detector is not None:
            metric = self.detector.metrics()
            metric.update({"utc": utc_now(), "camera_fps": observed_rate,
                           "latest_camera_frame_age_s": now - self.current_frame.received_monotonic if self.current_frame else None})
            snapshot = self.detector.snapshot()
            metric["confidences"] = [d["confidence"] for d in snapshot[1]["detections"]] if snapshot else []
            print("[DETECTION] " + json.dumps(metric, ensure_ascii=False), flush=True)
            if self.session_path is not None:
                try:
                    with (self.session_path / "performance.jsonl").open("a", encoding="utf-8") as handle:
                        handle.write(json.dumps(metric) + "\n")
                except OSError as exc:
                    self._set_notice(f"Could not write performance log: {exc}", warning=True)

    def _display_selection(self) -> tuple[CameraFrame | None, dict[str, Any] | None, str]:
        """A box is always displayed/saved on its own source frame, never a newer RGB."""
        frame = self.current_frame
        if self.detector is None:
            return frame, None, ""
        if self.detector.error:
            return frame, None, "DETECTION ERROR"
        now = time.monotonic()
        if frame is None:
            return None, None, "WAITING FOR CAMERA"
        if now - frame.received_monotonic > self.image_max_age:
            return frame, None, "STALE CAMERA"
        snapshot = self.detector.snapshot()
        live = min(0.75, self.image_max_age)
        if snapshot and now - snapshot[0].received_monotonic <= self._detection_age_budget(live):
            source, result = snapshot
            behind = now - source.received_monotonic
            if not result["detections"]:
                return source, result, "No detection"
            # CPU inference (e.g. the lab VM, ~350 ms per frame) delivers boxes ~1 s after their frame. The boxes
            # stay on their own source frame; say how far behind it is rather than hiding every box.
            return source, result, f"Detections {behind:.1f} s behind" if behind > live else ""
        return frame, None, "LOADING YOLO" if self.detector.status == "LOADING" else "STALE DETECTION"

    def _detection_age_budget(self, live: float) -> float:
        """How old a detected frame may be and still be shown: `live` on fast hardware, longer when inference is slow."""
        try:
            metrics = self.detector.metrics()
            latency = float(metrics.get("inference_latency_ms_mean") or 0.0) / 1000.0
            rate = float(metrics.get("detection_fps") or 0.0)
        except (AttributeError, TypeError, ValueError):
            return live
        if not math.isfinite(latency) or latency <= 0.0:
            return live
        # One inference in flight plus up to two detection intervals of queueing, never more than 2 s.
        return min(2.0, max(live, latency + 2.0 / max(rate, 0.5)))

    def render_display(self) -> None:
        """Show only the RGB frame, fully contained at its original aspect ratio."""
        size = self.image_label.size()
        if size.width() <= 1 or size.height() <= 1:
            return
        if self.current_qimage is None:
            self.image_label.clear()
            return
        frame, result, state = self._display_selection()
        qimage = self.current_qimage
        if result is not None and frame is not None:
            if self.detected_stamp != frame.stamp_ns:
                preview = draw_detections(frame.image, result)
                self.detected_qimage = QImage(preview.tobytes(), frame.width, frame.height,
                                             frame.width * 3, QImage.Format_RGB888).copy()
                self.detected_stamp = frame.stamp_ns
            qimage = self.detected_qimage
        source = QPixmap.fromImage(qimage)
        mode=str(self.status.get("control_mode",""))
        if mode.startswith("AUTO_"):
            state=mode
        elif self.status.get("auto_reason") and time.monotonic()-getattr(self,"go_pressed",-math.inf)<4:
            state=self.status["auto_reason"]
        room = self.auto_room_status
        show_complete = False
        lines = [state] if state else []
        if room:
            phase = room.get("state", "")
            show_complete = (phase == "SEARCH_COMPLETE" and room.get("zero_confirmed") is True
                             and room.get("manual_control_ready") is True)
            if phase == "SEARCH_COMPLETE":
                title = "ROOM SEARCH COMPLETE" if show_complete else "AUTO_ROOM · Awaiting zero velocity"
            elif phase == "DEFERRED":
                title = "ROOM SEARCH DEFERRED"
            else:
                title = f"AUTO_ROOM · {phase}"
            lines = [title, f"Room {room.get('region_id', '—')}   Coverage {room.get('checked_count', '—')} / "
                            f"{room.get('eligible', '—')}   Views completed {room.get('waypoints_completed', 0)}"]
            if room.get("reason") and phase in {"DEFERRED", "FAILED", "PAUSED", "CANCELLED"}:
                lines.append(str(room["reason"]))
        if show_complete:
            lines = []
        if lines:
            painter = QPainter(source)
            metrics = painter.fontMetrics()
            max_width = max(20, source.width() - (145 if show_complete else 16))
            lines = [metrics.elidedText(line, Qt.ElideRight, max_width) for line in lines]
            width = max(metrics.horizontalAdvance(line) for line in lines) + 8
            line_height = metrics.height() + 3
            painter.fillRect(4, 4, width, line_height * len(lines) + 4, QColor(15, 20, 25, 220))
            painter.setPen(QColor("white"))
            for index, line in enumerate(lines):
                painter.drawText(8, 6 + metrics.ascent() + index * line_height, line)
            painter.end()
        if show_complete:
            painter = QPainter(source)
            font = painter.font()
            font.setPixelSize(15)
            font.setBold(True)
            painter.setFont(font)
            text = "ROOM SEARCH COMPLETE"
            metrics = painter.fontMetrics()
            width = metrics.horizontalAdvance(text) + 24
            height = metrics.height() + 10
            x = source.width() - width - 8
            painter.fillRect(x, 8, width, height, QColor("#174d39"))
            painter.setPen(Qt.white)
            painter.drawText(x, 8, width, height, Qt.AlignCenter, text)
            painter.end()
        # Preserve a pixel-exact view when space permits; smooth filtering is used only
        # for downscaling, so enlarging the window cannot make native pixels look softer.
        if source.width() <= size.width() and source.height() <= size.height():
            pixmap = source
        else:
            pixmap = source.scaled(size, Qt.KeepAspectRatio, Qt.SmoothTransformation)
        self.image_label.setPixmap(pixmap)

    def keyPressEvent(self, event: Any) -> None:
        if event.isAutoRepeat():
            event.accept()
            return
        key = int(event.key())
        key_time = time.monotonic()
        key_utc = utc_now()
        if key == Qt.Key_Escape:
            self.release_all_inputs("Esc released the controls. Click the camera window to resume input.", release_focus=True)
        elif key == Qt.Key_Space:
            self.save_current_frame(key_utc, key_time)
        elif not self._focus_valid():
            self._set_notice("Controls released. Click the camera window to enable input.", warning=True)
        elif key == Qt.Key_G:
            self.go_pressed=time.monotonic()
            self.publish_action("go")
        elif key == Qt.Key_H:
            self.go_pressed = time.monotonic()
            self.publish_action("room_toggle")
        elif key == Qt.Key_M and self.integrated_mouse:
            self.publish_action("manual")
            self.release_all_inputs("M cleared the previous motion input.", release_focus=False)
            self.integrated_mouse_requested = not self.integrated_mouse_requested
            self.ros_node.mouse_mode_publisher.publish(Bool(data=self.integrated_mouse_requested))
            label = "MOUSE_YAW" if self.integrated_mouse_requested else "KEYBOARD_YAW"
            self.setWindowTitle(f"Collaborative UAV Search — drone_{self.drone} — {label} (press M to switch)")
            self._set_notice(f"Switched to {label}. Press M to switch back.")
        elif key == Qt.Key_X:
            self.release_all_inputs("X cleared the manual motion input.", release_focus=False)
            self.publish_action("stop")
        elif key in (Qt.Key_T, Qt.Key_L):
            if not self.keyboard_active:
                self._set_notice("Action rejected. Start python3 main.py keyboard first.", warning=True)
            else:
                action = "takeoff" if key == Qt.Key_T else "land"
                self.publish_action(action)
                self._set_notice("Takeoff requested" if action == "takeoff" else "Controlled landing requested")
        elif key in MOVEMENT_KEYS:
            if not self.keyboard_active:
                self._set_notice("Motion input is disabled. Start python3 main.py keyboard first.", warning=True)
            else:
                self.pressed_keys.add(key)
                self.publish_intent()
        else:
            super().keyPressEvent(event)
            return
        event.accept()

    def keyReleaseEvent(self, event: Any) -> None:
        if event.isAutoRepeat():
            event.accept()
            return
        key = int(event.key())
        if key in MOVEMENT_KEYS:
            self.pressed_keys.discard(key)
            self.publish_intent()
            event.accept()
            return
        super().keyReleaseEvent(event)

    def mousePressEvent(self, event: QMouseEvent) -> None:
        if event.button() == Qt.RightButton:
            self.input_enabled = True
            self.setFocus(Qt.MouseFocusReason)
            if not self.mouse_active:
                hint = "press M to select MOUSE_YAW" if self.integrated_mouse else f"run python3 main.py mouse --drone {self.drone}"
                self._set_notice(f"Mouse yaw is disabled. To enable it, {hint}.", warning=True)
            elif self._focus_valid():
                self.pressed_keys.discard(Qt.Key_Q)
                self.pressed_keys.discard(Qt.Key_E)
                self.mouse_dragging = True
                self.mouse_last_x = event.pos().x()
                self.mouse_last_event_at = time.monotonic()
                self.mouse_yaw = 0.0
                self.mouse_timeout_timer.start()
                self.publish_intent()
            event.accept()
            return
        self.input_enabled = True
        self.setFocus(Qt.MouseFocusReason)
        super().mousePressEvent(event)

    def mouseMoveEvent(self, event: QMouseEvent) -> None:
        if self.mouse_dragging and event.buttons() & Qt.RightButton:
            now = time.monotonic()
            current_x = event.pos().x()
            if self.mouse_last_x is not None:
                dx = current_x - self.mouse_last_x
                dt = max(1.0 / 240.0, min(0.12, now - self.mouse_last_event_at))
                target = -self.MOUSE_SENSITIVITY_RAD_PER_PIXEL * dx / dt
                target = min(self.max_mouse_yaw, max(-self.max_mouse_yaw, target))
                alpha = 1.0 - math.exp(-dt / 0.035)
                self.mouse_yaw += alpha * (target - self.mouse_yaw)
                self.mouse_yaw = min(
                    self.max_mouse_yaw, max(-self.max_mouse_yaw, self.mouse_yaw)
                )
            self.mouse_last_x = current_x
            self.mouse_last_event_at = now
            self.mouse_timeout_timer.start()
            self.publish_intent()
            event.accept()
            return
        super().mouseMoveEvent(event)

    def mouseReleaseEvent(self, event: QMouseEvent) -> None:
        if event.button() == Qt.RightButton:
            self.mouse_dragging = False
            self.mouse_last_x = None
            self.mouse_yaw = 0.0
            self.mouse_last_event_at = -math.inf
            self.mouse_timeout_timer.stop()
            self.publish_intent()
            event.accept()
            return
        super().mouseReleaseEvent(event)

    def focusInEvent(self, event: Any) -> None:
        if not self.closing:
            self.input_enabled = True
        super().focusInEvent(event)

    def focusOutEvent(self, event: Any) -> None:
        self.release_all_inputs("Window lost focus. Motion inputs cleared.", release_focus=True)
        super().focusOutEvent(event)

    def changeEvent(self, event: Any) -> None:
        if event.type() == QEvent.WindowStateChange and self.isMinimized():
            self.release_all_inputs("Window minimised. Motion inputs cleared.", release_focus=True)
        super().changeEvent(event)

    def _application_state_changed(self, state: Qt.ApplicationState) -> None:
        if state != Qt.ApplicationActive:
            self.release_all_inputs("Application inactive. Motion inputs cleared.", release_focus=True)

    def resizeEvent(self, event: Any) -> None:
        super().resizeEvent(event)
        self.render_display()

    def closeEvent(self, event: Any) -> None:
        self.closing = True
        self.release_all_inputs("Camera window closed. Inputs released. The supervisor is still running.", release_focus=True)
        self._finalize_session("capture_window_closed")
        event.accept()

    def shutdown(self) -> None:
        if self.shutdown_complete:
            return
        self.shutdown_complete = True
        self.closing = True
        self.pressed_keys.clear()
        self.mouse_dragging = False
        self.mouse_yaw = 0.0
        self.input_enabled = False
        for _ in range(3):
            self.publish_intent()
            if self.integrated_mouse:
                self.ros_node.mouse_mode_publisher.publish(Bool(data=False))
        self.detection_timer.stop()
        if self.detector is not None:
            self.detector.close()
        self._finalize_session("capture_process_shutdown")


def run_capture(args: Any) -> int:
    """Run the PyQt5 camera window and pump rclpy without blocking Qt."""
    mode_lock = None
    if getattr(args, "integrated_mouse", False):
        LOG_ROOT.mkdir(parents=True, exist_ok=True)
        mode_lock = (LOG_ROOT / f"mouse_drone_{args.drone}.lock").open("a+")
        try:
            fcntl.flock(mode_lock.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            mode_lock.close()
            raise RuntimeError(f"drone_{args.drone} already has an active mouse-mode process") from exc
    owns_ros = not rclpy.ok()
    if owns_ros:
        # Qt owns SIGINT so the context remains alive long enough to publish final zero intent.
        rclpy.init(args=None, signal_handler_options=SignalHandlerOptions.NO)
    app = QApplication.instance()
    if app is None:
        app = QApplication([])
    node: CaptureRosNode | None = None
    window: CaptureWindow | None = None
    ros_timer = QTimer()
    exit_code = 0
    previous_signal_handlers: dict[int, Any] = {}
    try:
        node = CaptureRosNode(int(args.drone))
        window = CaptureWindow(args, node)
        node.sink = window

        def pump_ros() -> None:
            nonlocal exit_code
            try:
                rclpy.spin_once(node, timeout_sec=0.0)
            except KeyboardInterrupt:
                if window is not None:
                    window.close()
            except ExternalShutdownException:
                exit_code = 1
                if window is not None:
                    window.close()

        ros_timer.setInterval(10)
        ros_timer.timeout.connect(pump_ros)
        ros_timer.start()

        def close_from_signal(_signum: int, _frame: Any) -> None:
            if window is not None:
                window.close()
            else:
                app.quit()

        try:
            for managed_signal in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
                previous_signal_handlers[managed_signal] = signal.getsignal(managed_signal)
                signal.signal(managed_signal, close_from_signal)
        except ValueError:
            # A non-main-thread embedding cannot own process signals; normal GUI use is main-threaded.
            previous_signal_handlers.clear()
        window.show()
        window.raise_()
        window.activateWindow()
        QTimer.singleShot(0, lambda: window.setFocus(Qt.OtherFocusReason))
        print(
            f"Onboard camera ready for drone_{args.drone}. RGB shown at its original aspect ratio. YOLO {'enabled' if getattr(args, 'detect', False) else 'disabled'}.\n"
            "Focus the camera window for controls. W/A/S/D move horizontally, Q/E yaw, R/F ascend/descend, "
            "T take off, M toggle keyboard/mouse yaw, G go to the next viewpoint, H start/pause/resume room search, L land, X cancel motion, Space save the original image, Esc release controls.\n"
            "In mouse mode, hold the right button and drag horizontally to yaw. Releasing the button or stopping the drag clears yaw. Changing focus, minimising or closing the window clears motion input.",
            flush=True,
        )
        app_result = app.exec_()
        if app_result:
            exit_code = int(app_result)
    finally:
        ros_timer.stop()
        for managed_signal, previous in previous_signal_handlers.items():
            signal.signal(managed_signal, previous)
        if window is not None:
            window.shutdown()
        if node is not None:
            node.destroy_node()
        if owns_ros:
            rclpy.try_shutdown()
        if mode_lock is not None:
            fcntl.flock(mode_lock.fileno(), fcntl.LOCK_UN)
            mode_lock.close()
    return exit_code
