#!/usr/bin/env python3
"""Program-simulated native X11 input probe for an already running capture window."""

from __future__ import annotations

import argparse
import ctypes
import hashlib
import json
import math
import re
import subprocess
import time
from pathlib import Path
from typing import Callable

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String

from keybord_control.common import apply_project_environment


ROOT = Path(__file__).resolve().parents[2]
TITLE_FRAGMENT = "Collaborative UAV Search"


class XClientData(ctypes.Union):
    _fields_ = [
        ("bytes", ctypes.c_char * 20),
        ("shorts", ctypes.c_short * 10),
        ("longs", ctypes.c_long * 5),
    ]


class XClientMessage(ctypes.Structure):
    _fields_ = [
        ("type", ctypes.c_int),
        ("serial", ctypes.c_ulong),
        ("send_event", ctypes.c_int),
        ("display", ctypes.c_void_p),
        ("window", ctypes.c_ulong),
        ("message_type", ctypes.c_ulong),
        ("format", ctypes.c_int),
        ("data", XClientData),
    ]


def yaw_from_odometry(message: Odometry) -> float:
    q = message.pose.pose.orientation
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def angle_delta(after: float, before: float) -> float:
    return math.atan2(math.sin(after - before), math.cos(after - before))


class Observer(Node):
    def __init__(self) -> None:
        super().__init__("program_simulated_native_gui_probe")
        self.status: dict[str, object] | None = None
        self.position: tuple[float, float, float] | None = None
        self.yaw: float | None = None
        self.intent: dict[str, object] | None = None
        self.intent_history: list[tuple[float, dict[str, object]]] = []
        self.create_subscription(String, "/manual_control/drone_0/status", self._status, 10)
        self.create_subscription(
            String, "/manual_control/drone_0/input_intent", self._intent, 10
        )
        self.create_subscription(
            Odometry,
            "/evaluation/drone_0/ground_truth",
            self._odometry,
            qos_profile_sensor_data,
        )

    def _status(self, message: String) -> None:
        self.status = json.loads(message.data)

    def _odometry(self, message: Odometry) -> None:
        p = message.pose.pose.position
        self.position = (p.x, p.y, p.z)
        self.yaw = yaw_from_odometry(message)

    def _intent(self, message: String) -> None:
        value = json.loads(message.data)
        if isinstance(value, dict):
            self.intent = value
            self.intent_history.append((time.monotonic(), value))
            if len(self.intent_history) > 500:
                del self.intent_history[:-500]


class X11Input:
    def __init__(self) -> None:
        self.x11 = ctypes.CDLL("libX11.so.6")
        self.xtst = ctypes.CDLL("libXtst.so.6")
        self.x11.XOpenDisplay.argtypes = [ctypes.c_char_p]
        self.x11.XOpenDisplay.restype = ctypes.c_void_p
        self.display = self.x11.XOpenDisplay(None)
        if not self.display:
            raise RuntimeError("cannot open X display")
        self.x11.XDefaultRootWindow.argtypes = [ctypes.c_void_p]
        self.x11.XDefaultRootWindow.restype = ctypes.c_ulong
        self.root = self.x11.XDefaultRootWindow(self.display)
        self.x11.XInternAtom.argtypes = [ctypes.c_void_p, ctypes.c_char_p, ctypes.c_int]
        self.x11.XInternAtom.restype = ctypes.c_ulong
        self.x11.XSendEvent.argtypes = [
            ctypes.c_void_p,
            ctypes.c_ulong,
            ctypes.c_int,
            ctypes.c_long,
            ctypes.POINTER(XClientMessage),
        ]
        self.x11.XStringToKeysym.argtypes = [ctypes.c_char_p]
        self.x11.XStringToKeysym.restype = ctypes.c_ulong
        self.x11.XKeysymToKeycode.argtypes = [ctypes.c_void_p, ctypes.c_ulong]
        self.x11.XKeysymToKeycode.restype = ctypes.c_uint
        self.x11.XSetInputFocus.argtypes = [ctypes.c_void_p, ctypes.c_ulong, ctypes.c_int, ctypes.c_ulong]
        self.x11.XRaiseWindow.argtypes = [ctypes.c_void_p, ctypes.c_ulong]
        self.x11.XMapRaised.argtypes = [ctypes.c_void_p, ctypes.c_ulong]
        self.x11.XCreateSimpleWindow.argtypes = [
            ctypes.c_void_p,
            ctypes.c_ulong,
            ctypes.c_int,
            ctypes.c_int,
            ctypes.c_uint,
            ctypes.c_uint,
            ctypes.c_uint,
            ctypes.c_ulong,
            ctypes.c_ulong,
        ]
        self.x11.XCreateSimpleWindow.restype = ctypes.c_ulong
        self.x11.XDestroyWindow.argtypes = [ctypes.c_void_p, ctypes.c_ulong]
        self.x11.XIconifyWindow.argtypes = [ctypes.c_void_p, ctypes.c_ulong, ctypes.c_int]
        self.x11.XDefaultScreen.argtypes = [ctypes.c_void_p]
        self.x11.XDefaultScreen.restype = ctypes.c_int
        self.x11.XWarpPointer.argtypes = [
            ctypes.c_void_p,
            ctypes.c_ulong,
            ctypes.c_ulong,
            ctypes.c_int,
            ctypes.c_int,
            ctypes.c_uint,
            ctypes.c_uint,
            ctypes.c_int,
            ctypes.c_int,
        ]
        self.x11.XFlush.argtypes = [ctypes.c_void_p]
        self.x11.XSync.argtypes = [ctypes.c_void_p, ctypes.c_int]
        self.x11.XCloseDisplay.argtypes = [ctypes.c_void_p]
        self.xtst.XTestFakeKeyEvent.argtypes = [ctypes.c_void_p, ctypes.c_uint, ctypes.c_int, ctypes.c_ulong]
        self.xtst.XTestFakeButtonEvent.argtypes = [ctypes.c_void_p, ctypes.c_uint, ctypes.c_int, ctypes.c_ulong]
        self.window = self._find_client_window()
        self.other_window = 0
        self.pressed_keys: dict[str, int] = {}
        self.pressed_buttons: set[int] = set()
        self.closed = False

    @staticmethod
    def _find_client_window() -> int:
        output = subprocess.check_output(["xwininfo", "-root", "-tree"], text=True)
        matches = []
        for line in output.splitlines():
            if TITLE_FRAGMENT in line:
                match = re.search(r"0x[0-9a-fA-F]+", line)
                if match:
                    matches.append(int(match.group(0), 16))
        if not matches:
            raise RuntimeError("capture window was not found")
        return matches[-1]

    def focus(self) -> None:
        self.x11.XMapRaised(self.display, self.window)
        self.x11.XRaiseWindow(self.display, self.window)
        # De-iconifying is asynchronous under Mutter.  Let the window manager handle
        # focus through a native click; direct X_SetInputFocus can raise BadMatch while
        # the client is still becoming viewable.
        self.x11.XFlush(self.display)
        self.x11.XSync(self.display, 0)
        active_atom = self.x11.XInternAtom(self.display, b"_NET_ACTIVE_WINDOW", 0)
        activate = XClientMessage()
        activate.type = 33  # ClientMessage
        activate.display = self.display
        activate.window = self.window
        activate.message_type = active_atom
        activate.format = 32
        activate.data.longs[0] = 2  # EWMH source: pager/test harness
        activate.data.longs[1] = 0  # CurrentTime
        event_mask = (1 << 20) | (1 << 19)  # SubstructureRedirect|Notify
        self.x11.XSendEvent(
            self.display, self.root, 0, event_mask, ctypes.byref(activate)
        )
        self.x11.XFlush(self.display)
        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline:
            attributes = subprocess.run(
                ["xprop", "-id", hex(self.window), "WM_STATE"],
                text=True,
                capture_output=True,
                check=False,
            )
            if attributes.returncode == 0 and "window state: Normal" in attributes.stdout:
                break
            time.sleep(0.05)
        else:
            raise RuntimeError("capture window did not become viewable after de-iconify")
        if self.other_window:
            self.x11.XDestroyWindow(self.display, self.other_window)
            self.other_window = 0
        self.x11.XSetInputFocus(self.display, self.window, 2, 0)
        self.x11.XSync(self.display, 0)
        self.warp(480, 390)
        self.button(1, True)
        self.button(1, False)
        self.x11.XFlush(self.display)

    def key(self, name: str, pressed: bool) -> None:
        symbol = self.x11.XStringToKeysym(name.encode("ascii"))
        code = self.x11.XKeysymToKeycode(self.display, symbol)
        if not code:
            raise RuntimeError(f"unknown X key: {name}")
        if pressed:
            self.pressed_keys[name] = code
        self.xtst.XTestFakeKeyEvent(self.display, code, int(pressed), 0)
        if not pressed:
            self.pressed_keys.pop(name, None)
        self.x11.XFlush(self.display)

    def tap(self, name: str, hold: float = 0.06) -> None:
        self.key(name, True)
        time.sleep(hold)
        self.key(name, False)

    def warp(self, x: int, y: int) -> None:
        self.x11.XWarpPointer(self.display, 0, self.window, 0, 0, 0, 0, x, y)
        self.x11.XFlush(self.display)

    def button(self, number: int, pressed: bool) -> None:
        if pressed:
            self.pressed_buttons.add(number)
        self.xtst.XTestFakeButtonEvent(self.display, number, int(pressed), 0)
        if not pressed:
            self.pressed_buttons.discard(number)
        self.x11.XFlush(self.display)

    def minimize(self) -> None:
        screen = self.x11.XDefaultScreen(self.display)
        self.x11.XIconifyWindow(self.display, self.window, screen)
        self.x11.XFlush(self.display)

    def lose_focus(self) -> None:
        if not self.other_window:
            self.other_window = self.x11.XCreateSimpleWindow(
                self.display, self.root, 10, 10, 120, 80, 0, 0, 0
            )
        self.x11.XMapRaised(self.display, self.other_window)
        self.x11.XFlush(self.display)
        self.x11.XSync(self.display, 0)
        time.sleep(0.08)
        self.x11.XWarpPointer(
            self.display, 0, self.other_window, 0, 0, 0, 0, 30, 30
        )
        self.button(1, True)
        self.button(1, False)

    def release_physical_inputs(self) -> None:
        """Release every synthetic key/button even when the test aborts mid-event."""
        for code in tuple(self.pressed_keys.values()):
            self.xtst.XTestFakeKeyEvent(self.display, code, 0, 0)
        for number in tuple(self.pressed_buttons):
            self.xtst.XTestFakeButtonEvent(self.display, number, 0, 0)
        self.pressed_keys.clear()
        self.pressed_buttons.clear()
        self.x11.XFlush(self.display)

    def close(self) -> None:
        if self.closed:
            return
        self.closed = True
        self.release_physical_inputs()
        if self.other_window:
            self.x11.XDestroyWindow(self.display, self.other_window)
        self.x11.XCloseDisplay(self.display)


def session_for_run(run_id: str, session_root: Path) -> Path:
    matches = []
    for path in session_root.glob("session_*/session.json"):
        try:
            value = json.loads(path.read_text(encoding="utf-8"))
        except (OSError, json.JSONDecodeError):
            continue
        if value.get("run_id") == run_id:
            matches.append(path.parent)
    if not matches:
        raise RuntimeError(f"no capture session for {run_id}")
    return max(matches, key=lambda path: path.stat().st_mtime_ns)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--session-root", type=Path, default=ROOT / "raw_photo")
    args = parser.parse_args()
    apply_project_environment()
    rclpy.init()
    node = Observer()
    x11 = X11Input()
    result: dict[str, object] = {"test_kind": "program_simulated_native_x11_gui_events"}

    def pump(seconds: float) -> None:
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.03)

    def wait_for(predicate: Callable[[], bool], timeout: float, label: str) -> None:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.04)
            if predicate():
                return
        raise RuntimeError(f"timeout waiting for {label}; status={node.status}")

    def command() -> dict[str, float]:
        assert node.status is not None
        return dict(node.status["command_body_frame"])  # type: ignore[arg-type]

    def intent() -> dict[str, object]:
        if node.intent is None:
            raise RuntimeError("capture input_intent has not been observed")
        return dict(node.intent)

    def intent_motion_is_zero(value: dict[str, object]) -> bool:
        return all(
            abs(float(value.get(field, 0.0))) <= 1e-9
            for field in ("forward", "left", "vertical", "keyboard_yaw", "mouse_yaw")
        )

    def check_key(name: str, field: str, expected_sign: int) -> dict[str, float]:
        x11.key(name, True)
        pump(0.45)
        active = command()
        x11.key(name, False)
        pump(0.45)
        stopped = command()
        if expected_sign * active[field] <= 0.03:
            raise AssertionError(f"{name} did not drive {field}: {active}")
        if abs(stopped[field]) > 0.02:
            raise AssertionError(f"{name} release did not stop {field}: {stopped}")
        return active

    try:
        wait_for(lambda: node.status is not None and node.position is not None, 5.0, "status/pose")
        assert node.status is not None
        run_id = str(node.status["run_id"])
        session = session_for_run(run_id, args.session_root.resolve())
        result.update({"run_id": run_id, "session": str(session), "window_id": hex(x11.window)})

        def capture_one(label: str) -> dict[str, object]:
            before = {path.resolve() for path in (session / "images").glob("*.png")}
            x11.tap("space")
            pump(0.45)
            after = {path.resolve() for path in (session / "images").glob("*.png")}
            created = sorted(after - before)
            if len(created) != 1:
                raise AssertionError(f"{label}: Space created {len(created)} images")
            image_path = created[0]
            relative_name = image_path.relative_to(session).as_posix()
            metadata = []
            for line in (session / "metadata.jsonl").read_text(encoding="utf-8").splitlines():
                if line.strip():
                    metadata.append(json.loads(line))
            matching = [item for item in metadata if item.get("filename") == relative_name]
            if len(matching) != 1:
                raise AssertionError(f"{label}: metadata count for {relative_name} is {len(matching)}")
            record = matching[0]
            pose = record.get("image_time_world_body_pose")
            pose_yaw = None
            if isinstance(pose, dict):
                euler = pose.get("euler_rpy_rad")
                if isinstance(euler, dict) and euler.get("rz") is not None:
                    pose_yaw = float(euler["rz"])
            return {
                "label": label,
                "filename": relative_name,
                "absolute_path": str(image_path),
                "sha256": hashlib.sha256(image_path.read_bytes()).hexdigest(),
                "size_bytes": image_path.stat().st_size,
                "image_header_timestamp": record.get("image_header_timestamp"),
                "original_frame_id": record.get("original_frame_id"),
                "matched_world_body_yaw_rad": pose_yaw,
                "pose_match": record.get("pose_match"),
            }

        x11.focus()
        pump(0.5)
        wait_for(lambda: bool(node.status and node.status.get("keyboard_active")), 3.0, "keyboard mode")
        wait_for(lambda: bool(node.status and node.status.get("mouse_yaw_active")), 3.0, "mouse mode")

        x11.tap("t")
        wait_for(lambda: bool(node.status and node.status.get("flight_state") == "FLYING"), 15.0, "takeoff")
        result["takeoff_pose"] = node.position

        key_results = {
            "W": check_key("w", "forward_x_mps", 1),
            "S": check_key("s", "forward_x_mps", -1),
            "A": check_key("a", "left_y_mps", 1),
            "D": check_key("d", "left_y_mps", -1),
            "R": check_key("r", "up_z_mps", 1),
            "F": check_key("f", "up_z_mps", -1),
        }
        x11.key("w", True)
        x11.key("a", True)
        pump(0.55)
        diagonal = command()
        x11.key("w", False)
        x11.key("a", False)
        pump(0.45)
        diagonal_norm = math.hypot(diagonal["forward_x_mps"], diagonal["left_y_mps"])
        if diagonal_norm > 0.251:
            raise AssertionError(f"diagonal speed exceeded limit: {diagonal}")
        result["keyboard_commands"] = key_results
        result["diagonal_command"] = {**diagonal, "horizontal_norm": diagonal_norm}

        yaw_before_q = node.yaw
        x11.key("q", True)
        pump(0.8)
        x11.key("q", False)
        pump(0.3)
        q_delta = angle_delta(float(node.yaw), float(yaw_before_q))
        if abs(q_delta) > 0.04:
            raise AssertionError(f"Q was not masked by mouse mode: {q_delta}")
        result["q_delta_while_mouse_mode_rad"] = q_delta

        pump(0.25)
        before_drag_capture = capture_one("before_left_mouse_drag")
        yaw_before_mouse = float(node.yaw)
        x11.warp(500, 380)
        x11.button(3, True)
        for x in (485, 470, 455, 440, 425, 410):
            x11.warp(x, 380)
            pump(0.06)
        active_mouse_command = command()
        active_mouse_intent = intent()
        if float(active_mouse_intent.get("mouse_yaw", 0.0)) <= 0.02:
            raise AssertionError(f"left drag did not create positive mouse intent: {active_mouse_intent}")
        if not bool(active_mouse_intent.get("mouse_dragging", False)):
            raise AssertionError(f"right button hold was not reported: {active_mouse_intent}")

        # Keep the right button physically down, stop moving, and observe the GUI's 0.12 s TTL.
        yaw_at_pointer_stop = float(node.yaw)
        pump(0.20)
        timeout_intent = intent()
        if abs(float(timeout_intent.get("mouse_yaw", 0.0))) > 1e-9:
            raise AssertionError(f"mouse yaw intent did not expire while held: {timeout_intent}")
        if not bool(timeout_intent.get("mouse_dragging", False)):
            raise AssertionError(f"test unexpectedly released right button: {timeout_intent}")
        pump(0.45)
        timeout_command = command()
        yaw_after_command_settle = float(node.yaw)
        if abs(timeout_command["yaw_z_radps"]) > 0.02:
            raise AssertionError(f"final yaw command did not settle to zero: {timeout_command}")
        pump(0.45)
        late_command = command()
        yaw_after_quiet_hold = float(node.yaw)
        quiet_hold_delta = angle_delta(yaw_after_quiet_hold, yaw_after_command_settle)
        if abs(late_command["yaw_z_radps"]) > 0.01:
            raise AssertionError(f"late yaw command resumed without pointer movement: {late_command}")
        if abs(quiet_hold_delta) > 0.04:
            raise AssertionError(f"yaw kept changing late in a stationary right-button hold: {quiet_hold_delta}")
        x11.button(3, False)
        pump(0.35)
        released_mouse_intent = intent()
        if bool(released_mouse_intent.get("mouse_dragging", False)):
            raise AssertionError(f"right-button release was not reported: {released_mouse_intent}")
        mouse_delta = angle_delta(float(node.yaw), yaw_before_mouse)
        if mouse_delta <= 0.06:
            raise AssertionError(f"left mouse drag did not increase body yaw: {mouse_delta}")
        if abs(command()["yaw_z_radps"]) > 1e-6:
            raise AssertionError(f"mouse release left yaw command: {command()}")
        result["left_mouse_drag_yaw_delta_rad"] = mouse_delta
        result["mouse_stop_timeout"] = {
            "active_command": active_mouse_command,
            "active_intent": active_mouse_intent,
            "yaw_at_pointer_stop_rad": yaw_at_pointer_stop,
            "intent_after_0_20s_stationary": timeout_intent,
            "command_after_settle": timeout_command,
            "late_command_while_still_held": late_command,
            "late_stationary_yaw_delta_rad": quiet_hold_delta,
            "release_intent": released_mouse_intent,
        }

        pump(0.30)
        after_drag_capture = capture_one("after_left_mouse_drag")
        if before_drag_capture["sha256"] == after_drag_capture["sha256"]:
            raise AssertionError("pre/post-yaw onboard images have identical SHA-256")
        captured_yaw_delta = None
        before_pose_yaw = before_drag_capture["matched_world_body_yaw_rad"]
        after_pose_yaw = after_drag_capture["matched_world_body_yaw_rad"]
        if before_pose_yaw is not None and after_pose_yaw is not None:
            captured_yaw_delta = angle_delta(float(after_pose_yaw), float(before_pose_yaw))
            if captured_yaw_delta <= 0.04:
                raise AssertionError(f"capture metadata did not record body yaw change: {captured_yaw_delta}")
        result["fixed_camera_yaw_comparison"] = {
            "before": before_drag_capture,
            "after": after_drag_capture,
            "captured_body_yaw_delta_rad": captured_yaw_delta,
            "image_hashes_differ": True,
            "interpretation": (
                "program-simulated evidence: fixed onboard images were saved before/after body yaw; "
                "paths are retained for visual comparison, not claimed as human visual acceptance"
            ),
        }

        yaw_before_vertical = float(node.yaw)
        z_before_vertical = float(node.position[2])
        x11.warp(480, 380)
        x11.button(3, True)
        for y in (360, 330, 300, 270, 240):
            x11.warp(480, y)
            pump(0.05)
        x11.button(3, False)
        pump(0.35)
        vertical_mouse = {
            "yaw_delta_rad": angle_delta(float(node.yaw), yaw_before_vertical),
            "z_delta_m": float(node.position[2]) - z_before_vertical,
        }
        if abs(vertical_mouse["yaw_delta_rad"]) > 0.04 or abs(vertical_mouse["z_delta_m"]) > 0.04:
            raise AssertionError(f"vertical mouse movement changed flight: {vertical_mouse}")
        result["vertical_mouse_ignored"] = vertical_mouse

        before_png = len(list((session / "images").glob("*.png")))
        for _ in range(5):
            x11.tap("space")
            pump(0.32)
        after_five = len(list((session / "images").glob("*.png")))
        if after_five - before_png != 5:
            raise AssertionError(f"five Space taps saved {after_five - before_png} images")
        x11.key("space", True)
        pump(1.0)
        x11.key("space", False)
        pump(0.3)
        after_hold = len(list((session / "images").glob("*.png")))
        if after_hold - after_five != 1:
            raise AssertionError(f"held Space saved {after_hold - after_five} images")
        result["space_capture"] = {
            "before": before_png,
            "after_five_taps": after_five,
            "after_one_second_hold": after_hold,
        }

        x11.key("w", True)
        pump(0.4)
        focus_active_command = command()
        x11.lose_focus()
        pump(0.35)
        focus_lost_command = command()
        focus_lost_intent = intent()
        x11.key("w", False)
        if focus_active_command["forward_x_mps"] <= 0.03:
            raise AssertionError(f"W was not active before FocusOut: {focus_active_command}")
        if max(abs(value) for value in focus_lost_command.values()) > 1e-6:
            raise AssertionError(f"focus loss did not hard-zero: {focus_lost_command}")
        if (
            bool(focus_lost_intent.get("focus", True))
            or bool(focus_lost_intent.get("mouse_dragging", False))
            or not intent_motion_is_zero(focus_lost_intent)
        ):
            raise AssertionError(f"FocusOut did not publish a zero, unfocused intent: {focus_lost_intent}")

        # Restore focus through a native click, then require a fresh key edge to move again.
        x11.focus()
        pump(0.45)
        restored_idle_intent = intent()
        if not bool(restored_idle_intent.get("focus", False)):
            raise AssertionError(f"focus was not safely restored: {restored_idle_intent}")
        if not intent_motion_is_zero(restored_idle_intent):
            raise AssertionError(f"focus recovery revived stale W input: {restored_idle_intent}")
        x11.key("w", True)
        pump(0.40)
        restored_active_command = command()
        x11.key("w", False)
        pump(0.40)
        restored_stopped_command = command()
        if restored_active_command["forward_x_mps"] <= 0.03:
            raise AssertionError(f"fresh W did not work after focus recovery: {restored_active_command}")
        if max(abs(value) for value in restored_stopped_command.values()) > 0.02:
            raise AssertionError(f"recovered W release did not stop: {restored_stopped_command}")
        result["focus_out_and_recovery"] = {
            "active_before_focus_out": focus_active_command,
            "focus_out_intent": focus_lost_intent,
            "focus_out_command": focus_lost_command,
            "restored_idle_intent": restored_idle_intent,
            "fresh_w_command_after_restore": restored_active_command,
            "fresh_w_release_command": restored_stopped_command,
        }

        x11.key("w", True)
        pump(0.35)
        x11.minimize()
        pump(0.5)
        minimized_command = command()
        x11.key("w", False)
        if max(abs(value) for value in minimized_command.values()) > 1e-6:
            raise AssertionError(f"minimize did not hard-zero: {minimized_command}")
        result["minimized_command"] = minimized_command
        x11.focus()
        pump(0.6)

        x11.tap("Escape")
        pump(0.3)
        x11.key("w", True)
        pump(0.35)
        x11.key("w", False)
        escaped_command = command()
        if max(abs(value) for value in escaped_command.values()) > 1e-6:
            raise AssertionError(f"Esc release allowed movement: {escaped_command}")
        result["escape_released_command"] = escaped_command
        x11.focus()
        pump(0.4)

        x11.tap("l")
        wait_for(lambda: bool(node.status and node.status.get("flight_state") == "LANDING"), 3.0, "landing start")
        x11.lose_focus()
        wait_for(lambda: bool(node.status and node.status.get("flight_state") == "STOPPED"), 15.0, "landing")
        result["landing_completed_after_focus_loss"] = True
        result["landing_pose"] = node.position
        result["final_status"] = node.status
        result["passed"] = True
    except Exception as exc:
        result["passed"] = False
        result["error"] = repr(exc)
        raise
    finally:
        cleanup: dict[str, object] = {"physical_inputs_released": False, "x_stop_sent": False}
        cleanup_errors: list[str] = []
        try:
            x11.release_physical_inputs()
            cleanup["physical_inputs_released"] = True
        except Exception as exc:
            cleanup_errors.append(f"release_physical_inputs: {exc!r}")
        try:
            x11.focus()
            time.sleep(0.08)
            x11.tap("x")
            cleanup["x_stop_sent"] = True
            try:
                pump(0.30)
                if node.status is not None:
                    cleanup["command_after_x"] = command()
            except Exception as exc:
                cleanup_errors.append(f"pump_after_x: {exc!r}")
        except Exception as exc:
            cleanup_errors.append(f"focus_and_x: {exc!r}")
        cleanup["errors"] = cleanup_errors
        result["cleanup"] = cleanup
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(result, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
        x11.close()
        node.destroy_node()
        rclpy.try_shutdown()
    print(f"PASS: {args.output}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

