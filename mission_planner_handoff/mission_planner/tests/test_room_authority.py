"""Exercise operator authorization and the preview through the production callbacks."""
from collections import deque
import json
import time
from types import SimpleNamespace
from unittest.mock import Mock
import uuid

import numpy as np
import pytest
from PIL import Image
from PyQt5.QtCore import Qt
from PyQt5.QtTest import QTest
from PyQt5.QtWidgets import QApplication
from sensor_msgs.msg import Image as ImageMessage
from std_msgs.msg import String

from keybord_control.capture_gui import CaptureWindow
from keybord_control.ma52_scene import AUDITED_WORLD_SHA256
from keybord_control.supervisor import FlightSupervisor


@pytest.fixture
def supervisor():
    # No DDS publishers or motors. Use the real flight interlock, action and request handlers.
    s = object.__new__(FlightSupervisor)
    s._event = Mock()
    s.count_publishers = Mock(return_value=1)
    s.get_publishers_info_by_topic = Mock(return_value=[])
    s.get_name = Mock(return_value="supervisor")
    s.auto_task = s.auto_kind = s.room_session_id = s.room_region_id = None
    s.auto_state = "IDLE"
    s.auto_reason = s.room_reason = ""
    s.room_offer = ("SEARCHING", True, time.monotonic()+2.8)
    s.last_room_release = None
    s.auto_topic = "/manual_control/drone_0/auto_request"
    s.auto_command, s.current_command = np.zeros(4), np.zeros(4)
    s.auto_sent = s.input_blocked_until = 0.
    s.room_paused = s.hard_zero_requested = False
    s.external_command_publishers = []
    s.external_command_fault = False
    s.fatal_error = None
    s.seen_actions = deque(maxlen=128)
    s.world_info = {"selection": "ma52", "source_sha256": AUDITED_WORLD_SHA256}
    s.drone, s.run_id = 0, "run_test"
    s.pose_frame_id, s.pose_child_frame_id = "map", "drone_0"
    s.origin_position = np.array([0, 0, 0.05])
    s.current_position = np.array([0, 0, 1.])
    s.flight_state, s.motors_enabled = "FLYING", True
    s.keyboard_requested = True
    s.last_keyboard_heartbeat = s.pose_received_at = s.last_input_at = time.monotonic()
    s.command_timeout, s.mode_timeout = .35, .65
    s.input_data = s._zero_input()
    s.input_data["focus"] = True
    s.input_source_id, s.last_input_sequence = "window", 0
    s.yaw_rate = .3
    return s


def action(s, name, **overrides):
    payload = dict(event_id=uuid.uuid4().hex, action=name, run_id=s.run_id, issued=time.monotonic())
    s._on_action(String(data=json.dumps({**payload, **overrides})))


def request(s, phase="AUTO_NAVIGATING", **kwargs):
    payload = dict(run_id=s.run_id, task_id=s.auto_task, room_session_id=s.room_session_id,
                   region_id=0, phase=phase, sent=time.monotonic(), body_velocity=[.1, 0, 0, 0])
    s._on_auto_request(String(data=json.dumps({**payload, **kwargs})))


def test_h_pause_resume_revokes_old_token_and_locks_region(supervisor):
    s = supervisor
    action(s, "room_toggle")
    session, token = s.room_session_id, s.auto_task
    assert s.auto_kind == "ROOM" and session and token
    request(s, "ROOM_HOLD", region_id=None, body_velocity=[0]*4)
    assert s.room_region_id is None
    request(s)
    assert s.room_region_id == 0 and s.auto_command[0] > 0
    action(s, "go")
    assert s.auto_task == token
    action(s, "room_toggle", run_id="another_run")
    assert s.auto_task == token
    action(s, "room_toggle")
    assert s.room_paused and s.room_session_id == session and s.room_region_id == 0
    assert s.auto_task is None and s.hard_zero_requested and not s.auto_command.any()
    action(s, "go")
    assert s.room_paused and s.auto_task is None
    action(s, "room_toggle")
    assert s.auto_task and s.auto_task != token and s.room_session_id == session
    request(s, task_id=token)
    request(s, room_session_id="expired-session")
    assert not s.auto_command.any()
    request(s, region_id=1)
    assert s.room_reason == "OUT_OF_REGION" and s.room_session_id is None and s.auto_task is None
    assert not s.current_command.any() and s.motors_enabled


@pytest.mark.parametrize("paused", [True, False])
@pytest.mark.parametrize("event", ["stop", "land", "manual", "input", "focus"])
def test_operator_takeover_clears_entire_room(supervisor, event, paused):
    s = supervisor
    action(s, "room_toggle")
    request(s)
    if paused:
        action(s, "room_toggle")
    if event in {"input", "focus"}:
        data = {"source_id": "window", "sequence": 1, "forward": int(event == "input"), "focus": event != "focus"}
        s._on_input(String(data=json.dumps(data)))
    else:
        action(s, event)
    assert s.auto_task is None and s.room_session_id is None and not s.room_paused
    assert not s.current_command.any() and not s.auto_command.any() and s.hard_zero_requested
    assert s.flight_state == ("LANDING" if event == "land" else "FLYING") and s.motors_enabled


@pytest.mark.parametrize("failure", ["old_pose", "old_run", "wrong_world", "unfocused", "two_executors"])
def test_h_rejects_unverified_authority(supervisor, failure):
    s = supervisor
    if failure == "old_pose":
        s.pose_received_at -= 1
    elif failure == "wrong_world":
        s.world_info["source_sha256"] = "other"
    elif failure == "unfocused":
        s.input_data["focus"] = False
    elif failure == "two_executors":
        s.count_publishers.return_value = 2
    action(s, "room_toggle", run_id="old" if failure == "old_run" else s.run_id)
    assert not s.auto_task and not s.room_session_id and not s.auto_command.any()


def test_room_hold_then_confirmed_supervisor_zero(supervisor):
    s = supervisor
    action(s, "room_toggle")
    request(s)
    s.current_command[:] = s.auto_command
    request(s, "ROOM_HOLD", body_velocity=[0]*4)
    desired, hard_zero = s._desired_command(time.monotonic(), True, False)
    assert hard_zero and not desired.any()
    request(s, "STOP", reason="SEARCH_COMPLETE")
    assert s.auto_task is None and s.room_session_id is None and s.room_reason == "SEARCH_COMPLETE"
    assert not s.current_command.any() and not s.auto_command.any() and s.motors_enabled


def test_loss_of_executor_while_paused_revokes_resume(supervisor):
    s = supervisor
    action(s, "room_toggle")
    action(s, "room_toggle")
    s.count_publishers.return_value = 0
    s._check_command_owners()
    assert s.room_session_id is None and s.room_reason == "AUTO executor publisher count changed"


def test_camera_h_and_terminal_badge(tmp_path, monkeypatch):
    monkeypatch.setenv("QT_QPA_PLATFORM", "offscreen")
    app = QApplication.instance() or QApplication([])
    ros = Mock()
    window = CaptureWindow(SimpleNamespace(drone=0, output=tmp_path), ros)
    window.show()
    app.processEvents()
    try:
        window.receive_run_info({"run_id": "test_room"})
        window.receive_status({"run_id": "test_room", "room_session_id": "room-1"})
        QTest.keyClick(window, Qt.Key_H)
        assert ros.publish_action.call_args.args[0]["action"] == "room_toggle"
        raw = Image.new("RGB", (640, 480), "navy")
        frame = ImageMessage(width=640, height=480, encoding="rgb8", step=1920, data=raw.tobytes())
        frame.header.stamp.sec = 1
        window.receive_image(frame)
        result = dict(run_id="test_room", room_session_id="room-1", region_id=0, frame_id="gazebo_world_debug",
                      map_source="sdf_debug", pose_source="gazebo_ground_truth",
                      state="DEFERRED", waypoints_completed=2, checked_count=240, eligible=267)
        corner = lambda: window.image_label.pixmap().toImage().pixelColor(630, 10).name()
        window.receive_auto_room(result)
        window.receive_room_state(dict(run_id="test_room", region_id=0, source="LIVE_RGB_SIM_POSE_DEBUG",
                                       state="SEARCH_COMPLETE", exposure_monotonic=time.monotonic()))
        assert corner() == "#000080"
        window.receive_auto_room({**result, "state": "SEARCH_COMPLETE", "zero_confirmed": False})
        assert corner() == "#000080"
        window.receive_auto_room({**result, "state": "SEARCH_COMPLETE", "zero_confirmed": True, "manual_control_ready": True})
        assert corner() == "#174d39"
    finally:
        window.close()


def test_paused_room_accepts_only_fresh_scoped_release(supervisor):
    s = supervisor
    action(s, "room_toggle")
    session, former_token = s.room_session_id, s.auto_task
    action(s, "room_toggle")
    stop = dict(phase="STOP", body_velocity=[0]*4, reason="TIME_BUDGET")
    for bad in ({"phase":"AUTO_NAVIGATING"}, {"task_id":former_token}, {"room_session_id":"old"},
                {"run_id":"old"}, {"body_velocity":[.1,0,0,0]}, {"sent":time.monotonic()-1}):
        request(s, **{**stop, **bad})
        assert s.room_paused and s.room_session_id == session and s.auto_task is None
        assert not s.current_command.any() and not s.auto_command.any()
    request(s, **stop)
    assert not s.room_paused and s.room_session_id is None and s.room_reason == "TIME_BUDGET"
    assert s.motors_enabled and not s.current_command.any()


def test_h_starts_a_room_search_in_a_generated_world(supervisor):
    s = supervisor
    s.world_info = {"selection": "generated", "source_sha256": "a" * 64, "launched_file_sha256": "b" * 64}
    action(s, "room_toggle")
    assert s.auto_kind == "ROOM" and s.auto_task and s.room_session_id


@pytest.mark.parametrize("failure, reason", [
    ("grounded", "H rejected: take off with T and wait for a steady hover"),
    ("taking_off", "H rejected: wait for a steady hover (taking off)"),
    ("unfocused", "H rejected: click the camera window first"),
    ("wrong_world", "H rejected: the world is not verified (MA52 hash or generated SDF)"),
    ("two_executors", "H rejected: need exactly one waypoint executor, found 2"),
])
def test_h_rejection_names_the_failed_condition(supervisor, failure, reason):
    s = supervisor
    if failure == "grounded":
        s.flight_state, s.motors_enabled = "STOPPED", False
    elif failure == "taking_off":
        s.flight_state = "TAKING_OFF"
    elif failure == "unfocused":
        s.input_data["focus"] = False
    elif failure == "wrong_world":
        s.world_info["source_sha256"] = "other"
    elif failure == "two_executors":
        s.count_publishers.return_value = 2
    action(s, "room_toggle")
    assert not s.auto_task and s.auto_reason == reason


def test_camera_shows_generated_world_room_status(tmp_path, monkeypatch):
    monkeypatch.setenv("QT_QPA_PLATFORM", "offscreen")
    app = QApplication.instance() or QApplication([])
    window = CaptureWindow(SimpleNamespace(drone=0, output=tmp_path), Mock())
    window.show()
    app.processEvents()
    try:
        window.receive_run_info({"run_id": "gen_room", "world": {"selection": "generated"}})
        window.receive_status({"run_id": "gen_room", "room_session_id": "room-1"})
        packet = dict(run_id="gen_room", room_session_id="room-1", region_id=7, pose_source="gazebo_ground_truth",
                      state="SEARCHING", checked_count=40, eligible=264)
        window.receive_auto_room({**packet, "frame_id": "gazebo_world_debug", "map_source": "sdf_debug"})
        assert not window.auto_room_status
        window.receive_auto_room({**packet, "frame_id": "map", "map_source": "generated_sdf"})
        assert window.auto_room_status["checked_count"] == 40
    finally:
        window.close()


def test_h_rejection_relays_the_planner_blocked_reason(supervisor):
    s = supervisor
    s.room_offer = ("BLOCKED", False, time.monotonic() + 2.8)
    s.room_offer_reason = "drone is within 0.48 m of a wall or obstacle; fly toward the room centre, then press H"
    action(s, "room_toggle")
    assert not s.auto_task
    assert s.auto_reason == "H rejected: " + s.room_offer_reason


@pytest.mark.parametrize("latency_ms, fps, age, expected", [
    (20., 4., .5, ""),                                  # GPU: fresh boxes, no label
    (20., 4., 1.0, "STALE DETECTION"),                  # GPU: 1 s old is genuinely stale
    (350., 1.7, 1.0, "Detections 1.0 s behind"),       # lab VM CPU: shown, labelled
    (350., 1.7, 2.5, "STALE DETECTION"),                # never older than 2 s
])
def test_slow_detector_boxes_are_shown_with_their_lag(tmp_path, monkeypatch, latency_ms, fps, age, expected):
    # 2026-11-22 VM: the detector found the target in 36/42 reports (conf 0.83-0.97) but results arrived
    # 0.7-1.0 s after their frame, so the fixed 0.75 s window showed "STALE DETECTION" and never a box.
    monkeypatch.setenv("QT_QPA_PLATFORM", "offscreen")
    app = QApplication.instance() or QApplication([])  # keep a reference: Qt aborts if it is collected
    window = CaptureWindow(SimpleNamespace(drone=0, output=tmp_path), Mock())
    try:
        now = time.monotonic()
        window.current_frame = SimpleNamespace(received_monotonic=now)
        source = SimpleNamespace(received_monotonic=now - age)
        window.detector = SimpleNamespace(error=None, status="READY",
                                          snapshot=lambda: (source, {"detections": [{"class_name": "target"}]}),
                                          metrics=lambda: {"inference_latency_ms_mean": latency_ms, "detection_fps": fps})
        frame, result, state = window._display_selection()
        assert state == expected
        assert (result is not None) == (expected != "STALE DETECTION")
    finally:
        window.close()
