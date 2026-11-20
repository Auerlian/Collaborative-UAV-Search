"""The room completion notice belongs to the camera preview, not the captured RGB."""
import time
from types import SimpleNamespace
from unittest.mock import Mock

from PIL import Image
from PyQt5.QtWidgets import QApplication
from sensor_msgs.msg import Image as ImageMessage

from keybord_control.capture_gui import CaptureWindow


def test_room_completion_preview(tmp_path, monkeypatch):
    monkeypatch.setenv("QT_QPA_PLATFORM", "offscreen")
    app = QApplication.instance() or QApplication([])
    window = CaptureWindow(SimpleNamespace(drone=0, output=tmp_path), Mock())
    window.show()
    app.processEvents()
    try:
        window.receive_run_info({"run_id": "test_room"})
        raw = Image.new("RGB", (640, 480), "navy")
        frame = ImageMessage(width=640, height=480, encoding="rgb8", step=1920, data=raw.tobytes())
        frame.header.stamp.sec = 1
        window.receive_image(frame)
        original = window.image_label.pixmap().toImage()
        complete = dict(state="SEARCH_COMPLETE", region_id=0, run_id="test_room",
                        source="LIVE_RGB_SIM_POSE_DEBUG", exposure_monotonic=time.monotonic())
        for override in ({"state": "SEARCHING"}, {"state": "BLOCKED"}, {"state": "DEFERRED"},
                         {"run_id": "old_run"}, {"source": "REPLAY"},
                         {"exposure_monotonic": time.monotonic() - 4}):
            window.receive_room_state({**complete, **override})
            assert window.image_label.pixmap().toImage() == original

        window.receive_room_state(complete)
        assert window.image_label.pixmap().toImage() == original
        terminal = dict(complete, room_session_id="sid", frame_id="gazebo_world_debug", map_source="sdf_debug",
                        pose_source="gazebo_ground_truth", zero_confirmed=True, manual_control_ready=True)
        window.receive_auto_room(terminal)
        displayed = window.image_label.pixmap().toImage()
        assert displayed.pixelColor(630, 10).name() == "#174d39"
        assert displayed.copy(0, 0, 400, 480) == original.copy(0, 0, 400, 480)
        assert window.save_current_frame(None, time.monotonic())
        saved = next((window.session_path / "images").glob("*.png"))
        with Image.open(saved) as photo:
            assert photo.tobytes() == raw.tobytes()

        window.receive_room_state({**complete, "state": "SEARCHING", "region_id": 1})
        assert window.image_label.pixmap().toImage() == original
        window.receive_room_state(complete)
        window.receive_run_info({"run_id": "next_run"})
        window.receive_image(frame)
        assert window.image_label.pixmap().toImage() == original
    finally:
        window.close()
