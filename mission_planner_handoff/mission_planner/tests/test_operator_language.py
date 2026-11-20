"""Exercise operator-visible text without launching a simulator."""
import re
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from main import main


@pytest.mark.parametrize('command', [[], ['simulate'], ['keyboard'], ['capture'], ['mouse'], ['run']])
def test_cli_help_is_english(command, capsys):
    with pytest.raises(SystemExit) as result:
        main([*command, '--help'])
    help_text = capsys.readouterr().out
    assert result.value.code == 0
    assert 'usage:' in help_text and not re.search(r'[\u3400-\u9fff]', help_text)


def test_camera_control_title_and_capture_warning(tmp_path, monkeypatch, capsys):
    monkeypatch.setenv('QT_QPA_PLATFORM', 'offscreen')
    from PyQt5.QtWidgets import QApplication
    from keybord_control.capture_gui import CaptureWindow

    app = QApplication.instance() or QApplication([])
    window = CaptureWindow(SimpleNamespace(drone=0, output=tmp_path), Mock())
    try:
        assert 'Onboard Camera' in window.windowTitle()
        window.receive_status({'control_mode': 'KEYBOARD'})
        assert 'H search/pause' in window.windowTitle()
        window.save_current_frame()
        assert 'Cannot save a frame until a simulation run is connected.' in capsys.readouterr().out
    finally:
        window.close()
        app.processEvents()
