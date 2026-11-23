"""A cancelled waypoint stops the drone and ends the goal as cancelled, instead of flying on."""

from types import SimpleNamespace

from drone_flight import flight_publisher
from drone_flight.flight_publisher import DroneFlight
import pytest


class Handle:
    def __init__(self):
        self.is_cancel_requested = True
        self.request = SimpleNamespace(x=5.0, y=0.0, z=1.5, use_yaw=False, yaw=0.0, direct=False)
        self.ended = []

    def canceled(self):
        self.ended.append('canceled')

    def succeed(self):
        self.ended.append('succeed')

    def abort(self):
        self.ended.append('abort')


@pytest.fixture(autouse=True)
def ros_is_up(monkeypatch):
    monkeypatch.setattr(flight_publisher.rclpy, 'ok', lambda: True)


def fake_navigator():
    calls = []
    node = SimpleNamespace(hold_still=lambda: calls.append('hold'), create_rate=lambda hz: None,
                           get_coords=lambda: calls.append('flew') or None)
    node._cancelled = lambda handle, result: DroneFlight._cancelled(node, handle, result)
    return node, calls


def test_cancel_before_takeoff_holds_and_reports_cancelled():
    node, calls = fake_navigator()
    handle = Handle()
    result = DroneFlight.execute_callback(node, handle)
    assert handle.ended == ['canceled'] and calls == ['hold']
    assert 'cancelled' in result.result


def test_cancel_during_a_direct_leg():
    node, calls = fake_navigator()
    handle = Handle()
    result = DroneFlight._fly_direct(node, handle, None, SimpleNamespace(result=''),
                                     1.0, 0.0, 1.5, False, 0.0)
    assert handle.ended == ['canceled'] and 'flew' not in calls
    assert result.result == 'Goal cancelled; holding position.'
