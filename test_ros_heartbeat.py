"""PX4 and action-server health is required before retrying a stalled goal."""
import threading
from types import SimpleNamespace
from unittest.mock import patch

from room_mission_node import GOAL_STATUS, RosTransport, VehicleStatus


def test_cancelled_action_is_distinct_from_aborted():
    assert GOAL_STATUS[5] == 'CANCELED'
    assert GOAL_STATUS[6] == 'ABORTED'


def test_heartbeat_requires_fresh_armed_offboard_status_and_action_server():
    transport = object.__new__(RosTransport)
    transport.lock = threading.Lock()
    transport.px4_status, transport.system_ids = {}, {}
    server = SimpleNamespace(server_is_ready=lambda: True)
    transport.clients = {'drone1': server}
    msg = SimpleNamespace(system_id=1, nav_state=VehicleStatus.NAVIGATION_STATE_OFFBOARD,
                          arming_state=VehicleStatus.ARMING_STATE_ARMED)
    with patch('room_mission_node.time.monotonic', return_value=100.0):
        assert not transport.heartbeat('drone1')
        transport._status('drone1', 1, msg)
        assert transport.heartbeat('drone1')
        server.server_is_ready = lambda: False
        assert not transport.heartbeat('drone1')
        server.server_is_ready = lambda: True
        msg.arming_state = 0
        transport._status('drone1', 1, msg)
        assert not transport.heartbeat('drone1')
        msg.arming_state = VehicleStatus.ARMING_STATE_ARMED
        msg.nav_state = 0
        transport._status('drone1', 1, msg)
        assert not transport.heartbeat('drone1')
        msg.nav_state = VehicleStatus.NAVIGATION_STATE_OFFBOARD
        transport._status('drone1', 1, msg)
    with patch('room_mission_node.time.monotonic', return_value=121.0):
        assert not transport.heartbeat('drone1')
