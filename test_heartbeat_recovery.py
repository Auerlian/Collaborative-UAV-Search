"""Recovery must wait for cancellation and healthy controller state before a retry."""
from unittest.mock import patch

from explore_runner import (ExploreRunner, Goal, HEARTBEAT_MAX_RETRIES,
                            HEARTBEAT_STILL_S, HEARTBEAT_HEALTH_WAIT_S)
from test_explore_runner import Sim


def fleet():
    sim = Sim([], {'drone1': (0.0, 0.0)})
    sim.pos['drone1'][2] = 1.15
    sim.heartbeat = lambda _: True
    sim.cancel = lambda _: True  # Delayed terminal result: request acceptance is not completion.
    runner = ExploreRunner(['drone1'], sim, run_id='heartbeat', targets_total=1)
    drone = runner.drones['drone1']
    drone.goal = Goal('task', 'explore', (4.0, 0.0), title='Explore frontier')
    drone.points, drone.narrow, drone.single = [(4.0, 0.0)], [False], [False]
    drone.airborne, drone.in_flight = True, True
    drone.progress_distance, drone.altitude, drone.leg_limit = 4.0, 1.15, 100.0
    return runner, sim, drone


def stall(runner, sim, drone, start):
    for i in range(int(HEARTBEAT_STILL_S) + 2):
        t = start + i
        drone.last_t = t
        runner._advance(drone, t, sim.pose('drone1'))


def test_retry_waits_for_cancel_result_and_rechecks_health():
    runner, sim, drone = fleet()
    stall(runner, sim, drone, 1.0)
    assert drone.heartbeat_cancel and drone.cancel_requested
    assert drone.heartbeat_retries == 1 and not sim.sent
    runner._advance(drone, 10.0, sim.pose('drone1'))
    assert drone.in_flight and not sim.sent
    sim.result['drone1'] = 'CANCELED'
    runner._advance(drone, 11.0, sim.pose('drone1'))
    assert drone.heartbeat_pending_since == 11.0 and not sim.sent
    sim.heartbeat = lambda _: False
    with patch.object(runner, '_plan', return_value=True) as replan:
        runner._advance(drone, 12.0, sim.pose('drone1'))
        replan.assert_not_called()
        sim.heartbeat = lambda _: True
        runner._advance(drone, 13.0, sim.pose('drone1'))
        replan.assert_called_once()
    assert drone.heartbeat_pending_since is None and not sim.sent
    with patch.object(runner, '_send') as send:
        runner._advance(drone, 14.0, sim.pose('drone1'))
        send.assert_called_once()


def test_stale_pose_and_near_waypoint_do_not_trigger_heartbeat():
    runner, sim, drone = fleet()
    stale = (*sim.pose('drone1')[:3], 999.0)
    for t in range(1, 12):
        drone.last_t = t
        runner._advance(drone, float(t), stale)
    assert not drone.cancel_requested
    drone.points = [(0.1, 0.0)]
    for t in range(12, 24):
        drone.last_t = t
        runner._advance(drone, float(t), sim.pose('drone1'))
    assert not drone.cancel_requested


def test_failed_or_crashed_cancellation_does_not_resend():
    for outcome in ('ABORTED', 'CRASHED'):
        runner, sim, drone = fleet()
        stall(runner, sim, drone, 1.0)
        sim.result['drone1'] = outcome
        runner._advance(drone, 11.0, sim.pose('drone1'))
        assert drone.heartbeat_pending_since is None
        assert not sim.sent


def test_retry_budget_and_unhealthy_timeout():
    runner, sim, drone = fleet()
    drone.heartbeat_retries = HEARTBEAT_MAX_RETRIES
    stall(runner, sim, drone, 1.0)
    assert drone.cancelling_blocked and not drone.heartbeat_cancel
    runner, sim, drone = fleet()
    drone.in_flight = False
    drone.heartbeat_pending_since = 1.0
    sim.heartbeat = lambda _: False
    runner._advance(drone, 1.0 + HEARTBEAT_HEALTH_WAIT_S, sim.pose('drone1'))
    assert drone.goal is None and not sim.sent
