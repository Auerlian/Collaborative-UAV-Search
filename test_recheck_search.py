"""Search second-pass regressions, using only the simulated transport and map."""
import math
from unittest.mock import patch

import numpy as np

import exploration as ex
from explore_runner import Goal, NOTHING_LEFT_S, RECHECK_LIMIT_S, RECHECK_MAX_ATTEMPTS
from test_explore_runner import ready_fleet
from test_task_allocation import room_map


def test_observation_headings_are_fresh_distinct_and_exclude_close_floor():
    m = room_map()
    distant = m.cell((3.0, 2.0))
    too_close = m.cell((1.5, 2.0))
    m.add_view((1.0, 2.0), 0.0, record_heading=False)
    assert m.view_headings[distant] == 0  # unknown camera freshness is not evidence
    m.add_view((1.0, 2.0), 0.0, record_heading=True)
    first = int(m.view_headings[distant])
    assert first and int(m.view_headings[too_close]) == 0
    m.add_view((1.0, 2.0), 0.0, record_heading=True)
    assert int(m.view_headings[distant]) == first  # repeated samples are one direction
    m.add_view((3.0, 0.5), math.pi / 2, record_heading=True)
    assert bin(int(m.view_headings[distant])).count('1') == 2
    m._ensure(np.array([[m.k0[0] - 10, m.k0[1] - 10]]))
    assert bin(int(m.view_headings[m.cell((3.0, 2.0))])).count('1') == 2


def test_recheck_view_is_reachable_and_uses_a_different_heading():
    m = room_map()
    field = m.costs_from((1.0, 2.0))
    m.view_headings[m.derived()['free']] = np.uint8(1 << 4)  # everything seen facing east
    view = m.best_recheck_view(field)
    assert view is not None
    xy, yaw, gain, k = view
    assert math.isfinite(field[0][m.cell(xy)]) and m.safe()[m.cell(xy)]
    assert abs((yaw + math.pi) % (2 * math.pi) - math.pi) >= math.pi / 2 - 1e-6
    assert gain >= 0.5
    m.view_headings[m.derived()['free']] = np.uint8((1 << 4) | (1 << 5))
    assert m.best_recheck_view(field) is not None  # adjacent headings are still a narrow view
    m.view_headings[m.derived()['free']] = np.uint8((1 << 4) | (1 << 6))
    assert m.best_recheck_view(field) is None  # already has two independent heading bins


def test_second_pass_is_bounded_and_only_runs_when_targets_are_missing():
    runner, sim = ready_fleet({'drone1': (0.0, 0.0)})
    drone = runner.drones['drone1']
    pose = {drone.id: sim.pose(drone.id)}
    with patch.object(runner, '_allocate', return_value=False):
        runner._assign_tasks(0.0, pose)
        runner._assign_tasks(NOTHING_LEFT_S + 1, pose)
    assert runner.recheck_started == NOTHING_LEFT_S + 1
    assert drone.goal is not None and drone.goal.recheck
    assert len(runner.recheck_attempted) == 1
    assert any('second look' in x['note'] for x in runner.notes)
    assert not runner._assign_rechecks(runner.recheck_started + RECHECK_LIMIT_S, pose, [drone], {drone.id: runner.map.costs_from((0, 0))})
    runner._assign_tasks(runner.recheck_started + RECHECK_LIMIT_S, pose)
    assert runner.recheck_finished
    assert len(runner.recheck_attempted) <= RECHECK_MAX_ATTEMPTS
    assert drone.goal is None or drone.goal.kind == 'home' or (drone.switch_to and drone.switch_to.kind == 'home')


def test_all_targets_found_never_starts_second_pass():
    runner, sim = ready_fleet({'drone1': (0.0, 0.0)})
    drone = runner.drones['drone1']
    runner.targets_total = 0
    runner._assign_tasks(NOTHING_LEFT_S + 1, {drone.id: sim.pose(drone.id)})
    assert runner.recheck_started is None
    assert not runner.recheck_attempted


def test_second_look_does_not_promote_planned_coverage_or_requeue_failure():
    runner, sim = ready_fleet({'drone1': (0.0, 0.0)})
    drone = runner.drones['drone1']
    goal = Goal('recheck-1', 'search', (1.0, 0.0), 0.0, title='Second look', recheck=True)
    drone.goal = goal
    with patch.object(runner.map, 'mark_view') as mark:
        runner._goal_done(drone, 1.0)
    mark.assert_not_called()
    drone.goal = goal
    runner._fail_goal(drone, 2.0, 'no route')
    assert goal.id not in runner.waiting_tasks


def test_processed_frame_uses_acquisition_pose_and_ignores_duplicates():
    from test_explore_runner import CAMERA

    runner, sim = ready_fleet({'drone1': (-2.0, 0.0)})
    runner.set_camera(CAMERA)
    cell = runner.map.cell((0.0, 0.0))
    runner.on_detections('drone1', 4.0, (-2.0, 0.0, 1.15, 0.0), [], 640, 480)
    first = int(runner.map.view_headings[cell])
    assert first
    runner.on_detections('drone1', 4.0, (0.0, -2.0, 1.15, math.pi / 2), [], 640, 480)
    runner.on_detections('drone1', 3.0, (0.0, -2.0, 1.15, math.pi / 2), [], 640, 480)
    assert int(runner.map.view_headings[cell]) == first
    runner.on_detections('drone1', 5.0, (0.0, -2.0, 1.15, math.pi / 2), [], 640, 480)
    assert bin(int(runner.map.view_headings[cell])).count('1') == 2


def test_failed_view_uses_remaining_attempts_without_requeueing_forever():
    runner, sim = ready_fleet({'drone1': (0.0, 0.0)})
    drone = runner.drones['drone1']
    runner.recheck_started = 0.0
    pose = {drone.id: sim.pose(drone.id)}
    fields = {drone.id: runner.map.costs_from((0.0, 0.0))}
    first = ((1.0, 0.0), 0.0, 1.0, 0)
    second = ((2.0, 0.0), math.pi / 2, 1.0, 4)
    def start(d, goal, now, p):
        if goal.xy == second[0]:
            d.goal = goal
    with patch.object(runner.map, 'best_recheck_view', side_effect=[first, second, None]), patch.object(runner, '_start', side_effect=start):
        assert runner._assign_rechecks(1.0, pose, [drone], fields)
    assert len(runner.recheck_attempted) == 2
    assert drone.goal is not None and drone.goal.xy == second[0]


def test_second_pass_stops_after_six_failed_viewpoints():
    runner, sim = ready_fleet({'drone1': (0.0, 0.0)})
    drone = runner.drones['drone1']
    runner.recheck_started = 0.0
    pose = {drone.id: sim.pose(drone.id)}
    fields = {drone.id: runner.map.costs_from((0.0, 0.0))}
    views = [((float(i), 0.0), 0.0, 1.0, 0) for i in range(1, RECHECK_MAX_ATTEMPTS + 1)]
    with patch.object(runner.map, 'best_recheck_view', side_effect=views) as best, patch.object(runner, '_start'):
        assert not runner._assign_rechecks(1.0, pose, [drone], fields)
    assert len(runner.recheck_attempted) == RECHECK_MAX_ATTEMPTS
    assert best.call_count == RECHECK_MAX_ATTEMPTS


def test_target_found_during_second_pass_switches_to_home():
    runner, sim = ready_fleet({'drone1': (0.0, 0.0)})
    drone = runner.drones['drone1']
    runner.recheck_started = 1.0
    goal = Goal('recheck-1', 'search', (1.0, 0.0), 0.0, title='Second look', recheck=True)
    runner._start(drone, goal, 2.0, sim.pose(drone.id))
    with patch.object(runner.targets, 'summary', return_value={'found_count': 1}):
        runner._assign_tasks(3.0, {drone.id: sim.pose(drone.id)})
    assert runner.phase == 'home'
    assert drone.goal is not None and drone.goal.kind == 'home'


def test_detected_candidate_can_finish_confirmation_after_recheck_deadline():
    runner, sim = ready_fleet({'drone1': (0.0, 0.0)})
    drone = runner.drones['drone1']
    runner.recheck_started = 1.0
    drone.goal = Goal('confirm-1', 'confirm', (1.0, 0.0), title='Confirm target', target=1)
    poses = {drone.id: sim.pose(drone.id)}
    fields = {drone.id: runner.map.costs_from((0.0, 0.0))}
    assert runner._assign_rechecks(RECHECK_LIMIT_S + 2.0, poses, [drone], fields)
    assert drone.goal.kind == 'confirm'
