"""Regression checks for doorway replanning and traffic during return home."""
from unittest.mock import patch

from explore_runner import ExploreRunner, Goal, PASS_WAIT_S, VERIFY_WAIT_S
from test_explore_runner import Sim


def fleet():
    sim = Sim([], {'drone1': (0.0, 0.0), 'drone2': (1.0, 0.0)})
    runner = ExploreRunner(['drone1', 'drone2'], sim, run_id='coordination', targets_total=1)
    for name, drone in runner.drones.items():
        sim.pos[name][2] = 1.15
        drone.airborne = True
        drone.last_xyz = tuple(sim.pos[name][:3])
    return runner, sim


def test_normal_waypoint_still_replans():
    runner, sim = fleet()
    drone = runner.drones['drone1']
    drone.goal = Goal('search-1', 'search', (4.0, 0.0))
    drone.points = [(1.0, 0.0), (4.0, 0.0)]
    drone.narrow = [False, False]
    drone.single = [False, False]
    with patch.object(runner, '_plan', return_value=True) as replan:
        runner._leg_done(drone, 'SUCCEEDED', 1.0)
    replan.assert_called_once()


def test_reached_near_door_approaches_advance_to_the_crossing():
    runner, sim = fleet()
    drone = runner.drones['drone1']
    drone.goal = Goal('explore-1', 'explore', (4.0, 0.0))
    drone.points = [(0.05, 0.0), (0.06, 0.04), (1.6, 0.0)]
    drone.narrow = [False, False, True]
    drone.single = [True, True, True]
    with patch.object(runner, '_plan', return_value=True) as replan:
        for expected_leg in (1, 2):
            drone.leg_start_xy = (0.0, 0.0)
            drone.sent_xy = drone.points[drone.leg]
            runner._leg_done(drone, 'SUCCEEDED', expected_leg)
            assert drone.leg == expected_leg
        replan.assert_not_called()
    assert drone.points[drone.leg] == (1.6, 0.0)
    assert runner._stretch(drone, sim.pose(drone.id)) is not None


def test_short_non_passage_waypoint_still_replans():
    runner, sim = fleet()
    drone = runner.drones['drone1']
    drone.goal = Goal('search-1', 'search', (4.0, 0.0))
    drone.points = [(0.05, 0.0), (1.0, 0.0)]
    drone.narrow = [False, False]
    drone.single = [False, False]
    drone.leg_start_xy, drone.sent_xy = (0.0, 0.0), (0.05, 0.0)
    with patch.object(runner, '_plan', return_value=True) as replan:
        runner._leg_done(drone, 'SUCCEEDED', 1.0)
    replan.assert_called_once()


def test_temporary_teammate_blockage_does_not_abandon_home():
    runner, sim = fleet()
    drone = runner.drones['drone1']
    drone.goal = Goal('home-drone1', 'home', (4.0, 0.0), title='Return to base')
    drone.points, drone.narrow, drone.single = [(4.0, 0.0)], [False], [False]
    with patch.object(runner, '_make_way'), patch.object(runner.map, 'waiting_spot', return_value=None):
        runner._wait_for(drone, 'drone2', 1.0, sim.pose(drone.id), [(1.0, 0.0)])
        runner._wait_for(drone, 'drone2', PASS_WAIT_S + 2.0, sim.pose(drone.id), [(1.0, 0.0)])
    assert drone.goal is not None and drone.goal.kind == 'home'
    assert drone.home_blocked == 0
    assert drone.waiting_for == 'drone2'
    assert not drone.landed


def test_wait_records_the_geometry_used_for_the_decision():
    runner, sim = fleet()
    drone, other = runner.drones['drone1'], runner.drones['drone2']
    drone.goal = Goal('search-1', 'search', (4.0, 0.0))
    other.in_flight = True
    other.sent_xy = (1.0, 2.0)
    with patch.object(runner, '_make_way'), patch.object(runner.map, 'waiting_spot', return_value=None):
        runner._wait_for(drone, other.id, 1.0, sim.pose(drone.id), [(1.0, 0.0)],
                         checked_path=[(0.0, 0.0), (2.0, 0.0)])
    context = runner.summary()['drones']['drone1']['wait_context']
    assert context['blocker'] == 'drone2'
    assert context['checked_path'] == [(0.0, 0.0), (2.0, 0.0)]
    assert context['blocker_path'][0] == (1.0, 0.0)
    assert context['blocker_path'][-1] == (1.0, 2.0)


def test_landed_drone_does_not_keep_passage_reserved():
    runner, sim = fleet()
    first, other = runner.drones['drone1'], runner.drones['drone2']
    other.passage = (0, [(0.5, 0.0), (1.5, 0.0)])
    other.landed = True
    other.last_xyz = (1.0, 0.0, 0.05)
    assert runner._passage_clear(first, [(0.0, 0.0), (2.0, 0.0)]) is None
    assert other not in runner._flying_mates(first)
    other.last_xyz = (1.0, 0.0, 1.15)  # A landing command alone must not clear an airborne drone.
    assert runner._passage_clear(first, [(0.0, 0.0), (2.0, 0.0)]) == other.id


def test_search_still_releases_task_after_blockage():
    runner, sim = fleet()
    drone = runner.drones['drone1']
    drone.goal = Goal('search-1', 'search', (4.0, 0.0), title='Search')
    drone.points, drone.narrow, drone.single = [(4.0, 0.0)], [False], [False]
    with patch.object(runner, '_make_way'), patch.object(runner.map, 'waiting_spot', return_value=None):
        runner._wait_for(drone, 'drone2', 1.0, sim.pose(drone.id), [(1.0, 0.0)])
        runner._wait_for(drone, 'drone2', PASS_WAIT_S + 2.0, sim.pose(drone.id), [(1.0, 0.0)])
    assert drone.goal is None
    assert drone.home_blocked == 0


def test_return_resumes_after_teammate_clears():
    runner, sim = fleet()
    drone, other = runner.drones['drone1'], runner.drones['drone2']
    drone.goal = Goal('home-drone1', 'home', (4.0, 0.0), title='Return to base')
    drone.points, drone.narrow, drone.single = [(4.0, 0.0)], [False], [False]
    with patch.object(runner, '_make_way'), patch.object(runner.map, 'waiting_spot', return_value=None):
        runner._wait_for(drone, other.id, 1.0, sim.pose(drone.id), [(1.0, 0.0)])
        runner._wait_for(drone, other.id, PASS_WAIT_S + 2.0, sim.pose(drone.id), [(1.0, 0.0)])
    other.last_xyz = (1.0, 4.0, 1.15)
    with patch.object(runner.map, 'risk_along', return_value={'speed': None, 'kinds': []}):
        runner._send(drone, PASS_WAIT_S + 4.0, sim.pose(drone.id))
    assert drone.in_flight and drone.waiting_for is None
    assert sim.sent[-1] == (drone.id, (4.0, 0.0))


def test_crash_check_does_not_interrupt_another_crash_check():
    runner, sim = fleet()
    drone = runner.drones['drone1']
    drone.goal = Goal('check-drone2', 'check', (1.0, 0.0), incident='drone2')
    assert not runner._can_switch(drone, 'check', 10.0)
    assert not runner._can_switch(drone, 'home', 10.0, all_found=True)
    drone.goal = Goal('search-1', 'search', (1.0, 0.0))
    assert runner._can_switch(drone, 'check', 10.0)


def test_two_incidents_do_not_keep_switching_the_assigned_check():
    from test_explore_runner import ready_fleet

    runner, sim = ready_fleet({'drone1': (0, 0)})
    drone = runner.drones['drone1']
    runner.incident_xy = {'drone2': (3.0, 1.0), 'drone3': (3.0, -1.0)}
    goal = Goal('check-drone2', 'check', (2.0, 1.0), title='Check drone2', incident='drone2')
    runner._start(drone, goal, 0.0, sim.pose(drone.id))
    runner._send(drone, 0.0, sim.pose(drone.id))
    runner._assign_tasks(2.0, {drone.id: sim.pose(drone.id)})
    assert drone.goal is goal
    assert drone.switch_to is None
    assert not drone.cancel_requested


def test_a_waiting_drone_pulls_aside_once_then_gives_up_the_task():
    # Seed 111, 4 Dec: with a spot free every recheck, a drone pulled aside 12 times in 45 s and kept its task.
    runner, sim = fleet()
    drone = runner.drones['drone1']
    drone.goal = Goal('search-1', 'search', (4.0, 0.0), title='Search')
    drone.points, drone.narrow, drone.single = [(4.0, 0.0)], [False], [False]
    spots = []
    with patch.object(runner, '_make_way'), \
            patch.object(runner.map, 'waiting_spot', side_effect=lambda *a, **k: spots.append(1) or (0.0, -1.0)), \
            patch.object(runner.map, 'risk_along', return_value={'speed': None, 'kinds': []}):
        for t in (1.0, 3.0, 5.0, 7.0):
            drone.yield_to = None                      # the pull-aside leg has finished
            runner._wait_for(drone, 'drone2', t, sim.pose(drone.id), [(1.0, 0.0)])
        assert len(spots) == 1 and drone.goal is not None, 'pulled aside once, then held'
        drone.yield_to = None
        runner._wait_for(drone, 'drone2', PASS_WAIT_S + 2.0, sim.pose(drone.id), [(1.0, 0.0)])
    assert drone.goal is None, 'gave up the task after the wait limit'
    assert not drone.yielded


def crossing(other_xy, other_goal, speed, fresh=True, start=(-4.0, 0.0), goal=(4.0, 0.0)):
    """drone1 about to fly start -> goal; drone2 flying other_xy -> other_goal at `speed` (m/s)."""
    runner, sim = fleet()
    me, other = runner.drones['drone1'], runner.drones['drone2']
    sim.pos['drone1'][:2] = list(start)
    me.last_xyz = (*start, 1.15)
    other.last_xyz, other.sent_xy = (*other_xy, 1.15), tuple(other_goal)
    other.in_flight, other.speed = True, speed
    other.last_t = 10.0 if fresh else 5.0
    return runner, me, other


def test_a_teammate_crossing_well_ahead_in_time_does_not_hold_the_drone():
    runner, me, other = crossing((2.0, 1.0), (2.0, -5.0), 1.0)       # crosses x = 2 within ~1 s; drone1 needs 4.8 s+
    assert runner._teammate_in_the_way(me, (-4.0, 0.0), (4.0, 0.0), now=10.0) is None
    assert runner._teammate_in_the_way(me, (-4.0, 0.0), (4.0, 0.0)) is other, 'by place alone it would wait'


def test_hovering_stale_or_stopping_on_the_route_still_holds_the_drone():
    cases = {'hovering': crossing((2.0, 0.5), (2.0, 0.5), 0.0),
             'stale position': crossing((2.0, 1.0), (2.0, -5.0), 1.0, fresh=False),
             'its goal is on the route': crossing((2.0, 3.0), (2.0, 0.0), 1.0),
             'arrives when drone1 does': crossing((2.0, 6.0), (2.0, -5.0), 1.0)}
    for why, (runner, me, other) in cases.items():
        assert runner._teammate_in_the_way(me, (-4.0, 0.0), (4.0, 0.0), now=10.0) is other, why


def test_a_verify_has_right_of_way_over_a_teammates_route_but_not_through_the_teammate():
    # Teammates' run, 5 Dec: a verify was dropped three times, each time "Drone 3 is in the way".
    runner, me, other = crossing((2.0, 3.0), (2.0, -5.0), 0.05)       # slow: the timing check would not clear it
    me.goal = Goal('confirm-1', 'confirm', (4.0, 0.0), title='Verify target')
    other.goal = Goal('explore-1', 'explore', (2.0, -5.0), title='Explore')
    assert runner._teammate_in_the_way(me, (-4.0, 0.0), (4.0, 0.0), now=10.0) is None, 'its route gives way'
    other.goal = Goal('confirm-2', 'confirm', (2.0, -5.0), title='Verify target')
    assert runner._teammate_in_the_way(me, (-4.0, 0.0), (4.0, 0.0), now=10.0) is other, 'equal priority: as before'
    other.goal = Goal('explore-1', 'explore', (2.0, -5.0), title='Explore')
    other.last_xyz = (2.0, 0.3, 1.15)                                  # but it is on the verifier's leg
    assert runner._teammate_in_the_way(me, (-4.0, 0.0), (4.0, 0.0), now=10.0) is other, 'never through a drone'
    me.goal = Goal('search-1', 'search', (4.0, 0.0), title='Search')
    other.last_xyz = (2.0, 3.0, 1.15)
    assert runner._teammate_in_the_way(me, (-4.0, 0.0), (4.0, 0.0), now=10.0) is other, 'search has no right of way'


def test_a_verify_is_not_dropped_for_traffic_and_does_not_pull_aside_for_lower_work():
    runner, sim = fleet()
    drone, mate = runner.drones['drone1'], runner.drones['drone2']
    drone.goal = Goal('confirm-1', 'confirm', (4.0, 0.0), title='Verify target')
    drone.points, drone.narrow, drone.single = [(4.0, 0.0)], [False], [False]
    mate.goal = Goal('search-2', 'search', (1.0, 3.0), title='Search')
    spots = []
    with patch.object(runner, '_make_way'), \
            patch.object(runner.map, 'waiting_spot', side_effect=lambda *a, **k: spots.append(1) or (0.0, -1.0)):
        for t in (1.0, PASS_WAIT_S + 2.0, 30.0, VERIFY_WAIT_S - 1.0):
            runner._wait_for(drone, 'drone2', t, sim.pose(drone.id), [(1.0, 0.0)])
            assert drone.goal is not None and drone.goal.kind == 'confirm', t
        assert not spots, 'right of way: it holds its course, the teammate moves'
        runner._wait_for(drone, 'drone2', VERIFY_WAIT_S + 2.0, sim.pose(drone.id), [(1.0, 0.0)])
    assert drone.goal is None, 'after VERIFY_WAIT_S: another view next'
    assert any('another view next' in n['note'] for n in runner.notes)


def test_a_teammate_searching_in_the_way_moves_aside_for_a_verify():
    runner, sim = fleet()
    drone, mate = runner.drones['drone1'], runner.drones['drone2']
    drone.goal = Goal('confirm-1', 'confirm', (4.0, 0.0), title='Verify target at (4.0, 0.0)')
    drone.points, drone.leg = [(4.0, 0.0)], 0
    mate.goal = Goal('search-2', 'search', (1.0, 0.0), title='Search')
    mate.in_flight = False                                   # hovering at its search viewpoint, on the route
    with patch.object(runner.map, 'waiting_spot', return_value=(1.0, 2.0)), \
            patch.object(runner, '_fly_leg') as fly:
        runner._make_way(mate, drone, 5.0, sim.pose(drone.id))
    assert mate.yield_to == (1.0, 2.0) and fly.called
    assert any('giving way to its verify target' in n['note'] for n in runner.notes)
    mate.yield_to = None
    mate.goal = Goal('confirm-2', 'confirm', (1.0, 0.0), title='Verify target')
    with patch.object(runner.map, 'waiting_spot', return_value=(1.0, 2.0)), patch.object(runner, '_fly_leg'):
        runner._make_way(mate, drone, 6.0, sim.pose(drone.id))
    assert mate.yield_to is None, 'a teammate verifying too keeps its place'


def test_a_reservation_holds_only_the_part_of_the_passage_still_ahead():
    # Live seed 131 hard, 5 Dec: drone1 had reserved a single-file stretch from (-6.15, 4.24) south and was 1.6-2.6 m
    # down it, yet drone3 kept waiting for the stretch's start (0.5 m from its own route) and dropped five tasks.
    runner, sim = fleet()
    me, other = runner.drones['drone1'], runner.drones['drone2']
    other.passage = (3, [(0.0, 0.0), (0.0, -2.0), (0.0, -4.0), (0.0, -8.0)])
    other.last_xyz = (0.0, -3.0, 1.15)                       # already 3 m along it
    behind = [(-3.0, 0.4), (3.0, 0.4)]                       # crosses the stretch's start
    ahead = [(-3.0, -6.0), (3.0, -6.0)]                      # crosses where it is still going
    assert runner._passage_clear(me, behind) is None, 'the part it has flown is free'
    assert runner._passage_clear(me, ahead) == 'drone2', 'the part ahead is still held'
    assert runner._passage_clear(me, [(-3.0, -3.2), (3.0, -3.2)]) == 'drone2', 'and where it is'
