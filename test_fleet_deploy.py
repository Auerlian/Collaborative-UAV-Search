"""A deployed fleet plan in the real mission runner (fake fleet, real scheduler): mission control decides."""
import json
from pathlib import Path
import tempfile
import unittest
from unittest import mock

import fleet_deploy
from fleet_deploy import DeployedControl
import fleet_sim as fs
import room_mission as rm
from room_mission_runner import MissionRunner
from test_room_mission import four_room_world
from test_room_mission_runner import Clock, FakeFleet

STEADY = fs.RiskProfile(0.6, 0.3, 1.5, 3, 0.1)


class Fleet(FakeFleet):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.speeds, self.cancelled = {}, []

    def set_max_speed(self, uav, mps):
        self.speeds.setdefault(uav, []).append(mps)

    def cancel(self, uav):
        self.cancelled.append(uav)
        self.pending.pop(uav, None)

    def land(self, uav):
        self.landed = getattr(self, 'landed', []) + [uav]


class DeployedMissionTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.TemporaryDirectory()
        cls.grid = rm.load_world(four_room_world(Path(cls.tmp.name) / 'w.sdf'))
        cls.fleet = [f'drone{i + 1}' for i in range(3)]
        cls.starts = {u: (cls.grid.spawns[i].x, cls.grid.spawns[i].y, 0.06) for i, u in enumerate(cls.fleet)}
        cls.start_regions = {u: int(cls.grid.spawns[i].room) for i, u in enumerate(cls.fleet)}
        cls.rooms = sorted(cls.grid.regions)
        cls.other = [r for r in cls.rooms if r not in cls.start_regions.values()]

    @classmethod
    def tearDownClass(cls):
        cls.tmp.cleanup()

    def control(self, roles, profiles=(STEADY,), hazards=None, rules=fs.ControlRules()):
        plan = fs.FleetPlan(tuple(fs.DronePlan(role, p) for role, p in roles), tuple(profiles), rules=rules)
        return DeployedControl(plan, self.fleet, hazards or {}, self.start_regions, seed=4)

    def fly(self, control, ticks=1500, script=None):
        clock = Clock()
        fleet = Fleet(clock, self.starts, script)
        runner = MissionRunner(self.grid, 'all', self.fleet, fleet, run_id='deploy-test',
                               out_dir=Path(self.tmp.name) / f'd{id(control)}', clock=clock, mission_control=control)
        for _ in range(ticks):
            runner.tick()
            clock.t += 0.5
            if runner.finished:
                break
        return runner, fleet

    def test_explorer_peeks_from_doorways_then_hands_over(self):
        control = self.control([('explorer', 0), ('finder', 0), ('finder', 0)])
        runner, fleet = self.fly(control)
        self.assertTrue(runner.finished)
        self.assertEqual({t['status'] for t in runner.summary()['tasks']}, {'completed'})
        reveals = [d for d in control.decisions if d['change'] == 'revealed']
        self.assertTrue(any(d['uav'] == 'drone1' for d in reveals))           # the explorer revealed rooms
        self.assertTrue(any(d['change'] == 'role' and d['uav'] == 'drone1' and d['to'] == 'finder'
                            for d in control.decisions))                      # then became a finder
        self.assertEqual(fleet.speeds['drone1'][0], STEADY.speed_mps)         # profile speed sent to the navigator
        record = json.loads((Path(runner.out_dir) / 'mission.json').read_text())
        self.assertIn('mission_control', record)

    def test_rooms_above_every_tolerance_are_left_and_the_mission_ends(self):
        careful = fs.RiskProfile(0.6, 0.3, 1.0, 0, 0.1)
        hot = self.other[0]
        control = self.control([('finder', 0)] * 3, (careful,), hazards={hot: 2})
        runner, _ = self.fly(control)
        self.assertTrue(runner.finished)
        status = {t['room']: t['status'] for t in runner.summary()['tasks']}
        self.assertNotEqual(status[hot], 'completed')
        self.assertEqual({s for r, s in status.items() if r != hot}, {'completed'})
        self.assertIn(hot, control.revealed)      # somebody went in, saw the hazard and turned back
        self.assertTrue(any('turning back' in n['note'] for n in runner.notes))

    def test_a_failed_drone_is_investigated_by_the_nearest_drone(self):
        hot = self.other[0]
        control = self.control([('finder', 0)] * 3, hazards={hot: 1}, rules=fs.ControlRules(crash_response='nearest'))
        with mock.patch.object(fleet_deploy.fs, 'hazard_rate', return_value=50.0):   # certain failure on entry
            runner, fleet = self.fly(control)
        failed = [d for d in control.decisions if d['change'] == 'failed']
        self.assertTrue(failed)     # with certain failure, a later finder may fail there too after the room reopens
        first = failed[0]
        sent = [d for d in control.decisions if d['change'] == 'role' and d['to'] == 'investigator' and d['t'] >= first['t']]
        self.assertTrue(sent and sent[0]['uav'] != first['uav'])
        resolved = [d for d in control.decisions if d['change'] == 'resolved']
        self.assertTrue(resolved and resolved[0]['t'] >= sent[0]['t'])
        self.assertTrue(any(d['change'] == 'role' and d['from'] == 'investigator' and d['uav'] == sent[0]['uav']
                            for d in control.decisions))
        self.assertIn(failed[0]['uav'], fleet.cancelled)                     # the failed drone was stopped
        self.assertTrue(runner.finished)

    def test_dwell_holds_the_drone_at_each_viewpoint(self):
        slow = fs.RiskProfile(0.6, 0.3, 4.0, 3, 0.1)
        control = self.control([('finder', 0)] * 3, (slow,))
        clock = Clock()
        fleet = Fleet(clock, self.starts)
        runner = MissionRunner(self.grid, [self.other[0]], self.fleet, fleet, run_id='dwell', out_dir=None,
                               clock=clock, mission_control=control)
        sent = []
        for _ in range(800):
            before = len(fleet.goals)
            runner.tick()
            if len(fleet.goals) > before:
                sent.append((clock.t, fleet.goals[-1]))
            clock.t += 0.5
            if runner.finished:
                break
        views = [t for t, goal in sent if goal[2] is not None]   # viewpoint goals carry a heading
        gaps = [b - a for a, b in zip(views, views[1:])]
        self.assertTrue(gaps and min(gaps) >= slow.dwell_s)

    def test_a_drone_flies_home_at_its_battery_reserve(self):
        control = self.control([('finder', 0)] * 3)
        control.drones['drone2'].energy = 0.125 * fs.BATTERY   # just above its reserve (10% + 2%)
        runner, _ = self.fly(control)
        self.assertEqual(control.drones['drone2'].state, 'landed')
        self.assertTrue(any('battery reserve' in n['note'] for n in runner.notes))
        self.assertTrue(runner.finished)
        # Home, and at the end the others, land for real (hovering drones drifted into each other).
        self.assertEqual(sorted(runner.transport.landed), ['drone1', 'drone2', 'drone3'])

    def test_a_drone_that_comes_free_investigates_before_taking_a_room(self):
        # Gazebo deploy 2026-11-23: drone2 failed; drone3's attempt then failed and the scheduler gave it a new
        # room in the same tick, before the "nearest drone investigates" rule could claim it.
        control = self.control([('finder', 0)] * 3, rules=fs.ControlRules(crash_response='nearest'))
        clock = Clock()
        fleet = Fleet(clock, self.starts, goal_s=5.0)
        runner = MissionRunner(self.grid, 'all', self.fleet, fleet, run_id='free', out_dir=None, clock=clock,
                               mission_control=control)
        for _ in range(4):
            runner.tick()
            clock.t += 0.5
        busy = [u for u, d in runner.drones.items() if d.attempt]
        self.assertTrue(len(busy) >= 2)
        victim, other = busy[0], busy[1]
        control.fail(victim, control.drones[victim].region, runner.now(), 'test failure')
        runner._drone_failed(runner.drones[victim], 'test failure')
        advance = runner._advance

        def ends_mid_tick(drone, now):     # the attempt ends while drones advance, inside the tick
            if drone.id == other:
                runner._abandon(drone, 'test: the attempt ended')
            else:
                advance(drone, now)
        runner._advance = ends_mid_tick
        runner.tick()
        self.assertEqual(control.role(other), 'investigator')
        self.assertIsNone(runner.drones[other].attempt)
        self.assertEqual(runner.drones[other].job, 'investigate')

    def test_a_drone_sent_home_never_takes_rooms_again_and_lands_if_home_is_unreachable(self):
        # Gazebo deploy 2026-11-23: flights home aborted, the home job was dropped and the scheduler handed the
        # drone new rooms, five times in 10 s, until its battery ran out.
        control = self.control([('finder', 0)] * 3)
        control.drones['drone2'].energy = 0.125 * fs.BATTERY

        class StuckHome(Fleet):
            def send_goal(self, uav, xyz, yaw=None, direct=False, max_speed=0.0):
                super().send_goal(uav, xyz, yaw, direct, max_speed)
                if uav == 'drone2' and control.drones['drone2'].state == 'returning':
                    self.pending[uav] = 'ABORTED'          # every leg of its flight home fails
        clock = Clock()
        fleet = StuckHome(clock, self.starts)
        runner = MissionRunner(self.grid, 'all', self.fleet, fleet, run_id='stuck', out_dir=None, clock=clock,
                               mission_control=control)
        returned_at = None
        for _ in range(1500):
            runner.tick()
            if returned_at is None and control.drones['drone2'].state == 'returning':
                returned_at = runner.now()
            if returned_at is not None:
                self.assertIsNone(runner.drones['drone2'].attempt)     # never a room once sent home
            clock.t += 0.5
            if runner.finished:
                break
        self.assertIsNotNone(returned_at)
        self.assertEqual(control.drones['drone2'].state, 'landed')
        self.assertTrue(any('landed where it was' in d['why'] for d in control.decisions if d['uav'] == 'drone2'))
        self.assertTrue(runner.finished)

    def test_no_decisions_before_the_drones_have_poses(self):
        # 2026-11-23 first Gazebo deploy: before SLAM poses arrived, the distance home was unknown (infinite),
        # drone1 was sent home "at its battery reserve" after 1.5 s, and the job start crashed on the missing pose.
        control = self.control([('explorer', 0), ('finder', 0), ('finder', 0)])
        clock = Clock()
        fleet = Fleet(clock, self.starts)
        real_pose = fleet.pose
        fleet.pose = lambda uav: None if clock.t < 120.0 else real_pose(uav)   # no SLAM for the first 20 s
        runner = MissionRunner(self.grid, 'all', self.fleet, fleet, run_id='late-poses', out_dir=None, clock=clock,
                               mission_control=control)
        for _ in range(1500):
            runner.tick()
            clock.t += 0.5
            if runner.finished:
                break
        self.assertFalse(any(n['note'].endswith('battery reserve') for n in runner.notes))
        self.assertTrue(all(d.state == 'flying' for d in control.drones.values()))
        self.assertTrue(runner.finished)

    def test_a_drone_that_tips_over_in_gazebo_is_taken_out_and_its_room_handed_on(self):
        # Gazebo deploy 2026-11-23: drone1 tipped over in a doorway (PX4 tilt 75 deg); mission control still
        # counted it flying, and its room and every other waited for it until the run was stopped.
        control = self.control([('finder', 0)] * 3, rules=fs.ControlRules(crash_response='nearest'))
        clock = Clock()
        fleet = Fleet(clock, self.starts)
        start = clock.t
        fleet.tilt_deg = lambda uav: 75.0 if uav == 'drone1' and clock.t >= start + 5.0 else 2.0
        runner = MissionRunner(self.grid, 'all', self.fleet, fleet, run_id='tipped', out_dir=None, clock=clock,
                               mission_control=control)
        for _ in range(1500):
            runner.tick()
            clock.t += 0.5
            if runner.finished:
                break
        self.assertEqual(control.drones['drone1'].state, 'lost')
        self.assertTrue(any(d['change'] == 'failed' and 'tipped over' in d['why'] for d in control.decisions))
        self.assertTrue(runner.drones['drone1'].crashed)
        self.assertTrue(runner.finished)
        self.assertEqual({t['status'] for t in runner.summary()['tasks']}, {'completed'})   # the others did it all
        self.assertTrue(all(not t.get('uav') == 'drone1' or t['status'] == 'completed'
                            for t in runner.summary()['tasks']))

    def test_a_drone_that_comes_down_without_being_landed_has_crashed_but_not_before_takeoff(self):
        control = self.control([('finder', 0)] * 3)
        clock = Clock()
        fleet = Fleet(clock, self.starts)
        real_pose, start = fleet.pose, clock.t

        def pose(uav):                                   # drone2 falls to the floor 6 s in
            xyz, quat, stamp, age = real_pose(uav)
            return ((xyz[0], xyz[1], 0.1), quat, stamp, age) if uav == 'drone2' and clock.t >= start + 6.0 else (xyz, quat, stamp, age)
        fleet.pose = pose
        runner = MissionRunner(self.grid, 'all', self.fleet, fleet, run_id='fell', out_dir=None, clock=clock,
                               mission_control=control)
        for _ in range(2):                               # on the ground before takeoff: not a crash
            runner.tick()
            clock.t += 0.5
        self.assertFalse(any(d.crashed for d in runner.drones.values()))
        for _ in range(1500):
            runner.tick()
            clock.t += 0.5
            if runner.finished:
                break
        self.assertIn('without being landed', runner.drones['drone2'].crashed)
        self.assertEqual([u for u, d in runner.drones.items() if d.crashed], ['drone2'])
        self.assertTrue(runner.finished)

    def test_an_investigation_that_cannot_reach_the_room_is_closed_and_the_drone_goes_back_to_work(self):
        # Gazebo deploy 2026-11-23: the investigator's doorway leg aborted every 5 s for over an hour.
        control = self.control([('finder', 0)] * 3, rules=fs.ControlRules(crash_response='nearest'))
        clock = Clock()

        class Blocked(Fleet):
            def send_goal(self, uav, xyz, yaw=None, direct=False, max_speed=0.0):
                super().send_goal(uav, xyz, yaw, direct, max_speed)
                if control.role(uav) == 'investigator':
                    self.pending[uav] = 'ABORTED'
        fleet = Blocked(clock, self.starts)
        runner = MissionRunner(self.grid, 'all', self.fleet, fleet, run_id='unreachable', out_dir=None, clock=clock,
                               mission_control=control)
        for _ in range(4):
            runner.tick()
            clock.t += 0.5
        victim = next(u for u, d in runner.drones.items() if d.attempt)
        control.fail(victim, control.drones[victim].region, runner.now(), 'test failure')
        runner._drone_failed(runner.drones[victim], 'test failure')
        for _ in range(1500):
            runner.tick()
            clock.t += 0.5
            if runner.finished:
                break
        resolved = [d for d in control.decisions if d['change'] == 'resolved']
        self.assertTrue(resolved and 'as near as it could get' in resolved[0]['why'])
        self.assertTrue(runner.finished)

    def test_the_last_drone_closes_unreachable_investigations_then_searches_the_rest(self):
        # Gazebo deploy 2026-11-24: closing the first of two investigations ended the mission with 8 rooms left.
        control = self.control([('finder', 0)] * 3, rules=fs.ControlRules(crash_response='nearest'))
        clock = Clock()

        class Blocked(Fleet):
            def send_goal(self, uav, xyz, yaw=None, direct=False, max_speed=0.0):
                super().send_goal(uav, xyz, yaw, direct, max_speed)
                if control.role(uav) == 'investigator':
                    self.pending[uav] = 'ABORTED'
        fleet = Blocked(clock, self.starts)
        runner = MissionRunner(self.grid, 'all', self.fleet, fleet, run_id='last', out_dir=None, clock=clock,
                               mission_control=control)
        for _ in range(2):
            runner.tick()
            clock.t += 0.5
        for victim in ('drone1', 'drone2'):
            control.fail(victim, control.drones[victim].region, runner.now(), 'test crash')
            runner._drone_failed(runner.drones[victim], 'test crash')
        for _ in range(3000):
            runner.tick()
            clock.t += 0.5
            if runner.finished:
                break
        self.assertEqual(len([d for d in control.decisions if d['change'] == 'resolved']), 2)
        self.assertEqual(control.role('drone3'), 'finder')
        self.assertTrue(runner.finished)
        self.assertEqual({t['status'] for t in runner.summary()['tasks']}, {'completed'})

    def test_simulated_failures_can_be_switched_off_for_a_full_map_run(self):
        hot = self.other[0]
        plan = fs.FleetPlan(tuple(fs.DronePlan('finder', 0) for _ in range(3)), (STEADY,))
        control = DeployedControl(plan, self.fleet, {hot: 1}, self.start_regions, seed=4, simulated_failures=False)
        with mock.patch.object(fleet_deploy.fs, 'hazard_rate', return_value=50.0):   # certain failure, if simulated
            runner, _ = self.fly(control)
        self.assertFalse([d for d in control.decisions if d['change'] == 'failed'])
        self.assertEqual({t['status'] for t in runner.summary()['tasks']}, {'completed'})

    def test_legs_fly_at_door_search_and_transit_speeds(self):
        profile = fs.RiskProfile(0.5, 0.3, 1.0, 3, 0.1, 1.2)       # search 0.5 m/s, transit 1.2 m/s
        control = self.control([('finder', 0)] * 3, (profile,))
        import room_mission_runner
        with mock.patch.object(room_mission_runner, 'PER_LEG_SPEEDS', True):
            runner, fleet = self.fly(control)
        self.assertTrue(runner.finished)
        by_kind = {}
        for (uav, xyz, yaw, direct), (_, speed) in zip(fleet.goals, fleet.leg_speeds):
            kind = 'viewpoint' if yaw is not None else 'door' if speed == 0.3 else 'other'
            by_kind.setdefault(kind, set()).add(speed)
        self.assertEqual(by_kind['viewpoint'], {0.5})
        self.assertEqual(by_kind['door'], {0.3})
        self.assertEqual(by_kind['other'], {1.2})
        self.assertEqual(fleet.speeds['drone1'][0], 1.2)          # the navigator's cap: the faster speed

    def test_the_battery_reserve_uses_each_drones_measured_pace(self):
        profile = fs.RiskProfile(0.5, 0.3, 1.0, 3, 0.1, 1.2)
        control = self.control([('finder', 0)] * 3, (profile,))
        clock = Clock()
        fleet = Fleet(clock, self.starts, goal_s=4.0)
        runner = MissionRunner(self.grid, 'all', self.fleet, fleet, run_id='pace', out_dir=None, clock=clock,
                               mission_control=control)
        far = self.other[-1]
        before = runner._seconds_to('drone1', far)                # guess: half the transit speed, 20 s a door
        for _ in range(200):
            runner.tick()
            clock.t += 0.5
        drone = runner.drones['drone1']
        self.assertIsNotNone(drone.pace_mps)
        self.assertNotEqual(runner._seconds_to('drone1', far), before)
        drone.pace_mps, drone.door_s = 1.0, 10.0
        route = rm.plan_route(self.grid, fleet.pose('drone1')[0], far)
        self.assertAlmostEqual(runner._seconds_to('drone1', far),
                               route.length_m / 1.0 + 10.0 * (len(route.waypoints) // 2))

    def test_a_deployment_file_uses_the_worlds_own_hazard_layer(self):
        import fleet_testmaps as ft
        plan = fs.fixed_plan([('finder', STEADY)] * 3)
        path = Path(self.tmp.name) / 'deployment.json'
        path.write_text(json.dumps({'plan': plan.to_dict(), 'hazards': 'many', 'source_run': 'x' * 32,
                                    'simulated_failures': False}))
        control = DeployedControl.from_file(path, self.fleet, self.grid)
        expected = {r.id: r.hazard for r in ft.build(self.grid.seed, 'many', self.grid.settings).rooms if r.hazard}
        self.assertEqual(control.hazards, expected)
        self.assertEqual(set(control.revealed), set(self.start_regions.values()))
        self.assertFalse(control.simulated_failures)


if __name__ == '__main__':
    unittest.main()
