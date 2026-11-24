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

