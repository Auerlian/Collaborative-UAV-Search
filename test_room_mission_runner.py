"""Mission runner against a fake fleet (no ROS): the real FleetCoordinator, scheduler and kernel decide."""
import json
import tempfile
from pathlib import Path
import unittest

from scipy.spatial.transform import Rotation

import room_mission as rm
from room_mission_runner import MissionRunner
from test_room_mission import four_room_world


class Clock:
    def __init__(self):
        self.t = 100.0

    def __call__(self):
        return self.t


class FakeFleet:
    """Goals succeed on the next tick and move the drone there. `script` overrides outcomes per UAV."""

    def __init__(self, clock, starts, script=None, goal_s=0.0):
        self.clock, self.script, self.goal_s = clock, script or {}, goal_s
        self.ready = {}
        self.xyz = {u: tuple(map(float, xyz)) for u, xyz in starts.items()}
        self.yaw = {u: 0.0 for u in starts}
        self.pending, self.goals = {}, []
        self.stamp = 1

    def send_goal(self, uav, xyz, yaw=None, direct=False, max_speed=0.0):
        self.goals.append((uav, tuple(xyz), yaw, direct))
        self.leg_speeds = getattr(self, 'leg_speeds', []) + [(uav, max_speed)]
        outcomes = self.script.get(uav)
        outcome = outcomes.pop(0) if outcomes else 'SUCCEEDED'
        self.pending[uav] = outcome
        self.ready[uav] = self.clock() + self.goal_s
        if outcome == 'SUCCEEDED':
            self.xyz[uav] = tuple(xyz)
            if yaw is not None:
                self.yaw[uav] = yaw

    def goal_result(self, uav):
        if self.clock() < self.ready.get(uav, 0.0):
            return None
        return self.pending.pop(uav, None)

    def pose(self, uav):
        self.stamp += 1
        return self.xyz[uav], tuple(Rotation.from_euler('z', self.yaw[uav]).as_quat()), self.stamp * 10**8, 0.1

    def camera_age(self, uav):
        return 0.2


class MissionRunnerTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.TemporaryDirectory()
        cls.grid = rm.load_world(four_room_world(Path(cls.tmp.name) / 'w.sdf'))
        spawns = cls.grid.spawns
        cls.starts = {f'drone{i + 1}': (spawns[i].x, spawns[i].y, 0.06) for i in range(3)}

    @classmethod
    def tearDownClass(cls):
        cls.tmp.cleanup()

    def run_mission(self, rooms='all', script=None, ticks=600, goal_s=0.0):
        clock = Clock()
        fleet = FakeFleet(clock, self.starts, script, goal_s)
        out = Path(self.tmp.name) / f'm{len(script or {})}{rooms}'
        runner = MissionRunner(self.grid, rooms, list(self.starts), fleet, run_id='test-run', out_dir=out,
                               clock=clock)
        for _ in range(ticks):
            runner.tick()
            clock.t += 0.5
            if runner.finished:
                break
        return runner, fleet, out

    def test_three_drones_search_every_room_with_evidence(self):
        runner, fleet, out = self.run_mission()
        self.assertTrue(runner.finished)
        summary = runner.summary()
        self.assertEqual({t['status'] for t in summary['tasks']}, {'completed'})
        self.assertEqual(len(summary['tasks']), 4)
        for task in summary['tasks']:
            self.assertEqual(task['views_done'], task['views'])
            self.assertGreater(task['coverage'], 0.4)
        used = {g[0] for g in fleet.goals}
        self.assertGreater(len(used), 1)  # work was spread over the fleet
        events = [e['event'] for e in runner.coordinator.scheduler.events]
        self.assertIn('evidence_recorded', events)
        record = json.loads((out / 'mission.json').read_text())
        self.assertTrue(record['finished'])
        self.assertIn('assignments', record['coordinator'])
        # Door legs are direct and viewpoints carry a heading.
        self.assertTrue(any(direct for _, _, _, direct in fleet.goals) or len(self.grid.regions) == 1)
        self.assertTrue(all(yaw is not None for _, _, yaw, direct in fleet.goals if not direct and yaw is not None))

    def test_a_stale_pose_rejection_is_retried(self):
        runner, fleet, _ = self.run_mission(rooms=['room 0'], script={u: ['REJECTED', 'REJECTED'] for u in self.starts})
        self.assertTrue(runner.finished)
        self.assertEqual(runner.summary()['tasks'][0]['status'], 'completed')
        self.assertEqual(runner.summary()['tasks'][0]['attempts'], 1)

    def test_a_long_search_still_completes(self):
        # Each goal takes 25 s: an attempt lasts minutes, longer than the lab's 20 s policy lease and the 10 s
        # route-fact age. The runner's lease and per-tick route refresh must keep the attempt valid.
        runner, _, _ = self.run_mission(rooms=['room 0'], goal_s=25.0, ticks=2000)
        self.assertTrue(runner.finished)
        self.assertGreater(runner.now(), 60)
        self.assertEqual(runner.summary()['tasks'][0]['status'], 'completed')

    def test_a_failing_drone_hands_the_room_to_another(self):
        room = rm.Rooms(self.grid).all()[0]
        first = {u: ['ABORTED'] * 5 for u in self.starts}  # whoever goes first fails its first leg twice
        runner, fleet, _ = self.run_mission(rooms=[room], script=first)
        task = runner.summary()['tasks'][0]
        self.assertEqual(task['attempts'], 2)
        attempts = [e for e in runner.coordinator.scheduler.events if e['event'] == 'allocation_decision']
        self.assertGreaterEqual(len(attempts), 2)
        self.assertNotEqual(attempts[0].get('uav'), attempts[1].get('uav'))

    def test_an_unreachable_viewpoint_is_skipped_not_the_room(self):
        # Gazebo deploy 2026-11-24: 3D-VFH could not reach viewpoints next to furniture, and each one failed
        # its whole room attempt; in 8 minutes no room was finished.
        room = rm.Rooms(self.grid).all()[0]
        clock = Clock()

        class OneBadView(FakeFleet):
            bad = None

            def send_goal(self, uav, xyz, yaw=None, direct=False, max_speed=0.0):
                super().send_goal(uav, xyz, yaw, direct, max_speed)
                if yaw is not None and (self.bad is None or self.bad == tuple(xyz)):
                    self.bad = tuple(xyz)
                    self.pending[uav] = 'ABORTED'
                    self.xyz[uav] = self.xyz[uav]
        fleet = OneBadView(clock, self.starts)
        runner = MissionRunner(self.grid, [room], list(self.starts), fleet, run_id='skip', out_dir=None, clock=clock)
        for _ in range(600):
            runner.tick()
            clock.t += 0.5
            if runner.finished:
                break
        self.assertTrue(any('unreachable; skipped' in n['note'] for n in runner.notes))
        self.assertFalse(any('viewpoint leg' in n['note'] and 'failed' in n['note'] for n in runner.notes))
        # The views left undone keep it from completing: the stop is confirmed and the room retried, not left
        # "running" with nobody on it.
        self.assertTrue(any('not accepted as complete' in n['note'] for n in runner.notes))
        self.assertGreaterEqual(runner.summary()['tasks'][0]['attempts'], 2)
        self.assertTrue(runner.finished)

    def test_a_leg_that_never_ends_is_cancelled_after_its_time_limit(self):
        room = rm.Rooms(self.grid).all()[0]
        clock = Clock()

        class Stuck(FakeFleet):
            cancelled = []

            def send_goal(self, uav, xyz, yaw=None, direct=False, max_speed=0.0):
                super().send_goal(uav, xyz, yaw, direct, max_speed)
                if len(self.goals) == 1:
                    self.ready[uav] = float('inf')     # the first goal oscillates for ever

            def cancel(self, uav):
                self.cancelled.append(uav)
                self.pending.pop(uav, None)
        fleet = Stuck(clock, self.starts)
        runner = MissionRunner(self.grid, [room], list(self.starts), fleet, run_id='stuck', out_dir=None, clock=clock)
        for _ in range(3000):
            runner.tick()
            clock.t += 0.5
            if runner.finished:
                break
        self.assertTrue(fleet.cancelled)
        self.assertTrue(any('over its' in n['note'] and 'limit; cancelled' in n['note'] for n in runner.notes))
        self.assertTrue(runner.finished)


if __name__ == '__main__':
    unittest.main()


class CrashInADoorwayTest(unittest.TestCase):
    def test_a_crash_outside_every_room_is_put_in_the_nearest_room(self):
        # Gazebo run 223704-95c4: a doorway crash had no room and stopped the mission runner
        from types import SimpleNamespace
        regions = {1: {'bounds': ((0.0, 0.0), (2.0, 3.0))}, 2: {'bounds': ((2.1, 0.0), (5.0, 3.0))}}
        grid = SimpleNamespace(regions=regions,
                               region_at=lambda xy: next((r for r, i in regions.items()
                                                          if all(i['bounds'][0][k] <= xy[k] < i['bounds'][1][k]
                                                                 for k in (0, 1))), None))
        runner = SimpleNamespace(grid=grid)
        self.assertEqual(MissionRunner._region_near(runner, (1.0, 1.0)), 1)
        self.assertEqual(MissionRunner._region_near(runner, (2.08, 1.0)), 2)      # in the door gap
        self.assertEqual(MissionRunner._region_near(runner, (-0.3, 1.0)), 1)
