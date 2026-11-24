"""Room-search mission core on a small generated world (no ROS)."""
from dataclasses import asdict
import math
import tempfile
from pathlib import Path
import unittest

import numpy as np
from scipy.spatial.transform import Rotation

import generate_world as gw
import room_mission as rm
from coordination_kernel import MapRef, MotionLimits
from mission_models import AltitudeBand, ExecutionState, HealthStatus, Point3, PoseEstimate, Provenance, Stamp, UAV
from task_assignment import LAB_ROUTINES, TaskScheduler

CLOCK = 'simulation:test-room-mission'


def four_room_world(path: Path) -> Path:
    settings = gw.Settings(width=9, depth=7, min_room=3, max_room=6, split_chance=.25, corridor_chance=0,
                           detail='basic')
    rooms, kinds, walls, doors, furniture, targets, spawns, decor, _ = gw.generate(4, settings, False)
    tree = gw.build_sdf(rooms, kinds, walls, doors, furniture, targets, spawns, decor, settings, 'generated_world')
    with path.open('w', encoding='utf-8') as stream:
        stream.write("<?xml version='1.0' encoding='UTF-8'?>\n")
        options = ' '.join(f'{k}={v}' for k, v in asdict(settings).items())
        stream.write(f'<!-- generate_world.py v{gw.GENERATOR_VERSION}: seed=4 {options} -->\n')
        tree.write(stream, encoding='unicode')
    return path


class ImportEnvironmentTests(unittest.TestCase):
    def test_importing_the_mission_keeps_the_callers_ros_domain(self):
        # 2026-11-22 VM: Fan's target_mapping import set ROS_DOMAIN_ID=73, so the mission node joined the wrong
        # ROS domain and never received a drone pose. room_mission must restore the caller's values.
        import importlib.util
        import os
        import subprocess
        import sys
        if importlib.util.find_spec('rclpy') is None or type(sys.modules.get('rclpy')).__name__ == 'Mod':
            self.skipTest('needs a real ROS 2 environment (Fan\'s target_mapping imports rclpy)')
        env = {**os.environ, 'ROS_DOMAIN_ID': '0', 'GZ_PARTITION': 'mission_test'}
        code = ("import sys; sys.path.insert(0, '.'); import room_mission, os; "
                "print(os.environ['ROS_DOMAIN_ID'], os.environ['GZ_PARTITION'])")
        out = subprocess.run([sys.executable, '-c', code], env=env, capture_output=True, text=True,
                             cwd=Path(__file__).parent)
        self.assertEqual(out.stdout.strip().splitlines()[-1], '0 mission_test', out.stderr[-500:])


class RoomMissionTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.TemporaryDirectory()
        cls.grid = rm.load_world(four_room_world(Path(cls.tmp.name) / 'w.sdf'))
        cls.rooms = rm.Rooms(cls.grid)

    @classmethod
    def tearDownClass(cls):
        cls.tmp.cleanup()

    def test_rooms_resolve_by_type_number_id_coordinates_and_all(self):
        all_rooms = self.rooms.all()
        self.assertEqual(len(all_rooms), 4)
        kind = str(self.grid.regions[all_rooms[0]]['type'])
        self.assertIn(all_rooms[0], self.rooms.resolve(kind))
        self.assertEqual(self.rooms.resolve(f'room {all_rooms[1]}'), [all_rooms[1]])
        self.assertEqual(self.rooms.resolve(all_rooms[2]), [all_rooms[2]])
        (x0, y0), (x1, y1) = self.grid.regions[all_rooms[3]]['bounds']
        self.assertEqual(self.rooms.resolve(((x0 + x1) / 2, (y0 + y1) / 2)), [all_rooms[3]])
        self.assertEqual(self.rooms.resolve('all'), all_rooms)
        for rid in all_rooms:  # every label resolves back to its own room
            self.assertEqual(self.rooms.resolve(self.rooms.label(rid)), [rid])
        with self.assertRaises(ValueError):
            self.rooms.resolve('ballroom')

    def test_route_passes_doors_with_an_approach_then_a_direct_leg(self):
        start = self.grid.spawn
        here = self.grid.region_at(start[:2])
        far = max(self.rooms.all(), key=lambda r: len(rm.plan_route(self.grid, start, r).rooms))
        route = rm.plan_route(self.grid, start, far)
        self.assertEqual(route.rooms[0], here)
        self.assertEqual(route.rooms[-1], far)
        self.assertEqual(len(route.waypoints), 2 * (len(route.rooms) - 1))
        for approach, door in zip(route.waypoints[::2], route.waypoints[1::2]):
            self.assertEqual((approach.kind, approach.direct, door.kind, door.direct), ('approach', False, 'door', True))
            self.assertEqual(approach.door, door.door)
            self.assertAlmostEqual(math.dist(approach.xyz[:2], door.xyz[:2]), 2 * rm.DOOR_STANDOFF_M)
            self.assertAlmostEqual(approach.xyz[2], rm.SEARCH_ALTITUDE_M)
        # Consecutive door legs land in the next room of the route.
        for door, nxt in zip(route.waypoints[1::2], route.rooms[1:]):
            self.assertEqual(self.grid.region_at(np.asarray(door.xyz[:2])), nxt)
        self.assertEqual(rm.plan_route(self.grid, start, here).waypoints, ())

    def test_viewpoints_cover_the_room_and_coverage_tracker_agrees(self):
        room = self.grid.region_at(self.grid.spawn[:2])
        views = rm.plan_viewpoints(self.grid, room, self.grid.spawn[:2])
        self.assertTrue(views)
        self.assertTrue(all(v.id.startswith(f'room{room}-v') for v in views))
        self.assertTrue(all(abs(v.xyz[2] - rm.SEARCH_ALTITUDE_M) < 1e-9 for v in views))
        coverage = rm.RoomCoverage(self.grid, room)
        for n, view in enumerate(views, start=1):
            q = Rotation.from_euler('z', view.yaw).as_quat()
            coverage.update(view.xyz, q, n * 1_000_000_000, view.id)
        self.assertEqual(coverage.views_done, {v.id for v in views})
        coverable = rm.Planner(self.grid.for_region(room)).masks.any(0)
        reachable = coverable.sum() / max(1, len(coverable))
        self.assertGreaterEqual(coverage.fraction, rm.TARGET_COVERAGE * reachable - 1e-9)

    def test_tasks_and_routes_are_accepted_by_the_scheduler(self):
        map_ref = MapRef('test-map', 1, 'map')
        scheduler = TaskScheduler('test-room-mission', map_ref, LAB_ROUTINES,
                                  MotionLimits(0.6, AltitudeBand(0.5, 2.0, 'map'), 0.4), 'room-mission-router',
                                  {})
        at = Stamp(1.0, CLOCK)
        rid = self.rooms.all()[-1]
        views = rm.plan_viewpoints(self.grid, rid)
        task = rm.make_search_task('search-a', rid, self.rooms.label(rid), views, at)
        self.assertEqual(scheduler.add_task(task, 1.0), 'created')
        pose = PoseEstimate(Point3(*map(float, self.grid.spawn)), (0.0, 0.0, 0.0, 1.0), 'map',
                            Provenance('slam', at, 1))
        uav = UAV('drone1', LAB_ROUTINES[task.kind].capabilities, HealthStatus.OPERATIONAL, ExecutionState.IDLE,
                  Provenance('fleet', at, 1), pose_estimate=pose)
        route = rm.plan_route(self.grid, self.grid.spawn, rid)
        attempts = scheduler.schedule([uav], [rm.route_result('search-a', 'drone1', route, map_ref, at)], (), 1.0)
        self.assertEqual(attempts, ['search-a/attempt-1'])

    def test_clear_line_inside_a_room_only(self):
        start = self.grid.spawn
        room = self.grid.region_at(start[:2])
        views = rm.plan_viewpoints(self.grid, room)
        lifted = (start[0], start[1], rm.SEARCH_ALTITUDE_M)
        self.assertTrue(any(rm.clear_line(self.grid, lifted, v.xyz) for v in views))
        other = next(r for r in self.rooms.all() if r != room)
        far = rm.plan_viewpoints(self.grid, other)[0]
        self.assertFalse(rm.clear_line(self.grid, lifted, far.xyz))  # crosses a wall

    def test_door_locks(self):
        locks = rm.DoorLocks()
        key = (0, 1, 1.0, 2.0)
        self.assertTrue(locks.acquire(key, 'drone1'))
        self.assertFalse(locks.acquire(key, 'drone2'))
        self.assertTrue(locks.acquire(key, 'drone1'))
        locks.release('drone1')
        self.assertTrue(locks.acquire(key, 'drone2'))



class HangingObjectTests(unittest.TestCase):
    """Gazebo deploy 2026-11-24: a straight leg under a ceiling lamp (bottom 1.55 m) struck it."""

    def grid(self):
        import numpy as np
        from types import SimpleNamespace
        boxes = np.array([[[-0.2, -0.2, 1.55], [0.2, 0.2, 2.5]],      # lamp
                          [[3.0, -2.0, 0.0], [3.1, 2.0, 2.5]],        # wall
                          [[-1.5, 1.0, 0.0], [-0.5, 1.6, 0.75]],      # table
                          [[-3.0, -2.0, 1.01], [-2.95, -1.0, 1.9]]])  # mirror on a wall
        return SimpleNamespace(region_at=lambda xy: 0, for_region=lambda r: SimpleNamespace(boxes=boxes))

    def test_a_line_under_or_beside_a_lamp_is_found(self):
        g = self.grid()
        self.assertEqual(rm.hanging_near(g, (-2, 0, 1.15), (2, 0, 1.15)), 1.55)      # right under it
        self.assertEqual(rm.hanging_near(g, (-2, 0.6, 1.15), (2, 0.6, 1.15)), 1.55)  # 0.4 m beside
        self.assertIsNone(rm.hanging_near(g, (-2, 0.9, 1.15), (2, 0.9, 1.15)))       # 0.7 m away
        self.assertIsNone(rm.hanging_near(g, (-2, 0, 0.9), (2, 0, 0.9)))             # low enough
        self.assertIsNone(rm.hanging_near(g, (-2, 1.3, 1.15), (2, 1.3, 1.15)))       # tables and walls
        self.assertIsNone(rm.hanging_near(g, (-2.9, -2.5, 1.15), (-2.9, -0.5, 1.15)))  # a mirror

    def test_a_leg_passing_a_lamp_flies_under_it_with_margin(self):
        g = self.grid()
        z = rm.under_hanging_altitude(g, (-2, 0, 1.15), (2, 0, 1.15), 1.15)
        self.assertAlmostEqual(z, 1.55 - rm.ROTOR_TOP_M - rm.OVERHEAD_MARGIN_M)
        self.assertEqual(rm.under_hanging_altitude(g, (-2, 2, 1.15), (2, 2, 1.15), 1.15), 1.15)


if __name__ == '__main__':
    unittest.main()
