"""Generated-world adapter contract and planner smoke test."""
import unittest

import generate_world as gw
from mission_planner.generated_region_map import FRAME, GeneratedRegionMap
from target_mapping.geometry import BASE_R_OPTICAL
from mission_planner.viewpoint_planner import Planner


class GeneratedRegionMapTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.settings = gw.Settings(width=9, depth=7, min_room=3, max_room=6,
                                   split_chance=.25, corridor_chance=0, detail='basic')
        cls.grid = GeneratedRegionMap(seed=4, settings=cls.settings)

    def test_four_room_layout_and_door_connectivity(self):
        self.assertEqual(len(self.grid.regions), 4)
        self.assertTrue(all(self.grid.regions[b]['connected'].count(a) == 1
                            for a, info in self.grid.regions.items() for b in info['connected']))
        self.assertTrue(all(door['width'] > 0 and len(door['xy']) == 2
                            for info in self.grid.regions.values() for door in info['doorways']))

    def test_generated_collision_grid_and_target_privacy(self):
        self.assertEqual(self.grid.map_source, 'generated_sdf')
        self.assertEqual(self.grid.frame_id, FRAME)
        self.assertGreater(self.grid.free.sum(), 0)
        self.assertEqual(self.grid.ids.shape, self.grid.occupied.shape)
        self.assertFalse(any(name.startswith('target_') for name in self.grid.geometry_names))
        self.assertEqual(self.grid.region_at(self.grid.spawn), self.grid.region)

    def test_camera_intrinsics_and_mount_match_drone_sdf(self):
        self.assertEqual(self.grid.cal['resolution'], {'width': 640, 'height': 480})
        self.assertAlmostEqual(self.grid.camera_rpy[1], .35)
        _, pitched = self.grid.camera_pose([0, 0, 1], [0, 0, 0, 1])
        self.assertFalse((pitched == BASE_R_OPTICAL).all())

    def test_existing_planner_runs_on_generated_geometry(self):
        planner = Planner(self.grid)
        decision, candidates = planner.decide(self.grid.spawn, 0)
        self.assertEqual(decision['map_source'], 'generated_sdf')
        self.assertEqual(decision['frame_id'], FRAME)
        self.assertGreater(len(candidates), 0)
        self.assertIn(decision['state'], {'SEARCHING', 'DEFERRED', 'BLOCKED'})
        if decision['selected']:
            self.assertEqual(self.grid.region_at(decision['selected']['xyz']), self.grid.region)

    def test_hover_against_a_wall_blocks_with_an_operator_reason(self):
        # 2026-11-22 VM run: the operator flew to 0.45 m from a wall (margin 0.48 m) and every view
        # was rejected as no_safe_direct_segment with no explanation. The decision must say why.
        from mission_planner.waypoint_geometry import Clearance
        planner, clearance = Planner(self.grid), Clearance(self.grid)
        (x0, y0), (x1, y1) = self.grid.regions[self.grid.region]['bounds']
        centre = [(x0 + x1) / 2, (y0 + y1) / 2, 1.0]
        near_wall = [(x0 + x1) / 2, y1 - .45, 1.0]
        decision, _ = planner.decide(near_wall, 0, clearance=clearance, enforce_budget=False)
        self.assertEqual(decision['state'], 'BLOCKED')
        self.assertIn('of a wall or obstacle', decision['blocked_reason'])
        decision, _ = planner.decide(centre, 0, clearance=clearance, enforce_budget=False)
        self.assertIsNone(decision['blocked_reason'])

    def test_room_view_keeps_world_geometry(self):
        other = next(rid for rid in self.grid.regions if rid != self.grid.region)
        view = self.grid.for_region(other)
        self.assertEqual(view.region, other)
        self.assertIs(view.boxes, self.grid.boxes)
        self.assertEqual(int(view.pilot.sum()), int((self.grid.ids == other).sum()))


if __name__ == '__main__':
    unittest.main()
