"""Mission Control's live feed: target placement from detector boxes, and the world layers."""
import math
from pathlib import Path
import unittest

import numpy as np

from target_map import BASE_LINK_HEIGHT_M, TargetMap

CAMERA = {'K': [554.26, 0, 320, 0, 554.26, 240, 0, 0, 1], 'mount_xyz_rpy': [0.2, 0, -0.02, 0, 0.35, 0],
          'resolution': {'width': 640, 'height': 480}}


def pixel_of(point, pose, height=0.0):
    """Project a point (on the floor or `height` above it) into the drone camera (the inverse of floor_point)."""
    x, y, z, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    cam = np.array([x, y, z + BASE_LINK_HEIGHT_M]) + np.array([c * 0.2, s * 0.2, -0.02])
    d = np.array([point[0], point[1], height]) - cam
    d = np.array([c * d[0] + s * d[1], -s * d[0] + c * d[1], d[2]])           # into the body frame
    p = 0.35
    d = np.array([math.cos(p) * d[0] - math.sin(p) * d[2], d[1], math.sin(p) * d[0] + math.cos(p) * d[2]])
    return 320 - 554.26 * d[1] / d[0], 240 - 554.26 * d[2] / d[0]


class TargetPlacementTest(unittest.TestCase):
    def test_a_box_is_placed_where_the_target_stands(self):
        targets = TargetMap(CAMERA, [{'name': 'target_0', 'xy': [3.2, 1.1]}])
        pose = (0.5, 0.3, 1.15, 0.4)
        u, v = pixel_of((3.2, 1.1), pose)
        point = targets.floor_point(pose, u, v, 640, 480)
        self.assertLess(math.dist(point, (3.2, 1.1)), 0.02)
        self.assertIsNone(targets.floor_point(pose, 320, 0, 640, 480))     # above the horizon

    def test_three_sightings_from_two_viewpoints_confirm_one_target_matching_the_true_one(self):
        targets = TargetMap(CAMERA, [{'name': 'target_0', 'xy': [3.2, 1.1]}, {'name': 'target_1', 'xy': [-4, 2]}])
        for t, pose in ((9.0, (0.5, 0.3, 1.15, 0.4)), (10.0, (0.5, 0.3, 1.15, 0.4)), (11.0, (0.6, 1.6, 1.12, -0.2))):
            u, v = pixel_of((3.25, 1.05), pose)
            _, top = pixel_of((3.25, 1.05), pose, height=0.43)
            targets.add('drone1', t, pose, {'x1': u - 10, 'x2': u + 10, 'y1': top, 'y2': v, 'confidence': 0.8},
                        640, 480)
            if t == 10.0:
                self.assertEqual(targets.summary()['found_count'], 0)      # one viewpoint so far
        summary = targets.summary()
        self.assertEqual((summary['found_count'], summary['matched_count'], summary['total']), (1, 1, 2))
        self.assertEqual(summary['found'][0]['matches'], 'target_0')
        self.assertEqual(summary['found'][0]['confirmed_t'], 11.0)

    def test_sightings_through_a_mapped_wall_too_far_or_weak_or_from_the_floor_never_confirm(self):
        from target_map import OCTOMAP_STEP_M
        targets = TargetMap(CAMERA, [])
        wall = [(int(round(1.5 / OCTOMAP_STEP_M)), j, k) for j in range(-40, 40) for k in (10, 20, 30)]   # x = 1.5 m
        targets.set_occupancy(wall)
        poses = [(0.0, 0.0, 1.15, 0.0), (0.0, 1.2, 1.15, 0.0), (0.0, -1.2, 1.15, 0.0)]
        def look(at, pose, conf=0.9, tall=0.43):
            u, v = pixel_of(at, pose)
            _, top = pixel_of(at, pose, height=tall)
            return targets.add('drone1', 1.0, pose, {'x1': u - 5, 'x2': u + 5, 'y1': top, 'y2': v, 'confidence': conf}, 640, 480)
        self.assertIsNone(look((2.5, 0.0), poses[0]))                           # behind the wall
        targets.set_occupancy([])
        self.assertIsNone(look((8.0, 0.0), poses[0]))                           # 8 m away
        self.assertIsNone(look((2.5, 0.0), (0.0, 0.0, 0.2, 0.0)))               # a drone on the floor
        for pose in poses:
            look((2.5, 0.0), pose, conf=0.4)                                     # weak boxes only
        for pose in poses:
            look((3.5, 0.0), pose, tall=1.2)                                     # something 1.2 m tall: not the figure
        self.assertEqual(targets.summary()['found_count'], 0)
        for pose in poses:
            look((3.5, 0.0), pose)                                               # the figure, from three places
        self.assertEqual(targets.summary()['found_count'], 1)

    def test_one_sighting_is_only_a_candidate(self):
        targets = TargetMap(CAMERA, [])
        pose = (0.0, 0.0, 1.15, 0.0)
        u, v = pixel_of((2.5, 0.0), pose)
        _, top = pixel_of((2.5, 0.0), pose, height=0.43)
        targets.add('drone2', 5.0, pose, {'x1': u - 5, 'x2': u + 5, 'y1': top, 'y2': v}, 640, 480)
        self.assertEqual((targets.summary()['found_count'], targets.summary()['candidates']), (0, 1))


@unittest.skipUnless(Path('world.sdf').is_file(), 'needs a generated world.sdf')
class WorldLayersTest(unittest.TestCase):
    def test_layers_describe_rooms_walls_grid_and_targets(self):
        from mission_live_feed import world_layers
        world = world_layers(Path('world.sdf'), 3)
        nx, ny = world['grid']['shape']
        self.assertEqual(len(world['grid']['room']), nx * ny)
        self.assertGreater(len(world['regions']), 2)
        self.assertTrue(all(len(b) == 6 for b in world['boxes']))
        self.assertGreaterEqual(len(world['targets']), 1)
        self.assertTrue(all(r['label'] for r in world['regions']))


if __name__ == '__main__':
    unittest.main()
