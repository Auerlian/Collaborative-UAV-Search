"""Mission Control's live feed: target placement from detector boxes, and the world layers."""
import math
from pathlib import Path
import unittest

import numpy as np

from target_map import attitude, BASE_LINK_HEIGHT_M, pose_between, TargetMap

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


def rotation(yaw, roll=0.0, pitch=0.0):
    cy, sy, cp, sp, cr, sr = (math.cos(yaw), math.sin(yaw), math.cos(pitch), math.sin(pitch), math.cos(roll),
                              math.sin(roll))
    return (np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]]) @ np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
            @ np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]]))


def pixel_of_tilted(point, pose, height=0.0):
    """pixel_of for a pose (x, y, z, yaw, roll, pitch): a drone tilted as it speeds up, slows down or turns."""
    x, y, z, yaw, roll, pitch = pose
    rot = rotation(yaw, roll, pitch)
    cam = np.array([x, y, z + BASE_LINK_HEIGHT_M]) + rot @ np.array([0.2, 0, -0.02])
    d = rot.T @ (np.array([point[0], point[1], height]) - cam)               # into the body frame
    p = 0.35
    d = np.array([math.cos(p) * d[0] - math.sin(p) * d[2], d[1], math.sin(p) * d[0] + math.cos(p) * d[2]])
    return 320 - 554.26 * d[1] / d[0], 240 - 554.26 * d[2] / d[0]


class TiltAndTimingTest(unittest.TestCase):
    def test_a_tilted_drone_places_the_box_where_the_target_stands(self):
        targets = TargetMap(CAMERA, [])
        for roll, pitch in ((0.0, math.radians(5)), (0.0, math.radians(-5)), (math.radians(4), math.radians(3))):
            pose = (0.5, 0.3, 1.15, 0.4, roll, pitch)
            u, v = pixel_of_tilted((5.0, 2.2), pose)
            self.assertLess(math.dist(targets.floor_point(pose, u, v, 640, 480), (5.0, 2.2)), 0.02)
            level = targets.floor_point(pose[:4], u, v, 640, 480)
            self.assertTrue(level is None or math.dist(level, (5.0, 2.2)) > 0.5,
                            f'taken as level it is metres off: {level}')

    def test_attitude_from_a_quaternion(self):
        yaw, roll, pitch = 0.7, 0.05, -0.08
        cy, sy, cp, sp, cr, sr = (math.cos(yaw / 2), math.sin(yaw / 2), math.cos(pitch / 2), math.sin(pitch / 2),
                                  math.cos(roll / 2), math.sin(roll / 2))
        q = (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy,
             cr * cp * cy + sr * sp * sy)
        for got, want in zip(attitude(q), (yaw, roll, pitch)):
            self.assertAlmostEqual(got, want, places=9)

    def test_an_image_gets_the_pose_at_its_own_time_or_none(self):
        hist = [(10.0, 0.0, 0.0, 1.15, 3.1, 0.0, 0.0), (10.1, 0.15, 0.0, 1.15, -3.1, 0.0, 0.02)]
        pose = pose_between(hist, 10.05)
        self.assertAlmostEqual(pose[0], 0.075)
        self.assertAlmostEqual(abs(pose[3]), math.pi, places=6, msg='yaw the short way round, not through 0')
        self.assertAlmostEqual(pose[5], 0.01)
        self.assertEqual(pose_between(hist, 10.25)[:3], (0.15, 0.0, 1.15), 'just after the last pose: that one')
        self.assertEqual(pose_between(hist, 10.9)[:3], (0.15, 0.0, 1.15), 'SLAM lagging the camera: the nearest in 1 s')
        self.assertIsNone(pose_between(hist, 11.2), 'over 1 s from any pose')
        self.assertIsNone(pose_between([], 10.0))
        gap = [(10.0, 0.0, 0.0, 1.15, 0.0), (11.0, 1.0, 0.0, 1.15, 0.0)]
        self.assertEqual(pose_between(gap, 10.3)[:3], (0.0, 0.0, 1.15), 'no pose 0.2 s either side: not interpolated')


def sight(targets, t, pose, xy=(5.0, 2.2), seen_at=None, drone='drone1', conf=0.9):
    """One box of a target standing at xy, as the camera at pose sees it (placed from seen_at if given)."""
    u, v = pixel_of_tilted(xy, pose)
    _, top = pixel_of_tilted(xy, pose, height=0.43)
    return targets.add(drone, t, seen_at or pose, {'x1': u - 8, 'x2': u + 8, 'y1': top, 'y2': v, 'confidence': conf},
                       640, 480)


class CloseConfirmationTest(unittest.TestCase):
    def test_far_sightings_make_a_candidate_and_close_ones_confirm_it(self):
        targets = TargetMap(CAMERA, [])
        for t, x in enumerate((-0.5, -0.4, 0.6, 0.7)):              # 5-6 m away, two viewpoints
            sight(targets, t, (x, 2.0, 1.15, 0.05, 0.0, 0.0))
        self.assertEqual(targets.summary()['found_count'], 0, 'far sightings alone never confirm')
        self.assertEqual(len(targets.candidates()), 1, 'but they are a candidate to verify')
        for t, xy in ((10, (2.4, 2.0)), (11, (2.4, 2.0)), (12, (2.6, 3.6))):  # verified from 1.8-3.2 m
            sight(targets, t, (*xy, 1.15, math.atan2(2.2 - xy[1], 5.0 - xy[0]), 0.0, 0.0))
        found = targets.summary()['found']
        self.assertEqual(len(found), 1)
        self.assertLess(math.dist(found[0]['xy'], (5.0, 2.2)), 0.05)

    def test_a_far_sighting_placed_off_by_tilt_barely_moves_the_target(self):
        targets = TargetMap(CAMERA, [])
        for t, xy in ((1, (2.4, 2.0)), (2, (2.4, 2.0)), (3, (2.6, 3.6))):
            sight(targets, t, (*xy, 1.15, math.atan2(2.2 - xy[1], 5.0 - xy[0]), 0.0, 0.0))
        tilted = (-1.0, 2.0, 1.15, 0.0, 0.0, math.radians(4))       # 6 m away, nose down, taken as level
        hit = sight(targets, 4, tilted, seen_at=tilted[:4])
        self.assertTrue(hit is None or hit['confirmed'], 'merged into the confirmed target or dropped')
        found = targets.summary()['found']
        self.assertEqual(len(found), 1, 'no second target')
        self.assertLess(math.dist(found[0]['xy'], (5.0, 2.2)), 0.1)


def bed_heights(xy):
    """A bed (top 0.6 m) from x 4.2 to 5.8 and y 1.4 to 3.0, in the drones' map: (top, underside) per point."""
    xy = np.asarray(xy, float).reshape(-1, 2)
    on = (xy[:, 0] >= 4.2) & (xy[:, 0] <= 5.8) & (xy[:, 1] >= 1.4) & (xy[:, 1] <= 3.0)
    return np.where(on, 0.6, 0.0), np.zeros(len(xy))


def shelf_heights(xy):
    """A tall bookshelf (no top: wall-like in the map) from x 4.6 to 5.0, y 1.4 to 3.0: (top, underside, solid)."""
    xy = np.asarray(xy, float).reshape(-1, 2)
    on = (xy[:, 0] >= 4.6) & (xy[:, 0] <= 5.0) & (xy[:, 1] >= 1.4) & (xy[:, 1] <= 3.0)
    return np.zeros(len(xy)), np.zeros(len(xy)), on


def table_heights(xy):
    """A dining table (top 1.0 m, its underside not mapped) from x 4.4 to 5.6, y 1.6 to 2.8: (top, underside)."""
    xy = np.asarray(xy, float).reshape(-1, 2)
    on = (xy[:, 0] >= 4.4) & (xy[:, 0] <= 5.6) & (xy[:, 1] >= 1.6) & (xy[:, 1] <= 2.8)
    return np.where(on, 1.0, 0.0), np.zeros(len(xy))


def OnFurnitureTest_targets():
    return TargetMap(CAMERA, [])


class UnderTableTest(unittest.TestCase):
    def test_a_target_under_a_table_is_placed_on_the_floor_under_it(self):
        # Seed 505, 6 Dec: the figure under a 1 m table was put on the table's near edge, 1.9 m short of it.
        for x in (2.6, 3.4):                                           # 1.6-2.4 m from it
            targets = TargetMap(CAMERA, [])
            pose = (x, 2.2, 1.15, 0.0, 0.0, 0.0)
            u, v = pixel_of_tilted((5.0, 2.2), pose)
            _, top = pixel_of_tilted((5.0, 2.2), pose, height=0.43)
            hit = targets.add('drone2', 1.0, pose, {'x1': u - 8, 'x2': u + 8, 'y1': top, 'y2': v, 'confidence': 0.9},
                              640, 480, heights=table_heights)
            self.assertIsNotNone(hit, list(targets.trace))
            self.assertLess(math.dist(hit['xy'], (5.0, 2.2)), 0.1)
            self.assertEqual(hit['base_m'], 0.0)

    def test_a_target_standing_on_the_table_is_still_placed_on_it(self):
        targets = TargetMap(CAMERA, [])
        pose = (1.4, 2.2, 1.15, 0.0, 0.0, 0.0)
        u, v = pixel_of_tilted((5.0, 2.2), pose, height=1.0)
        _, top = pixel_of_tilted((5.0, 2.2), pose, height=1.1)
        hit = targets.add('drone2', 1.0, pose, {'x1': u - 6, 'x2': u + 6, 'y1': top, 'y2': v, 'confidence': 0.9},
                          640, 480, heights=table_heights)
        if hit is not None:                                             # it may be refused as too high: never misplaced
            self.assertLess(math.dist(hit['xy'], (5.0, 2.2)), 0.15)
            self.assertEqual(hit['base_m'], 1.0)


class InShelfTest(unittest.TestCase):
    def shelf_box(self, targets, z, conf=0.9, height=1.15):
        pose = (2.0, 2.2, height, 0.0, 0.0, 0.0)                    # 2.6 m in front of the shelf, facing it
        u, v = pixel_of_tilted((4.55, 2.2), pose, height=z)
        _, top = pixel_of_tilted((4.55, 2.2), pose, height=z + 0.12)   # lying on a board: 12 cm shows
        return targets.add('drone3', 1.0, pose, {'x1': u - 10, 'x2': u + 10, 'y1': top, 'y2': v, 'confidence': conf},
                           640, 480, heights=shelf_heights)

    def test_a_target_on_a_shelf_board_is_placed_in_the_shelf(self):
        targets = TargetMap(CAMERA, [])
        hit = self.shelf_box(targets, 0.44)
        self.assertIsNotNone(hit, list(targets.trace))
        self.assertLess(math.dist(hit['xy'], (4.55, 2.2)), 0.15)
        self.assertAlmostEqual(hit['base_m'], 0.44, delta=0.05)
        old = TargetMap(CAMERA, [])                                     # without the shelf: past it, to the floor
        self.assertIsNone(old.add('drone3', 1.0, (2.0, 2.2, 1.15, 0.0, 0.0, 0.0),
                                  {'x1': 300, 'x2': 320, 'y1': 0, 'y2': 1, 'confidence': 0.9}, 640, 480))

    def test_a_box_high_up_the_same_face_is_not_a_target(self):
        targets = TargetMap(CAMERA, [])                                 # a drone flying higher sees it below level
        self.assertIsNone(self.shelf_box(targets, 1.2, height=1.6))
        self.assertEqual(targets.trace[-1]['decision'], 'too high on a wall for a target')


def jamb_heights(xy):
    """A wall's edge 0.1 m thick at x 4.6-4.7 (a door's jamb, no top), open floor past it: (top, underside, solid)."""
    xy = np.asarray(xy, float).reshape(-1, 2)
    on = (xy[:, 0] >= 4.6) & (xy[:, 0] <= 4.7)
    return np.zeros(len(xy)), np.zeros(len(xy)), on


class ThroughDoorwayTest(unittest.TestCase):
    """Seed 111, 7 Dec: a figure 3.75 m away, seen through a doorway, was put on the jamb 1.2 m away and confirmed as a
    second target."""
    def seen(self, targets, top_z):
        pose = (2.0, 2.2, 1.15, 0.0, 0.0, 0.0)
        u, v = pixel_of_tilted((6.2, 2.2), pose, height=0.0)                  # standing on the floor 4.2 m away
        _, top = pixel_of_tilted((6.2, 2.2), pose, height=top_z)
        return targets.add('drone3', 1.0, pose, {'x1': u - 10, 'x2': u + 10, 'y1': top, 'y2': v, 'confidence': 0.94},
                           640, 480, heights=jamb_heights)

    def test_a_whole_figure_seen_past_a_jamb_stands_on_the_floor_beyond_it(self):
        targets = TargetMap(CAMERA, [])
        hit = self.seen(targets, 0.43)
        self.assertIsNotNone(hit, list(targets.trace))
        self.assertLess(math.dist(hit['xy'], (6.2, 2.2)), 0.3)
        self.assertEqual(hit['base_m'], 0.0)

    def test_a_sliver_at_the_same_face_still_counts_as_in_it(self):
        targets = TargetMap(CAMERA, [])                                    # too small to be a whole figure beyond
        self.seen(targets, 0.03)
        self.assertLess(targets.trace[-1]['xy'][0], 4.8, list(targets.trace))


class OnFurnitureTest(unittest.TestCase):
    def poke(self, targets, t, heights):
        """A figure on the bed at (5.0, 2.2) showing its top 0.1 m above the mattress."""
        pose = (1.5, 2.2, 1.15, 0.0, 0.0, 0.0)
        u, v = pixel_of_tilted((5.0, 2.2), pose, height=0.6)
        _, top = pixel_of_tilted((5.0, 2.2), pose, height=0.7)
        return targets.add('drone1', t, pose, {'x1': u - 6, 'x2': u + 6, 'y1': top, 'y2': v, 'confidence': 0.9},
                           640, 480, heights=heights)

    def test_a_target_poking_out_of_a_bed_is_placed_on_it(self):
        targets = TargetMap(CAMERA, [])
        hit = self.poke(targets, 1.0, bed_heights)
        self.assertIsNotNone(hit, list(targets.trace))
        self.assertLess(math.dist(hit['xy'], (5.0, 2.2)), 0.1)
        self.assertEqual(hit['base_m'], 0.6)

    def test_a_target_in_a_bath_mapped_a_little_higher_than_its_rim_is_placed_in_it(self):
        # Seed 505, 6 Dec: the map's top over a bath is its highest cell around, above the rim the ray meets. A rule
        # for rays running under tables (5 cm) put the figure on the floor beyond, and 8 frames at 0.9 were rejected.
        def bath_heights(xy):
            xy = np.asarray(xy, float).reshape(-1, 2)
            on = (xy[:, 0] >= 4.6) & (xy[:, 0] <= 5.4) & (xy[:, 1] >= 1.4) & (xy[:, 1] <= 3.0)
            return np.where(on, 0.72, 0.0), np.zeros(len(xy))           # the figure's visible bottom at 0.6 m
        hit = self.poke(OnFurnitureTest_targets(), 1.0, bath_heights)
        self.assertIsNotNone(hit)
        self.assertLess(math.dist(hit['xy'], (5.0, 2.2)), 0.5)
        self.assertGreater(hit['base_m'], 0.5)

    def test_without_the_map_s_heights_it_was_put_behind_the_bed_and_rejected(self):
        targets = TargetMap(CAMERA, [])
        self.assertIsNone(self.poke(targets, 1.0, None))
        self.assertIn(targets.trace[-1]['decision'], ('wrong size for its range', 'too far'))
        self.assertGreater(targets.trace[-1]['range_m'], 4.5, 'projected to the floor beyond the bed')

    def test_lines_of_sight_pass_over_a_bed_but_not_through_a_wall(self):
        from target_map import OCTOMAP_STEP_M as S
        targets = TargetMap(CAMERA, [])
        bed = [(int(round(3.0 / S)), int(round(y / S)), int(round(z / S))) for y in np.arange(1.0, 3.4, 0.05)
               for z in (0.3, 0.5)]
        targets.set_occupancy(bed)
        self.assertTrue(targets.line_of_sight((1.0, 2.2, 1.3), (5.0, 2.2)), 'over a 0.6 m bed to the floor beyond')
        self.assertFalse(targets.line_of_sight((1.0, 2.2), (5.0, 2.2)), 'no camera height: any mapped column blocks')
        wall = [(i, j, int(round(z / S))) for i, j, _ in bed for z in np.arange(0.3, 2.0, 0.2)]
        targets.set_occupancy(wall)
        self.assertFalse(targets.line_of_sight((1.0, 2.2, 1.3), (5.0, 2.2)))


class OneVerifyTest(unittest.TestCase):
    """The mission's rule (verify_confirms): seen from anywhere makes a candidate; one close verify look confirms."""

    def test_far_and_search_sightings_never_confirm_one_close_verify_does(self):
        targets = TargetMap(CAMERA, [], verify_confirms=True)
        for t, x in enumerate((-0.6, 0.6)):                           # 5-6 m away, in transit
            sight(targets, t, (x, 2.0, 1.15, 0.05, 0.0, 0.0))
        for t, xy in ((5, (2.4, 2.0)), (6, (2.6, 3.6)), (7, (2.4, 1.0))):   # close, from three search views
            sight(targets, t, (*xy, 1.15, math.atan2(2.2 - xy[1], 5.0 - xy[0]), 0.0, 0.0))
        self.assertEqual(targets.summary()['found_count'], 0, 'only a verify look confirms')
        self.assertEqual(len(targets.candidates()), 1)
        verify = (2.6, 2.2, 1.15, 0.0, 0.0, 0.0)                    # one place, 2.4 m from it, facing it
        hit = targets.add('drone2', 10.0, verify, self.box(verify, conf=0.78), 640, 480, verifying=True)
        self.assertFalse(hit['confirmed'], 'one frame at 0.78 is not enough')
        hit = targets.add('drone2', 10.4, verify, self.box(verify, conf=0.78), 640, 480, verifying=True)
        self.assertTrue(hit['confirmed'], 'two frames at 0.78 are')
        self.assertEqual(hit['found_by'], 'drone2')
        self.assertLess(math.dist(hit['xy'], (5.0, 2.2)), 0.1)

    def test_one_clear_frame_at_the_verify_point_confirms(self):
        targets = TargetMap(CAMERA, [], verify_confirms=True)
        sight(targets, 0, (-0.6, 2.0, 1.15, 0.05, 0.0, 0.0))                 # a candidate from 5.6 m
        verify = (2.6, 2.2, 1.15, 0.0, 0.0, 0.0)
        hit = targets.add('drone3', 10.0, verify, self.box(verify, conf=0.88), 640, 480, verifying=True)
        self.assertTrue(hit['confirmed'], 'one frame at 0.88, close and facing it (5 Dec: the look got one frame)')

    def test_a_lookalike_scoring_like_run_e224b7_does_not_confirm(self):
        targets = TargetMap(CAMERA, [], verify_confirms=True)
        verify = (2.6, 2.2, 1.15, 0.0, 0.0, 0.0)
        for t, conf in enumerate((0.64, 0.71, 0.45)):              # its three verify frames (mean 0.60)
            hit = targets.add('drone1', 10 + t, verify, self.box(verify, conf=conf), 640, 480, verifying=True)
        self.assertFalse(hit['confirmed'])

    def test_a_look_at_one_candidate_does_not_count_for_another(self):
        targets = TargetMap(CAMERA, [], verify_confirms=True)
        sight(targets, 0, (-0.6, 2.0, 1.15, 0.05, 0.0, 0.0))                 # candidate 1 at (5, 2.2)
        verify = (2.6, 2.2, 1.15, 0.0, 0.0, 0.0)
        for t in range(3):
            hit = targets.add('drone1', 10 + t, verify, self.box(verify, conf=0.9), 640, 480, verifying=99)
        self.assertFalse(hit['confirmed'], 'the look was for candidate 99')
        hit = targets.add('drone1', 20, verify, self.box(verify, conf=0.9), 640, 480, verifying=hit['id'])
        self.assertTrue(hit['confirmed'])

    def split_candidates(self, second=(5.0, 3.5)):
        """One figure at (5, 2.2) placed twice from afar: candidates there and at second (seed 808, 6 Dec)."""
        targets = TargetMap(CAMERA, [], verify_confirms=True)
        far = (-0.6, 2.0, 1.15, 0.05, 0.0, 0.0)
        sight(targets, 0, far, xy=second)
        sight(targets, 1, far)
        self.assertEqual(len(targets.targets), 2)
        looked = next(t for t in targets.targets if math.dist(t['xy'], second) < 0.3)
        return targets, looked

    def test_a_clear_look_at_one_of_two_candidates_for_one_figure_confirms_it(self):
        targets, looked = self.split_candidates()
        verify = (2.6, 2.2, 1.15, 0.0, 0.0, 0.0)
        for t in range(2):
            hit = targets.add('drone1', 10 + t, verify, self.box(verify, conf=0.9), 640, 480, verifying=looked['id'])
        self.assertTrue(hit['confirmed'], 'its clear frames landed nearer the other candidate (seed 808: written off)')
        self.assertEqual(hit['id'], looked['id'], 'the look ends: the candidate it was for is confirmed')
        self.assertEqual(len(targets.targets), 1, 'one figure, one target')
        self.assertLess(math.dist(hit['xy'], (5.0, 2.2)), 0.3, 'placed by the close frames')

    def test_a_weak_frame_or_a_candidate_too_far_away_is_not_the_one_looked_at(self):
        targets, looked = self.split_candidates()
        verify = (2.6, 2.2, 1.15, 0.0, 0.0, 0.0)
        for t, conf in enumerate((0.64, 0.71)):                      # a lookalike's scores (run e224b7)
            hit = targets.add('drone1', 10 + t, verify, self.box(verify, conf=conf), 640, 480, verifying=looked['id'])
        self.assertEqual(len(targets.targets), 2)
        self.assertNotEqual(hit['id'], looked['id'])
        targets, looked = self.split_candidates(second=(5.0, 4.6))   # 2.4 m off: another figure
        hit = targets.add('drone1', 10, verify, self.box(verify, conf=0.9), 640, 480, verifying=looked['id'])
        self.assertEqual(len(targets.targets), 2)
        self.assertNotEqual(hit['id'], looked['id'])
        self.assertFalse(looked['confirmed'])

    def test_target_ids_are_never_reused(self):
        targets, looked = self.split_candidates()
        verify = (2.6, 2.2, 1.15, 0.0, 0.0, 0.0)
        targets.add('drone1', 10, verify, self.box(verify, conf=0.9), 640, 480, verifying=looked['id'])
        sight(targets, 20, (-0.6, 2.0, 1.15, 0.05, 0.0, 0.0), xy=(5.0, -1.5))     # a new candidate after the merge
        ids = [t['id'] for t in targets.targets]
        self.assertEqual(len(ids), len(set(ids)))
        self.assertEqual(max(ids), 3)

    def test_a_verify_look_from_too_far_or_weak_does_not_confirm(self):
        targets = TargetMap(CAMERA, [], verify_confirms=True)
        far = (0.0, 2.2, 1.15, 0.0, 0.0, 0.0)                        # 5 m: beyond CONFIRM_RANGE_M
        for t in range(4):
            targets.add('drone1', t, far, self.box(far), 640, 480, verifying=True)
        self.assertEqual(targets.summary()['found_count'], 0)
        near = (2.6, 2.2, 1.15, 0.0, 0.0, 0.0)
        for t in range(4):
            targets.add('drone1', 10 + t, near, self.box(near, conf=0.4), 640, 480, verifying=True)
        self.assertEqual(targets.summary()['found_count'], 0, 'mean confidence under TARGET_MIN_CONF')

    @staticmethod
    def box(pose, conf=0.9):
        u, v = pixel_of_tilted((5.0, 2.2), pose)
        _, top = pixel_of_tilted((5.0, 2.2), pose, height=0.43)
        return {'x1': u - 8, 'x2': u + 8, 'y1': top, 'y2': v, 'confidence': conf}


class SightingTraceTest(unittest.TestCase):
    def test_every_box_is_counted_as_accepted_or_with_the_reason_it_was_not(self):
        targets = TargetMap(CAMERA, [])
        pose = (2.4, 2.0, 1.15, 0.05, 0.0, 0.0)
        sight(targets, 1.0, pose)                                               # fine
        targets.add('drone1', 2.0, pose, {'x1': 300, 'x2': 340, 'y1': 0, 'y2': 10, 'confidence': 0.9}, 640, 480,
                    context={'job': 'explore', 'speed': 1.2})                   # above the horizon
        u, v = pixel_of_tilted((5.0, 2.2), pose)
        targets.add('drone1', 3.0, pose, {'x1': u - 8, 'x2': u + 8, 'y1': v - 200, 'y2': v}, 640, 480)   # too tall
        sight(targets, 4.0, (2.4, 2.0, 0.3, 0.05, 0.0, 0.0))                   # landed
        top = pixel_of_tilted((5.0, 2.2), pose, height=0.43)[1]
        targets.add('drone1', 5.0, pose, {'x1': u - 8, 'x2': u + 8, 'y1': top, 'y2': v}, 640, 480,
                    accept=lambda xy: False)                                    # off the mapped floor
        counts = targets.summary()['sightings']
        self.assertEqual(counts, {'accepted': 1, 'box bottom above the horizon': 1, 'wrong size for its range': 1,
                                  'drone not flying': 1, 'off the mapped floor': 1})
        trace = list(targets.trace)
        self.assertEqual([e['decision'] for e in trace][1], 'box bottom above the horizon')
        self.assertEqual((trace[1]['job'], trace[1]['speed']), ('explore', 1.2), 'what the drone was doing')
        self.assertAlmostEqual(trace[0]['range_m'], 2.4, delta=0.05, msg='from the camera, 0.2 m ahead')
        self.assertTrue(trace[0]['close'])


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
