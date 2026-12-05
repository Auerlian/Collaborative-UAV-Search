"""The explored map (exploration.py): frontiers, routes through doorways, camera search. Plain numpy, no ROS.

SimWorld stands in for Gazebo and the SLAM stack: wall and furniture boxes, a 2D lidar at flight height (what
/map_scan gives) and the OctoMap's occupied 0.2 m cells it builds.
"""
import math
import unittest

import numpy as np

import exploration as ex


class SimWorld:
    """Two rooms, 6 x 4 m each, side by side along x, joined by a 1.0 m doorway; walls 0.1 m thick."""

    def __init__(self, extra=()):
        t = 0.1
        self.boxes = [
            (-0.05, -0.05, 12.05, 0.05), (-0.05, 3.95, 12.05, 4.05),       # long walls (y = 0 and y = 4)
            (-0.05, -0.05, 0.05, 4.05), (11.95, -0.05, 12.05, 4.05),       # end walls
            (5.95, -0.05, 6.05, 1.5), (5.95, 2.5, 6.05, 4.05),             # the wall between, door at y 1.5-2.5
            *extra]
        self.t = t
        self.mapped = set()

    def hit(self, origin, angle, max_range=10.0):
        """The first wall point along a ray (or None), by marching in 2 cm steps."""
        d = np.array([math.cos(angle), math.sin(angle)])
        for k in range(1, int(max_range / 0.02)):
            p = origin + d * k * 0.02
            if any(b[0] <= p[0] <= b[2] and b[1] <= p[1] <= b[3] for b in self.boxes):
                return p
        return None

    def scan(self, xy, rays=180):
        """Lidar returns at 1.15 m (map frame), and the OctoMap cells they add."""
        origin = np.asarray(xy, float)
        pts = []
        for k in range(rays):
            p = self.hit(origin, 2 * math.pi * k / rays)
            if p is not None:
                pts.append((p[0], p[1], 1.15))
                self.mapped.add((round(math.floor(p[0] / 0.2) * 0.2 + 0.1, 2), round(math.floor(p[1] / 0.2) * 0.2 + 0.1, 2)))
        return pts

    def octomap(self):
        return [(x, y, 1.1) for x, y in self.mapped]


def sense(m, world, xy):
    m.add_scan(xy, world.scan(xy))
    m.set_occupied(world.octomap())
    m.add_body(xy)


class ExploreMapTest(unittest.TestCase):
    def setUp(self):
        self.world = SimWorld()
        self.m = ex.ExploreMap()
        sense(self.m, self.world, (2.0, 2.0))

    def test_the_unseen_room_is_reached_through_the_door_centre_and_nothing_is_assumed_beyond_it(self):
        fronts = self.m.frontiers()
        self.assertTrue(fronts, 'the doorway to the unseen room should lead to a frontier')
        goal = max(fronts, key=lambda f: f['cells'])['xy']
        self.assertGreater(goal[0], 6.0, f'frontiers: {fronts}')      # beyond the door, in the wedge seen through it
        # Seen only as a wedge through the door, only that wedge is safe to fly: the nearest safe place towards the
        # frontier is on the door's centre line, at most as far as the seen wedge is wide enough for a 0.6x drone
        # (CLEAR_SAFE_M from unseen space). From there the drone sees the room, and the route opens.
        near, _ = self.m.nearest_reachable(self.m.costs_from((2.0, 2.0)), goal)
        self.assertLess(abs(near[1] - 2.0), 0.15, near)
        self.assertTrue(4.0 < near[0] < 9.0, near)
        sense(self.m, self.world, near)
        fronts = self.m.frontiers()                    # from inside the wedge the room may be seen whole: no frontier
        goal = max(fronts, key=lambda f: f['cells'])['xy'] if fronts else goal
        route = self.m.route(self.m.costs_from((2.0, 2.0)), goal)
        self.assertIsNotNone(route, self.m.why)
        self.assertGreater(goal[0], 6.0)
        for q in route.points:
            if 5.0 < q[0] < 7.0:
                self.assertLess(abs(q[1] - 2.0), 0.06, f'off the door centre line: {route.points}')
        # The second room is unseen except through the doorway: no route behind the wall.
        m = ex.ExploreMap()
        sense(m, self.world, (2.0, 2.0))
        self.assertIsNone(m.route(m.costs_from((2.0, 2.0)), (9.0, 3.6)))

    def test_routes_pass_the_doorway_centred_and_mark_it_narrow(self):
        sense(self.m, self.world, (5.0, 2.0))
        sense(self.m, self.world, (7.0, 2.0))
        sense(self.m, self.world, (9.0, 2.0))
        field = self.m.costs_from((2.0, 2.0))
        route = self.m.route(field, (9.0, 2.0))
        self.assertIsNotNone(route)
        self.assertTrue(any(route.narrow), 'the doorway leg should be marked narrow')
        # Every leg stays clear of the walls: sample each straight segment against the true boxes.
        prev = (2.0, 2.0)
        for p in route.points:
            for t in np.linspace(0, 1, 30):
                x, y = prev[0] + (p[0] - prev[0]) * t, prev[1] + (p[1] - prev[1]) * t
                gap = min(math.hypot(max(b[0] - x, 0, x - b[2]), max(b[1] - y, 0, y - b[3])) for b in self.world.boxes)
                self.assertGreater(gap, 0.3, f'leg {prev}->{p} passes {gap:.2f} m from a wall')
            prev = p
        crossing = [p for p in route.points if 5.5 < p[0] < 6.5]
        for p in crossing:
            self.assertLess(abs(p[1] - 2.0), 0.2, f'door crossing off centre: {p}')

    def test_the_camera_searches_floor_in_view_only_and_viewpoints_look_at_unsearched_floor(self):
        added = self.m.add_view((1.0, 2.0), 0.0)       # looking along +x
        self.assertGreater(added, 300)                   # about 4 m^2 of floor in 0.01 m^2 cells
        stats = self.m.stats()
        self.assertGreater(stats['searched_m2'], 3.0)
        self.assertLess(stats['searched_m2'], stats['explored_m2'])
        field = self.m.costs_from((2.0, 2.0))
        view = self.m.best_view(field)
        self.assertIsNotNone(view)
        xy, yaw, gain, _ = view
        self.assertGreater(gain, ex.MIN_GAIN_M2)
        # Fly the planner's own viewpoints until none is worth it: the room gets searched in a few views.
        views = 0
        while views < 20:
            view = self.m.best_view(self.m.costs_from((2.0, 2.0)))
            if view is None:
                break
            self.m.add_view(view[0], view[1])
            views += 1
        self.assertLess(views, 20)
        d = self.m.derived()
        room = np.zeros_like(d['free'])
        lo, hi = self.m.cell((0.1, 0.1)), self.m.cell((5.9, 3.9))
        room[lo[0]:hi[0], lo[1]:hi[1]] = True
        share = (self.m.searched & d['free'] & room).sum() / max(1, (d['free'] & room).sum())
        self.assertGreater(share, 0.9)

    def test_the_map_grows_with_what_is_seen_and_keeps_old_cells(self):
        before = self.m.stats()['explored_m2']
        sense(self.m, self.world, (5.5, 2.0))
        sense(self.m, self.world, (8.0, 2.0))
        after = self.m.stats()['explored_m2']
        self.assertGreater(after, before + 10)
        self.assertTrue(self.m.derived()['free'][self.m.cell((2.0, 2.0))])

    def test_a_drone_seen_in_a_doorway_does_not_close_it(self):
        sense(self.m, self.world, (5.0, 2.0))
        sense(self.m, self.world, (7.0, 2.0))
        field = self.m.costs_from((2.0, 2.0))
        self.assertIsNotNone(self.m.route(field, (9.0, 2.0)))
        # A teammate hovering in the doorway is mapped by the OctoMap: the cells appear where a drone is.
        ghost = [(round(6.0 + dx, 2), round(2.0 + dy, 2), 1.1) for dx in (-0.3, -0.1, 0.1, 0.3) for dy in (-0.3, -0.1, 0.1, 0.3)]
        self.m.set_occupied(self.world.octomap() + ghost, drones=[(6.0, 2.0)])
        field = self.m.costs_from((2.0, 2.0))
        self.assertIsNotNone(self.m.route(field, (9.0, 2.0)), 'the doorway should stay open')
        # The same cells with no drone there are a real obstacle.
        m2 = ex.ExploreMap()
        for xy in ((2.0, 2.0), (5.0, 2.0), (7.0, 2.0)):
            sense(m2, self.world, xy)
        m2.set_occupied(self.world.octomap() + ghost)
        self.assertIsNone(m2.route(m2.costs_from((2.0, 2.0)), (9.0, 2.0)))

    def test_a_doorway_the_octomap_maps_narrow_is_still_flown_slowly(self):
        # 0.2 m OctoMap cells overstate the jambs: this 1.0 m door is mapped 0.6 m wide (Gazebo run 050941).
        for xy in ((5.0, 2.0), (7.0, 2.0), (9.0, 2.0)):
            sense(self.m, self.world, xy)
        self.m.set_occupied(self.world.octomap() + [(6.1, 1.7, 1.1)])
        route = self.m.route(self.m.costs_from((2.0, 2.0)), (9.0, 2.0))
        self.assertIsNotNone(route, self.m.why)
        self.assertTrue(any(route.narrow))

    def test_a_door_the_octomap_maps_too_narrow_is_flown_on_its_true_centre_line(self):
        for xy in ((5.0, 2.0), (7.0, 2.0), (9.0, 2.0)):
            sense(self.m, self.world, xy)
        jambs = [(6.1, 1.7, 1.1), (6.1, 2.3, 1.1)]           # mapped 0.4 m wide; the lidar's own hits show 1.0 m
        self.m.set_occupied(self.world.octomap() + jambs)
        route = self.m.route(self.m.costs_from((2.0, 2.0)), (9.0, 2.0))
        self.assertIsNotNone(route, self.m.why)
        crossing = [q for q in route.points if 5.0 < q[0] < 7.0]
        self.assertTrue(crossing and all(abs(q[1] - 2.0) < 0.06 for q in crossing), route.points)

    def test_a_gap_too_narrow_for_the_drone_is_never_flown(self):
        world = SimWorld(extra=[(5.95, 1.5, 6.05, 1.65), (5.95, 2.35, 6.05, 2.5)])    # the door narrowed to 0.7 m
        m = ex.ExploreMap()
        for xy in ((2.0, 2.0), (5.0, 2.0)):
            sense(m, world, xy)
        self.assertIsNone(m.route(m.costs_from((2.0, 2.0)), (8.0, 2.0)))

    def test_routes_keep_clear_of_walls_except_on_the_door_line(self):
        for xy in ((2.0, 3.0), (5.0, 2.0), (7.0, 2.0), (9.0, 1.0), (11.0, 3.0)):
            sense(self.m, self.world, xy)
        route = self.m.route(self.m.costs_from((1.0, 3.3)), (11.0, 0.7))
        self.assertIsNotNone(route, self.m.why)
        prev = (1.0, 3.3)
        for q, narrow in zip(route.points, route.narrow):
            for t in np.linspace(0, 1, 40):
                x, y = prev[0] + (q[0] - prev[0]) * t, prev[1] + (q[1] - prev[1]) * t
                gap = min(math.hypot(max(b[0] - x, 0, x - b[2]), max(b[1] - y, 0, y - b[3])) for b in self.world.boxes)
                if not narrow and not (5.0 < x < 7.0 and abs(y - 2.0) < 0.1):
                    self.assertGreaterEqual(gap, 0.5, f'leg {prev}->{q} passes {gap:.2f} m from a wall')
            prev = q

    def test_a_doorway_is_flown_square_through_its_true_centre(self):
        # The OctoMap overstates the lower jamb (mapped gap 1.8-2.4 m, centre 2.1); the door is really 1.5-2.5 m.
        for xy in ((4.0, 3.0), (5.0, 2.0), (7.0, 2.0), (8.5, 1.0), (9.0, 2.0)):
            sense(self.m, self.world, xy)
        self.m.set_occupied(self.world.octomap() + [(6.1, 1.7, 1.1)])
        centre, normal, width = self.m.door_at((6.0, 2.1))
        self.assertLess(abs(centre[1] - 2.0), 0.06, centre)
        self.assertLess(abs(abs(normal[0]) - 1.0), 0.05, normal)
        self.assertLess(abs(width - 1.0), 0.15, width)
        route = self.m.route(self.m.costs_from((4.0, 3.2)), (8.6, 0.9))      # crossing at an angle
        self.assertIsNotNone(route, self.m.why)
        before = [q for q in route.points if 4.9 < q[0] < 5.6]
        after = [q for q in route.points if 6.4 < q[0] < 7.1]
        self.assertTrue(before and after, route.points)
        a, e = before[-1], after[0]
        self.assertEqual(route.points.index(e), route.points.index(a) + 1, 'straight from the approach point through the door')
        door_x = centre[0]
        self.assertLess(abs(a[0] - (door_x - 0.8)), 0.06, f'approach point not 0.8 m before the door: {route.points}')
        self.assertLess(abs(e[0] - (door_x + 0.8)), 0.06, f'exit point not 0.8 m past the door: {route.points}')
        for q in (a, e):
            self.assertLess(abs(q[1] - 2.0), 0.06, f'door leg off centre: {route.points}')
        self.assertTrue(route.narrow[route.points.index(e)])

    def test_frontier_goals_keep_clear_of_a_wall_not_yet_mapped(self):
        # The wall between the rooms (x = 6) is not in the OctoMap yet: it is unknown space, not free space.
        m = ex.ExploreMap()
        m.add_scan((2.0, 2.0), self.world.scan((2.0, 2.0)))
        m.set_occupied([c for c in self.world.octomap() if c[0] < 5.5])
        m.add_body((2.0, 2.0))
        fronts = m.frontiers()
        self.assertTrue(fronts)
        d = m.derived()
        for f in fronts:
            self.assertGreaterEqual(d['unknown_clear'][m.cell(f['xy'])], 0.35, f)
            if 4.0 < f["xy"][0] < 6.0:
                self.assertLess(f['xy'][0], 5.95 - 0.3, f'goal {f} is too close to the unmapped wall at x = 5.95')

    def test_a_drone_off_the_door_centre_line_realigns_before_crossing(self):
        for xy in ((4.0, 3.0), (5.0, 2.0), (7.0, 2.0), (8.5, 1.0), (9.0, 2.0)):
            sense(self.m, self.world, xy)
        centre, _, _ = self.m.door_at((6.0, 2.0))
        start = (centre[0] - 0.8, centre[1] + 0.2)       # at the approach point, 0.2 m off the centre line
        route = self.m.route(self.m.costs_from(start), (8.6, 2.0))
        self.assertIsNotNone(route, self.m.why)
        first = route.points[0]
        self.assertLess(abs(first[1] - centre[1]), 0.06, f'should line up on the door first: {route.points}')
        self.assertLess(abs(first[0] - (centre[0] - 0.8)), 0.06, route.points)

    def test_risk_zones_come_from_the_map(self):
        # Walls reach the ceiling in the OctoMap; a low cabinet (top 0.8 m) stands in the first room.
        m = ex.ExploreMap()
        for xy in ((2.0, 2.0), (4.5, 2.0), (5.3, 2.0), (7.0, 2.0), (9.0, 2.0)):
            m.add_scan(xy, self.world.scan(xy))
            m.add_body(xy)
        walls = [(x, y, z) for x, y, _ in self.world.octomap() for z in (0.7, 1.1, 1.5, 1.9, 2.3)]
        cabinet = [(x, y, 0.7) for x in (2.1, 2.3) for y in (0.9, 1.1)]
        m.set_occupied(walls + cabinet)
        self.assertEqual(m.risk_at((6.0, 2.0)), (3, 'doorway'))
        self.assertEqual(m.risk_at((3.5, 2.6))[1], 'open')
        self.assertEqual(m.risk_at((2.2, 1.6))[1], 'furniture below')
        leg = m.risk_along((1.0, 1.6), (3.4, 1.6))           # past the cabinet: a little slower; raised only over
        self.assertIsNone(leg['altitude'])                    # furniture it flies across (OverflyTest)
        self.assertEqual(leg['speed'], ex.RISK_SPEED_MPS[1])
        door = m.risk_along((5.0, 2.0), (7.0, 2.0))
        self.assertEqual((door['level'], door['speed']), (3, ex.RISK_SPEED_MPS[3]))
        self.assertIn('doorway', door['kinds'])
        self.assertEqual(m.risk_stats()['crash_sites'], 0)
        m.add_incident((9.0, 2.0))                            # a drone went down here
        self.assertEqual(m.risk_at((9.6, 2.4)), (3, 'crash site'))
        self.assertTrue(m.near_incident((9.5, 2.5)))
        self.assertEqual(m.risk_stats()['crash_sites'], 1)
        snap = m.snapshot()
        self.assertEqual(len(snap['risk']), len(snap['codes']))
        self.assertIn('3', snap['risk'])

    def test_a_phantom_speck_makes_no_doorway(self):
        m = ex.ExploreMap()
        for xy in ((2.0, 2.0), (3.5, 2.0)):
            m.add_scan(xy, self.world.scan(xy))
            m.add_body(xy)
        walls = [(x, y, z) for x, y, _ in self.world.octomap() for z in (0.7, 1.1, 1.5, 1.9, 2.3)]
        m.set_occupied(walls + [(3.1, 1.3, 1.1)])            # one OctoMap cell, no lidar hit of ours there
        self.assertNotEqual(m.risk_at((3.1, 0.75))[1], 'doorway')
        self.assertNotEqual(m.risk_at((3.1, 1.95))[1], 'doorway')

    def test_passage_width_across_x_and_y(self):
        occ = np.zeros((30, 30), bool)
        occ[:, 10] = occ[:, 20] = True                        # a corridor 9 cells wide between two walls
        w = ex._run_width(occ, 1)
        self.assertEqual(w[5, 15], 9)
        self.assertGreater(ex._run_width(occ, 0)[5, 15], 100)  # open along the corridor

    def test_a_few_stray_hits_inside_a_door_do_not_narrow_it(self):
        for _ in range(20):                                       # many scans: the jambs collect many hits
            for xy in ((4.0, 3.0), (5.0, 2.0), (7.0, 2.0)):
                self.m.add_scan(xy, self.world.scan(xy))
        sense(self.m, self.world, (5.0, 2.0))
        stray = [(6.0, 2.36, 1.1)] * 3                            # 3 stray returns 0.14 m inside the upper jamb
        self.m.add_scan((5.0, 2.0), stray)
        _, _, width = self.m.door_at((6.0, 2.0))
        self.assertGreater(width, 0.9, width)

    def test_a_frontier_is_looked_at_from_a_place_that_can_see_it(self):
        target = (7.0, 3.5)                                       # behind the wall between the rooms
        field = self.m.costs_from((2.0, 2.0))
        naive, _ = self.m.nearest_reachable(field, target, within=6.0)
        view, _ = self.m.viewpoint_for(field, target, 6.0)

        def blocked(a, b):
            for t in np.linspace(0, 1, 200):
                x, y = a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t
                if any(bx0 <= x <= bx1 and by0 <= y <= by1 for bx0, by0, bx1, by1 in self.world.boxes):
                    return True
            return False
        self.assertTrue(blocked(naive, target), f'the nearest place {naive} should be behind the wall')
        self.assertFalse(blocked(view, target), f'{view} cannot see {target}')
        again = self.m.viewpoint_for(field, target, 6.0, avoid=[view])
        self.assertIsNotNone(again)
        self.assertGreaterEqual(math.dist(again[0], view), 0.99)  # never the same place twice

    def test_nearest_reachable_cell(self):
        field = self.m.costs_from((2.0, 2.0))
        xy, dist = self.m.nearest_reachable(field, (9.0, 3.6))
        self.assertFalse(self.m.inside(self.m.cell((9.0, 3.6))) and math.isfinite(field[0][self.m.cell((9.0, 3.6))]))
        self.assertTrue(math.isfinite(field[0][self.m.cell(xy)]))
        self.assertGreater(dist, 0.5)
        self.assertIsNone(self.m.nearest_reachable(field, (9.0, 3.6), within=0.3))

    def test_snapshot_codes(self):
        snap = self.m.snapshot()
        self.assertEqual(len(snap['codes']), snap['shape'][0] * snap['shape'][1])
        self.assertTrue(set(snap['codes']) <= set('01234'))
        self.assertIn('4', snap['codes'])      # walls
        self.assertIn('3', snap['codes'])      # the doorway frontier


if __name__ == '__main__':
    unittest.main()


class CleanMapTest(unittest.TestCase):
    """Mission Control's clean map: walls, furniture as objects, ghost walls left out (drawing only)."""

    def test_a_ghost_wall_that_rays_keep_crossing_is_not_drawn_but_still_blocks(self):
        world = SimWorld()
        m = ex.ExploreMap()
        heights = np.arange(0.1, 2.4, 0.2)                 # walls are mapped floor to ceiling
        ghost = [(3.1, round(y, 2), z) for y in np.arange(1.1, 3.0, 0.2) for z in heights]   # no wall there in truth
        for k, xy in enumerate(((1.0, 2.0), (1.5, 1.2), (1.5, 2.8), (2.0, 2.0), (1.0, 1.0), (1.0, 3.0), (2.2, 1.5),
                                (2.2, 2.5))):
            pts = world.scan(xy)
            m.add_scan((*xy, 1.15), pts)                    # the lidar's height: rays at the drones' height
            m.set_occupied([(x, y, z) for x, y, _ in world.octomap() for z in heights] + ghost)
        cell = m.cell((3.1, 2.0))
        self.assertTrue(m.occ[cell] and m.tall[cell], 'mapped as a full-height wall')
        self.assertLessEqual(int(m.wall_evidence[cell]), ex.GHOST_EVIDENCE)
        self.assertFalse(m.wall_map()[cell], 'not drawn as a wall')
        self.assertTrue(m.derived()['occ'][cell], 'routes still avoid it')
        wall = m.cell((0.0, 2.0))
        self.assertTrue(m.wall_map()[wall], 'the real end wall is drawn')
        self.assertGreater(m.stats()['ghost_wall_m2'], 0.0)
        snap = m.snapshot()
        self.assertEqual(len(snap['walls']), len(snap['codes']))
        self.assertIn('1', snap['walls'])

