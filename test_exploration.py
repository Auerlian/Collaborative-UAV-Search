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
        # Seen only as a narrow wedge through the door, it is not safe to fly yet: the nearest safe place towards it
        # is in front of the door, on its centre line. From there the drone sees the room, and the route opens.
        near, _ = self.m.nearest_reachable(self.m.costs_from((2.0, 2.0)), goal)
        self.assertLess(abs(near[1] - 2.0), 0.15, near)
        self.assertTrue(4.0 < near[0] < 5.6, near)
        sense(self.m, self.world, near)
        goal = max(self.m.frontiers(), key=lambda f: f['cells'])['xy']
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

