"""Fleet task allocation (task_allocation.py) and the task generators it scores (exploration.ExploreMap)."""
import math
import unittest

import numpy as np

import exploration as ex
import task_allocation as ta


class AssignmentTest(unittest.TestCase):
    def test_the_hungarian_assignment_beats_each_drone_choosing_in_turn(self):
        # Drone A (top right) is slightly nearer the search below than drone B is, but B has nothing else near it:
        # choosing in turn sends A down and B up past it (Gazebo run 2 Dec 09:10); the joint optimum does not.
        #                explore (top)  search (bottom)
        u = np.array([[1.00, 1.10],     # drone A
                      [0.20, 0.90]])    # drone B
        pairs = dict(ta.assign(u))
        self.assertEqual(pairs, {0: 0, 1: 1})
        greedy_a = int(np.argmax(u[0]))
        self.assertEqual(greedy_a, 1, 'the greedy choice would have taken the search')
        self.assertGreater(u[0, 0] + u[1, 1], u[0, 1] + u[1, 0])

    def test_more_tasks_than_drones_and_no_use_for_a_drone(self):
        u = np.array([[0.0, 0.0, 0.0], [0.4, 0.9, 0.1]])
        self.assertEqual(ta.assign(u), [(1, 1)], 'a drone with no useful task gets none')

    def test_one_currency_role_room_owner_and_conflict(self):
        base, _ = ta.utility(10.0, 5.0, 'search')
        role, f = ta.utility(10.0, 5.0, 'search', role='searcher')
        self.assertAlmostEqual(role / base, ta.ROLE_BONUS)
        done, f = ta.utility(10.0, 5.0, 'search', room_searched=0.9)
        self.assertAlmostEqual(done / base, ta.ROOM_DONE_FACTOR)
        self.assertEqual(ta.utility(10.0, 5.0, 'explore', room_searched=0.9)[1], {}, 'the room factor is for search')
        owned, _ = ta.utility(10.0, 5.0, 'search', owned=True, conflict=True)
        self.assertAlmostEqual(owned / base, ta.OWNED_FACTOR * ta.CONFLICT_FACTOR)
        far, _ = ta.utility(10.0, 20.0, 'search')
        self.assertLess(far, base, 'further is worth less per second')
        self.assertEqual(ta.utility(10.0, float('inf'), 'search')[0], 0.0)

    def test_a_route_through_a_held_passage_is_blocked(self):
        base, _ = ta.utility(10.0, 5.0, 'explore')
        held, f = ta.utility(10.0, 5.0, 'explore', blocked=True)
        self.assertAlmostEqual(held / base, ta.BLOCKED_FACTOR)
        self.assertIn('blocked', f)

    def test_a_route_near_a_teammate_is_a_conflict(self):
        route = [(0.0, 0.0), (1.0, 0.0), (2.0, 0.0)]
        self.assertTrue(ta.near_route(route, [(2.0, 0.5)]))
        self.assertFalse(ta.near_route(route, [(2.0, 2.0)]))
        self.assertFalse(ta.near_route([], [(0.0, 0.0)]))


def room_map(searched=None):
    """A 6 x 4 m room the drones have seen, as an ExploreMap with nothing searched (or `searched` cells marked)."""
    m = ex.ExploreMap()
    pts = []
    for x in np.arange(0.0, 6.01, 0.1):
        pts += [(x, 0.0, 1.0), (x, 4.0, 1.0)]
    for y in np.arange(0.0, 4.01, 0.1):
        pts += [(0.0, y, 1.0), (6.0, y, 1.0)]
    for xy in ((1.5, 2.0), (3.0, 2.0), (4.5, 2.0)):
        m.add_scan(xy, [p for p in pts])
    m.set_occupied(pts)
    if searched is not None:
        searched(m)
    return m


def floor(x0, x1, y0, y1, z=-0.1):
    """The floor as the OctoMap maps it (its cells' centres 0.1 m below the floor)."""
    return [(round(x, 2), round(y, 2), z) for x in np.arange(x0, x1, 0.2) for y in np.arange(y0, y1, 0.2)]


def wall_with_door(top_z=(1.7, 1.9, 2.1), extra=()):
    """OctoMap cells (0.2 m) of a wall along y = 0 from x = -2 to 2 with a 1.0 m door at x = 0 whose lintel maps at
    top_z (SLAM height drift), plus any extra cells, on a floor."""
    cells = floor(-2.1, 3.6, -1.1, 3.6)
    for x in np.arange(-1.9, 2.0, 0.2):
        door = abs(x) < 0.5
        for z in (top_z if door else np.arange(0.1, 2.4, 0.2)):
            cells.append((round(x, 2), 0.0, z))
    return cells + list(extra)


def seen_low_under(m, xy, r=0.5):
    """As if lidar rays had crossed the cells around xy empty at OVERFLY_SEEN_M."""
    i, j = m.cell(xy)
    k = int(r / ex.RES)
    m.seen_high[i - k:i + k + 1, j - k:j + k + 1] = True
    m.version += 1
    m._derived = None


class LintelTest(unittest.TestCase):
    def occ_at(self, cells, xy):
        m = ex.ExploreMap()
        m.set_occupied(cells)
        return bool(m.derived()['occ'][m.cell(xy)])

    def test_a_door_top_in_the_flight_band_does_not_close_the_door(self):
        self.assertFalse(self.occ_at(wall_with_door(), (0.0, 0.0)), 'the doorway is open under its lintel')
        self.assertTrue(self.occ_at(wall_with_door(), (1.3, 0.0)), 'the wall beside it still blocks')

    def test_something_hanging_low_blocks_and_a_lamp_above_the_drones_is_a_risk_zone(self):
        low = [(3.1, 3.1, 1.3), (3.1, 3.1, 1.5)]                       # 1.4 m above the floor
        self.assertTrue(self.occ_at(wall_with_door(extra=low), (3.1, 3.1)), 'hanging into the drones\' height')
        lamp = [(3.1, 3.1, 1.7), (3.1, 3.1, 1.9)]                      # 1.8 m above the floor
        m = ex.ExploreMap()
        m.set_occupied(wall_with_door(extra=lamp))
        m.add_body((3.1, 3.1), radius=1.0)                              # floor the drones have seen
        c = m.cell((3.1, 3.1))
        self.assertTrue(m.derived()['occ'][c], 'until rays cross under it low down: a table may stand there')
        seen_low_under(m, (3.1, 3.1))
        self.assertFalse(m.derived()['occ'][c], 'not a wall: the drones fly under it')
        self.assertTrue(m.hanging[c])
        self.assertEqual(m.risk_at((3.1, 3.1))[1], 'hanging object')

    def test_drones_keep_clear_of_a_lamp_but_not_of_a_ceiling_mapped_low(self):
        # A ceiling lamp's bottom is 1.55 m: the drones keep beside it, not under it (a crash 0.5 m from one, 5 Dec)
        lamp = [(x, y, z) for x in (1.5, 1.7) for y in (1.9, 2.1) for z in (1.7, 1.9)]
        m = ex.ExploreMap()
        m.set_occupied(wall_with_door(extra=lamp))
        m.add_body((1.6, 2.0), radius=2.5)
        seen_low_under(m, (1.6, 2.0))
        d = m.derived()
        safe = m.safe(d)
        self.assertFalse(d['occ'][m.cell((1.6, 2.0))], 'still not a wall')
        self.assertTrue(m.lamps()[m.cell((1.6, 2.0))])
        for xy in ((1.6, 2.0), (1.6, 2.6), (2.3, 2.0)):
            self.assertFalse(safe[m.cell(xy)], f'{xy} is within {ex.LAMP_CLEAR_M} m of the lamp')
        self.assertTrue(safe[m.cell((0.2, 2.0))], 'beside it is still open')
        self.assertIsNotNone(m.route(m.costs_from((0.2, 3.0)), (0.2, 1.0)), 'and a route passes it')
        ceiling = [(x, y, 1.9) for x in np.arange(-1.5, 0.2, 0.2) for y in np.arange(1.5, 3.2, 0.2)]
        m = ex.ExploreMap()
        m.set_occupied(wall_with_door(extra=ceiling))
        m.add_body((-0.6, 2.4), radius=1.8)
        seen_low_under(m, (-0.6, 2.4), r=1.2)
        self.assertFalse(m.lamps().any(), '1.7 m across is the ceiling, mapped low')
        self.assertTrue(m.safe()[m.cell((-0.6, 2.4))])

    def test_a_lamp_stays_kept_clear_of_when_the_octomap_loses_it(self):
        lamp = [(x, y, z) for x in (1.5, 1.7) for y in (1.9, 2.1) for z in (1.7, 1.9)]
        m = ex.ExploreMap()
        m.set_occupied(wall_with_door(extra=lamp))
        m.add_body((1.6, 2.0), radius=2.5)
        seen_low_under(m, (1.6, 2.0))
        m.set_occupied(wall_with_door())                 # its cells cleared by rays past it
        self.assertTrue(m.lamps()[m.cell((1.6, 2.0))])
        self.assertFalse(m.safe()[m.cell((1.6, 2.6))])
        self.assertFalse(m.derived()['occ'][m.cell((1.6, 2.0))], 'still not a wall')
        m.set_occupied(wall_with_door(extra=[(1.6, 2.0, z) for z in np.arange(0.1, 2.4, 0.2)]))
        self.assertFalse(m.lamps()[m.cell((1.6, 2.0))], 'a wall mapped there since: it was no lamp')

    def test_heights_are_from_the_local_floor(self):
        # SLAM drift: here the whole map is 0.4 m low. A lamp 1.8 m above its floor is still above the drones, and
        # the door top (2.2 m above it) still does not close the door.
        drop = [(x, y, z - 0.4) for x, y, z in wall_with_door(extra=[(3.1, 3.1, 1.7), (3.1, 3.1, 1.9)])]
        m = ex.ExploreMap()
        m.set_occupied(drop)
        seen_low_under(m, (3.1, 3.1))
        occ = m.derived()['occ']
        self.assertFalse(occ[m.cell((3.1, 3.1))])
        self.assertFalse(occ[m.cell((0.0, 0.0))])
        self.assertTrue(occ[m.cell((1.3, 0.0))])


def column(x, y, zs):
    return [(round(x, 2), round(y, 2), z) for z in zs]


FULL = np.arange(0.1, 2.4, 0.2)                     # floor to ceiling
CEILING = (2.3,)


class WallOpeningTest(unittest.TestCase):
    """Crossings (flown at GAP_CLEAR_M) only through openings in walls, not gaps between furniture."""

    def world(self):
        cells = floor(-3.1, 3.2, -1.1, 4.0)
        for x in np.arange(-2.9, 3.0, 0.2):
            if abs(x) >= 0.5:
                cells += column(x, 0.0, FULL)       # a wall along y = 0 with a 1.0 m door at x = 0
            else:
                cells += column(x, 0.0, (2.1, 2.3))
            for y in np.arange(0.3, 4.0, 0.2):
                cells += column(x, y, CEILING)      # the ceiling is mapped over the room
        for x in np.arange(-1.5, -0.3, 0.2):        # a bed and a sofa 0.6 m tall, a 0.8 m gap between them
            for y in np.arange(2.5, 3.5, 0.2):
                cells += column(x, y, (0.3, 0.5))
                cells += column(-x, y, (0.3, 0.5))
        m = ex.ExploreMap()
        m.set_occupied(cells)
        return m

    def test_furniture_under_a_ceiling_is_furniture(self):
        m = self.world()
        bed = m.cell((-0.9, 3.0))
        wall = m.cell((1.5, 0.0))
        self.assertTrue(m.furniture[bed] and not m.tall[bed])
        self.assertTrue(m.tall[wall])

    def test_a_wall_is_judged_by_its_whole_stack_and_a_lamp_does_not_make_a_table_a_wall(self):
        cells = floor(-1.1, 1.2, -1.1, 1.2)
        cells += column(-0.5, 0.0, (0.1, 0.3, 0.5, 0.7, 0.9, 1.1, 1.3, 1.7, 2.1))   # a wall, a cell or two missing
        cells += column(0.5, 0.0, (0.3, 0.5, 0.7, 1.7, 1.9))                        # a table under a lamp
        m = ex.ExploreMap()
        m.set_occupied(cells)
        wall, table = m.cell((-0.5, 0.0)), m.cell((0.5, 0.0))
        self.assertTrue(m.tall[wall], 'seed 111, 4 Dec: walls read as furniture closed a doorway')
        self.assertTrue(m.furniture[table] and not m.tall[table])

    def test_a_door_is_in_a_wall_and_a_gap_between_furniture_is_not(self):
        m = self.world()
        occ = m.derived()['occ']
        self.assertTrue(m._in_wall((0.0, 0.0), (0.0, 1.0), occ), 'the doorway')
        self.assertFalse(m._in_wall((0.0, 3.0), (0.0, 1.0), occ), 'the gap between the bed and the sofa')


class OverflyTest(unittest.TestCase):
    """Low furniture the lidar has seen clear above is flown over (raised), not treated as a wall."""

    def room(self, bed_top=(0.2, 0.4), lamp=False, scan_height=1.0, ray_end=0.5):
        cells = floor(-0.1, 6.2, -0.1, 4.2)
        for x in np.arange(-0.1, 6.1, 0.2):
            cells += column(x, 0.0, FULL) + column(x, 4.0, FULL)
        for y in np.arange(0.1, 4.0, 0.2):
            cells += column(0.0, y, FULL) + column(6.0, y, FULL)
        for x in np.arange(2.5, 3.6, 0.2):                 # a bed across the middle of the room
            for y in np.arange(1.1, 3.0, 0.2):
                cells += column(x, y, bed_top)
        if lamp:
            cells += column(3.1, 0.9, (1.7,))           # a lamp hanging just beside the bed
        m = ex.ExploreMap()
        m.set_occupied(cells)
        walls = [p for p in cells if p[2] > 0.6 and p[2] < 2.0]
        for xy in ((1.0, 2.0), (5.0, 2.0), (1.0, 3.5), (5.0, 0.5)):
            pts = [(x, y, ray_end) for x, y, _ in walls]
            m.add_scan(xy if scan_height is None else (*xy, scan_height), pts)
        return m

    def test_a_bed_seen_clear_above_is_flown_over_raised(self):
        m = self.room()
        bed = m.cell((3.0, 2.0))
        self.assertTrue(m.low[bed] and m.seen_high[bed])
        self.assertFalse(m.derived()['occ'][bed], 'not an obstacle for routes')
        self.assertEqual(m.risk_along((1.0, 2.0), (5.0, 2.0))['altitude'], ex.RAISED_ALTITUDE_M)
        self.assertIsNone(m.risk_along((1.0, 0.5), (5.0, 0.5))['altitude'], 'a leg beside it is not raised')

    def test_unseen_above_or_near_a_lamp_or_too_tall_still_blocks(self):
        cases = {'no ray heights': self.room(scan_height=None),
                 'rays seen only over it high (its top may be unseen)': self.room(ray_end=1.1),
                 'a lamp hangs over it': self.room(lamp=True),
                 'a 0.8 m table': self.room(bed_top=(0.2, 0.4, 0.6))}
        for why, m in cases.items():
            self.assertTrue(m.derived()['occ'][m.cell((3.0, 1.5))], why)


def surfaces_world(lamp=False, screen=False):
    """A floor with a bed (sides mapped from 0.3 m, top 0.6 m), a table (only its top at 0.7 m: legroom under it), a
    wall and, optionally, a lamp over the table or a full-height screen at x = 1.5 beside the bed."""
    m = ex.ExploreMap()
    m.set_occupied(surfaces_cells(lamp, screen))
    return m


def surfaces_cells(lamp=False, screen=False):
    cells = floor(-1.1, 4.2, -1.1, 3.2)
    for x in np.arange(0.1, 1.2, 0.2):
        for y in np.arange(0.1, 2.0, 0.2):
            cells += column(x, y, (0.3, 0.5))           # the bed
    for x in np.arange(2.1, 3.0, 0.2):
        for y in np.arange(0.5, 1.4, 0.2):
            cells += column(x, y, (0.7,))               # the table top
            if lamp:
                cells += column(x, y, (1.9,))
    for y in np.arange(-0.9, 3.0, 0.2):
        cells += column(-0.9, y, FULL)                  # a wall
        if screen and 0.0 < y < 2.0:
            cells += column(1.5, y, FULL)
    return cells


class SurfaceLayerTest(unittest.TestCase):
    def test_furniture_tops_and_the_floor_under_tables_are_layers(self):
        m = surfaces_world()
        bed, table, wall, open_floor = m.cell((0.6, 1.0)), m.cell((2.5, 0.9)), m.cell((-0.9, 1.0)), m.cell((3.6, 2.6))
        self.assertAlmostEqual(float(m.top[bed]), 0.6, places=5)
        self.assertEqual(float(m.under[bed]), 0.0, 'a bed is solid to the floor')
        self.assertAlmostEqual(float(m.top[table]), 0.8, places=5)
        self.assertAlmostEqual(float(m.under[table]), 0.6, places=5, msg='legroom under the table')
        self.assertEqual(float(m.top[wall]), 0.0, 'a wall has no top to search')
        self.assertEqual(float(m.top[open_floor]), 0.0)
        stats = m.stats()
        self.assertGreater(stats['tops_m2'], 3.0)
        self.assertAlmostEqual(stats['under_m2'], 1.2 * 1.2, delta=0.5)
        self.assertEqual(stats['tops_searched_m2'], 0.0)

    def test_a_lamp_over_a_table_leaves_its_layers(self):
        m = surfaces_world(lamp=True)
        table = m.cell((2.5, 0.9))
        self.assertAlmostEqual(float(m.under[table]), 0.6, places=5)
        self.assertAlmostEqual(float(m.top[table]), 0.8, places=5)

    def test_a_bed_top_is_seen_from_above_in_range_and_not_through_a_wall(self):
        m = surfaces_world()
        m.add_view((0.6, 2.9), -math.pi / 2)            # looking along -y down at the bed
        self.assertTrue(m.searched_top[m.cell((0.6, 1.5))])
        self.assertFalse(m.searched_top[m.cell((0.6, 0.2))], 'beyond the camera\'s view at a 0.55 m drop')
        self.assertFalse(m.searched_top[m.cell((2.5, 0.9))], 'the table is out of the camera\'s field of view')
        self.assertFalse(m.searched[m.cell((0.6, 1.5))], 'the floor layer is unchanged: the bed is not floor')
        for screen, seen in ((False, True), (True, False)):
            m = surfaces_world(screen=screen)
            m.add_view((2.0, 1.0), math.pi)
            self.assertEqual(bool(m.searched_top[m.cell((0.9, 1.0))]), seen, f'screen {screen}')

    def test_the_floor_under_a_table_is_seen_from_afar_and_hidden_by_its_top_close_up(self):
        m = surfaces_world()
        m.add_view((2.5, 2.0), -math.pi / 2)
        self.assertFalse(m.searched_under[m.cell((2.5, 0.6))], 'close up the table top hides it')
        m.add_view((2.5, 3.0), -math.pi / 2)
        self.assertTrue(m.searched_under[m.cell((2.5, 0.6))], 'from 2.4 m the line passes under the top')
        self.assertGreater(m.stats()['under_searched_m2'], 0.5)

    def test_floor_beyond_a_table_is_seen_under_its_top(self):
        m = surfaces_world()
        m.add_body((2.5, 0.0), radius=0.3)                 # floor the drones have seen, behind the table
        m.add_body((2.5, 3.0), radius=0.3)
        behind = m.cell((2.5, 0.2))
        self.assertTrue(m.derived()['free'][behind])
        m.add_view((2.5, 3.0), -math.pi / 2)
        self.assertTrue(m.searched[behind], 'the line passes under the table top (0.6 m underside)')
        close = surfaces_world()
        close.add_body((2.5, 0.0), radius=0.3)
        close.add_body((2.5, 2.4), radius=0.3)
        close.add_view((2.5, 2.4), -math.pi / 2)
        self.assertFalse(close.searched[behind], 'from closer the line meets the table top: hidden')

    def test_a_drone_flying_higher_sees_a_bed_top_from_farther(self):
        low, high = surfaces_world(), surfaces_world()
        low.add_view((0.6, 3.1), -math.pi / 2)
        high.add_view((0.6, 3.1), -math.pi / 2, cam_z=1.6)
        far = low.cell((0.6, 0.6))
        self.assertFalse(low.searched_top[far])
        self.assertTrue(high.searched_top[far])


    def test_with_the_floor_searched_a_viewpoint_is_chosen_for_the_furniture_and_not_again(self):
        m = surfaces_world()
        for x in np.arange(1.4, 4.0, 0.6):
            for y in np.arange(1.8, 3.0, 0.6):
                m.add_body((x, y), radius=0.6)            # floor the drones have flown: room to plan in
        m.searched[:] = True                              # all floor searched: only the furniture is left
        field = m.costs_from((3.4, 2.6))
        view = m.best_view(field, min_gain=0.3)
        self.assertIsNotNone(view, 'unsearched bed top and floor under the table are worth a look')
        xy, yaw, gain, _ = view
        self.assertGreater(gain, 0.3)
        self.assertIsNone(m.best_view(field, min_gain=0.3, only=np.zeros_like(m.searched)),
                          'patches are floor only')
        before = m.stats()
        m.mark_view(xy, yaw)
        after = m.stats()
        seen = (after['tops_searched_m2'] + after['under_searched_m2']
                - before['tops_searched_m2'] - before['under_searched_m2'])
        self.assertAlmostEqual(seen, gain, delta=0.15, msg='flying it marks what it was chosen for')
        again = m.best_view(field, min_gain=0.3)
        self.assertTrue(again is None or math.dist(again[0], xy) > 0.1 or abs(again[1] - yaw) > 0.1)


    def test_furniture_is_a_list_of_objects_and_walls_are_not_among_them(self):
        m = surfaces_world()
        lamp = column(3.7, 2.5, (1.7, 1.9)) + column(3.9, 2.5, (1.7, 1.9)) + column(3.7, 2.7, (1.7, 1.9))
        m.set_occupied(surfaces_cells() + lamp)
        feats = {f['kind']: f for f in m.features()}
        self.assertEqual(set(feats), {'low', 'table', 'lamp'}, [f['label'] for f in m.features()])
        bed, table = feats['low'], feats['table']
        self.assertEqual(bed['label'], 'Low furniture 0.6 m')
        self.assertAlmostEqual(table['top_m'], 0.8)
        self.assertAlmostEqual(table['under_m'], 0.6)
        self.assertTrue(bed['box'][0] <= 0.6 <= bed['box'][2] and bed['box'][1] <= 1.0 <= bed['box'][3])
        self.assertGreater(table['under_unseen_m2'], 0.5)
        wall = m.cell((-0.9, 1.0))
        self.assertTrue(m.wall_map()[wall] and not m.wall_map()[m.cell((0.6, 1.0))], 'the wall is wall, the bed not')
        snap = m.snapshot()
        self.assertEqual({f['kind'] for f in snap['features']}, {'low', 'table', 'lamp'})

    def test_mission_control_gets_the_furniture_layer(self):
        m = surfaces_world()
        m.add_view((0.6, 2.9), -math.pi / 2)
        snap = m.snapshot()
        self.assertEqual(len(snap['surfaces']), len(snap['codes']))
        self.assertTrue({'1', '2'} <= set(snap['surfaces']), 'some furniture seen, some not')
        for k, ch in enumerate(snap['surfaces']):
            if ch != '0':
                self.assertEqual(snap['codes'][k], '4', 'drawn only over obstacles')


class GeneratorTest(unittest.TestCase):
    def test_scraps_and_strips_left_after_a_search_are_not_search_tasks(self):
        def nearly_all(m):
            d = m.derived()
            m.searched[:] = d['free']
            c = m.cell((3.0, 2.0))
            m.searched[c[0] - 6:c[0] + 6, c[1] - 6:c[1] + 6] = False    # a 1.2 m square left: a patch
            w = m.cell((5.85, 2.0))
            m.searched[w[0]:w[0] + 2, w[1] - 15:w[1] + 15] = False      # a 0.2 m strip along the wall: not one
        m = room_map(nearly_all)
        patches, labels = m.search_patches()
        self.assertEqual(len(patches), 1, patches)
        self.assertAlmostEqual(patches[0]['centroid'][0], 3.0, delta=0.3)
        self.assertGreater(patches[0]['area_m2'], ex.PATCH_MIN_M2)

    def test_frontier_fragments_into_one_unknown_area_are_one_region(self):
        m = room_map()
        regions = m.frontier_regions()
        fronts = m.frontiers()
        self.assertLessEqual(len(regions), max(1, len(fronts)))
        for r in regions:
            self.assertLessEqual(r['unseen_m2'], ex.UNSEEN_MAX_M2)
            self.assertTrue(r['frontiers'])


if __name__ == '__main__':
    unittest.main()
