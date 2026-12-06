"""Tests for mission_risk (numpy only): python3 -m unittest test_mission_risk -v"""
import math
import threading
import unittest

import numpy as np

import mission_risk as mr


def two_rooms(shrink=0, door=(25, 35)):
    """10 m x 6 m, a wall at x = 5.0-5.1 m with a 1.0 m door (y 2.5-3.5 m). shrink: the lidar's unseen strip (cells)."""
    wall = np.zeros((100, 60), bool)
    wall[0, :] = wall[-1, :] = wall[:, 0] = wall[:, -1] = True
    wall[50, :] = True
    wall[50, door[0]:door[1]] = False
    free = ~wall
    if shrink:
        free &= ~mr._dilate(wall, shrink)
    return mr.GridView((0, 0), 0.1, free, wall)


def box(w_cells, h_cells):
    wall = np.zeros((w_cells, h_cells), bool)
    wall[0, :] = wall[-1, :] = wall[:, 0] = wall[:, -1] = True
    return mr.GridView((0, 0), 0.1, ~wall, wall)


class LayoutTest(unittest.TestCase):
    def check_two_rooms(self, view):
        layout = mr.build_layout(view)
        self.assertEqual(len(layout.spaces), 2)
        self.assertEqual(len(layout.openings), 1)
        door = next(iter(layout.openings.values()))
        self.assertEqual(door.kind, 'door')
        self.assertAlmostEqual(door.width, 1.0, delta=0.11)
        self.assertAlmostEqual(door.centre[0], 5.05, delta=0.1)
        self.assertAlmostEqual(door.centre[1], 3.0, delta=0.1)
        self.assertEqual(door.normal, (1.0, 0.0))
        self.assertEqual(len(door.spaces), 2)
        self.assertNotEqual(layout.space_at((2.0, 3.0)), layout.space_at((8.0, 3.0)))
        return layout

    def test_door_splits_two_rooms(self):
        self.check_two_rooms(two_rooms())

    def test_door_found_through_the_lidar_gap_along_walls(self):
        layout = self.check_two_rooms(two_rooms(shrink=2))
        # The unseen strip along the walls is not an open edge: both rooms are fully seen.
        self.assertTrue(all(s.settled for s in layout.spaces.values()))

    def test_furniture_gap_does_not_split_a_room(self):
        view = box(60, 60)
        free = view.free.copy()
        free[20:40, 9:30] = False            # a table 0.8 m from the wall: not a wall, so not a doorway
        layout = mr.build_layout(mr.GridView((0, 0), 0.1, free, view.wall))
        self.assertEqual(len(layout.openings), 0)
        self.assertEqual(len(layout.spaces), 1)

    def test_ids_carry_over_when_the_map_grows(self):
        view = two_rooms()
        first = mr.build_layout(view)
        pad = 7
        grown = mr.GridView((-pad, -pad), 0.1, np.pad(view.free, pad), np.pad(view.wall, pad))
        again = mr.build_layout(grown, first)
        self.assertEqual(set(again.openings), set(first.openings))
        for xy in ((2.0, 3.0), (8.0, 3.0)):
            self.assertEqual(again.space_at(xy), first.space_at(xy))

    def test_hallway_and_tight_room(self):
        hall = mr.build_layout(box(102, 20))          # 10 m x 1.8 m inside
        self.assertEqual(next(iter(hall.spaces.values())).kind, 'hallway')
        small = next(iter(mr.build_layout(box(26, 26)).spaces.values()))     # 2.4 m square
        self.assertEqual(small.kind, 'room')
        self.assertTrue(small.tight)
        self.assertEqual(small.capacity, 1)
        self.assertEqual(small.clearance_m, mr.TIGHT_CLEARANCE_M)
        big = next(iter(mr.build_layout(box(62, 62)).spaces.values()))       # 6 m square
        self.assertFalse(big.tight)
        self.assertEqual(big.capacity, 3)

    def test_unseen_room_is_not_judged_tight(self):
        view = box(26, 26)
        free = view.free.copy()
        free[12:, :] = False                          # half of it not seen yet
        space = next(iter(mr.build_layout(mr.GridView((0, 0), 0.1, free, view.wall)).spaces.values()))
        self.assertFalse(space.settled)
        self.assertFalse(space.tight)

    def test_openings_on_a_path(self):
        layout = mr.build_layout(two_rooms())
        oid = next(iter(layout.openings))
        self.assertEqual(layout.openings_on([(2.0, 3.0), (8.0, 3.0)]), [oid])
        self.assertEqual(layout.openings_on([(2.0, 1.0), (2.0, 5.0)]), [])


class RulesTest(unittest.TestCase):
    def test_leg_length_follows_the_worst_risk(self):
        self.assertEqual(mr.max_leg_m([]), 3.0)
        self.assertEqual(mr.max_leg_m(['furniture below', 'doorway']), 1.0)
        self.assertEqual(mr.max_leg_m(['something new']), 1.0)


class AirlockTest(unittest.TestCase):
    def setUp(self):
        self.layout = mr.build_layout(two_rooms())
        self.oid = next(iter(self.layout.openings))
        self.door = self.layout.openings[self.oid]
        self.locks = mr.Airlocks()
        self.locks.set_openings(self.layout.openings)

    def test_one_at_a_time_and_the_queue_moves_on_when_clear(self):
        self.assertEqual(self.locks.request('a', self.oid, (3.5, 3.0), 0.0), 'cross')
        self.assertEqual(self.locks.request('b', self.oid, (3.0, 4.5), 1.0), 'wait')
        self.assertEqual(self.locks.instruction('b'), ('wait', self.oid, 1))
        self.assertEqual(self.locks.update('a', (5.5, 3.0), 3.0), [])            # in the doorway: not clear yet
        self.assertEqual(self.locks.update('a', (6.5, 3.0), 5.0), [('cleared', self.oid, 'b')])
        self.assertEqual(self.locks.instruction('b'), ('cross', self.oid))

    def test_a_check_jumps_the_queue(self):
        self.locks.request('a', self.oid, (3.5, 3.0), 0.0)
        self.locks.request('b', self.oid, (3.0, 4.5), 1.0)
        self.locks.request('c', self.oid, (7.0, 4.5), 2.0, urgent=True)
        self.assertEqual(self.locks.instruction('c'), ('wait', self.oid, 1))
        self.assertEqual(self.locks.instruction('b'), ('wait', self.oid, 2))

    def test_overdue_calls_a_check_once_and_only_the_check_breaks_the_lock(self):
        self.locks.request('a', self.oid, (3.5, 3.0), 0.0)
        self.locks.request('b', self.oid, (3.0, 4.5), 1.0)
        expected = self.locks.expected_s(self.oid)
        self.assertAlmostEqual(expected, (2 * mr.STANDOFF_M + self.door.depth + mr.CLEAR_M) / mr.SHORT_LEG_MPS
                               + mr.SETTLE_S)
        deadline = 2 * expected + mr.STALL_ALLOWANCE_S
        self.assertEqual(self.locks.overdue(deadline - 0.1), [])
        late = self.locks.overdue(deadline + 0.1)
        self.assertEqual([c.uav for c in late], ['a'])
        self.assertEqual(self.locks.overdue(deadline + 5), [])                   # once
        self.assertEqual(self.locks.checker_for(self.oid), 'b')
        self.assertEqual(self.locks.instruction('a'), ('cross', self.oid))       # still locked
        moving = self.locks.check_result(self.oid, 'moving', 40.0)
        self.assertEqual(moving['action'], 'continue')
        self.assertEqual(self.locks.overdue(41.0), [])

    def test_stuck_holder_backs_out_then_frees_the_lock(self):
        self.locks.request('a', self.oid, (3.5, 3.0), 0.0)
        self.locks.request('b', self.oid, (3.0, 4.5), 1.0)
        out = self.locks.check_result(self.oid, 'stuck', 40.0)
        self.assertEqual(out['action'], 'back out')
        self.assertLess(out['to'][0], self.door.centre[0])                       # the side it came from
        self.assertEqual(self.locks.update('a', (3.5, 3.0), 45.0), [('backed out', self.oid, 'b')])

    def test_down_holder_frees_the_lock(self):
        self.locks.request('a', self.oid, (3.5, 3.0), 0.0)
        self.locks.request('b', self.oid, (3.0, 4.5), 1.0)
        out = self.locks.check_result(self.oid, 'down', 40.0)
        self.assertEqual((out['action'], out['next']), ('released', 'b'))

    def test_wait_spot_is_in_its_own_room_clear_of_the_door_and_teammates(self):
        a_xy = (4.0, 3.0)
        spot = mr.wait_spot(self.layout, (3.6, 4.0), self.door, avoid=[a_xy])
        self.assertIsNotNone(spot)
        self.assertEqual(self.layout.space_at(spot), self.layout.space_at((3.6, 4.0)))
        self.assertGreaterEqual(math.dist(spot, self.door.centre), mr.WAIT_KEEP_CLEAR_M)
        self.assertGreaterEqual(math.dist(spot, a_xy), mr.WAIT_APART_M)
        in_lane = abs(spot[0] - self.door.centre[0]) <= self.door.depth / 2 + mr.STANDOFF_M + 0.7 and \
            abs(spot[1] - self.door.centre[1]) <= self.door.width / 2 + mr.WAIT_LANE_M
        self.assertFalse(in_lane)
        self.assertLess(math.dist(spot, (3.6, 4.0)), 2.0)                          # nearby, not across the room

    def test_wait_spot_avoids_high_risk(self):
        view = two_rooms()
        level = np.zeros(view.shape, np.uint8)
        level[:50, 35:] = 3                                                        # the top of the left room
        layout = mr.build_layout(mr.GridView((0, 0), 0.1, view.free, view.wall, level=level))
        spot = mr.wait_spot(layout, (3.6, 4.0), layout.openings[next(iter(layout.openings))])
        self.assertLess(spot[1], 3.5)


class CrashTest(unittest.TestCase):
    def setUp(self):
        self.rc = mr.RiskControl()
        self.layout = self.rc.update_map(two_rooms())
        self.oid = next(iter(self.layout.openings))

    def test_crash_in_the_doorway_keeps_it_locked_until_the_check(self):
        self.rc.airlocks.request('a', self.oid, (3.5, 3.0), 0.0)
        self.rc.airlocks.request('b', self.oid, (3.0, 4.5), 1.0)
        out = self.rc.on_crash('a', (5.0, 3.0), 4.0)
        self.assertEqual(out['locks_held'], [self.oid])
        self.assertEqual(out['check']['suggested_checker'], 'b')
        self.assertEqual(self.rc.zones.level_at((5.0, 3.5)), 3)
        self.assertEqual(self.rc.airlocks.instruction('b'), ('wait', self.oid, 1))
        self.assertEqual(self.rc.airlocks.overdue(1e6), [])                       # frozen: no overdue Check
        done = self.rc.on_check('a', 'down', 20.0, image='check-a.jpg')
        self.assertFalse(done['relaunch'])
        self.assertEqual(done['unlocked'], [(self.oid, 'b')])
        self.assertEqual(self.rc.zones.level_at((5.0, 3.5)), 2)
        self.assertEqual(self.rc.incidents['a'].image, 'check-a.jpg')

    def test_crash_elsewhere_leaves_queues_at_once(self):
        self.rc.airlocks.request('a', self.oid, (3.5, 3.0), 0.0)
        self.rc.airlocks.request('b', self.oid, (3.0, 4.5), 1.0)
        self.rc.on_crash('b', (2.0, 5.0), 4.0)
        self.assertIsNone(self.rc.airlocks.instruction('b'))

    def test_unknown_check_looks_again_then_counts_as_down(self):
        self.rc.on_crash('a', (2.0, 2.0), 4.0)
        self.assertEqual(self.rc.on_check('a', 'unknown', 10.0)['action'], 'look again')
        last = self.rc.on_check('a', 'unknown', 15.0)
        self.assertEqual((last['action'], last['outcome']), ('done', 'down'))

    def test_overlay_marks_the_crash_site(self):
        self.rc.on_crash('a', (2.0, 2.0), 4.0)
        grid = self.rc.zones.overlay(self.layout.view)
        self.assertEqual(grid[20, 20], 3)
        self.assertEqual(grid[60, 20], 0)


class JournalTest(unittest.TestCase):
    def test_rollback_to_when_it_entered_the_room(self):
        rc = mr.RiskControl()
        layout = rc.update_map(two_rooms())
        j = rc.journal
        left = [(20, 20), (21, 20)]
        right = [(70, 20), (71, 20), (72, 20)]
        phantom = [(130, 20)]                                       # outside the building
        for t, x in ((0, 2.0), (5, 3.0), (10, 4.5), (12, 5.05), (14, 5.8), (20, 7.0), (28, 7.5)):
            j.record_pose('a', t, (x, 3.0))
        j.record_cells('a', 5, left)
        j.record_cells('a', 20, right)
        j.record_cells('a', 25, phantom)
        j.record_cells('b', 22, [(71, 20)])                         # b saw one of the cells too
        j.record_hits('a', 3, [(0.05, 3.0)])
        j.record_hits('a', 21, [(9.95, 3.0), (9.95, 3.01)])
        j.record_hits('b', 26, [(7.21, 2.51)])
        j.record_occupied(1, [(0, 30)])                             # a wall from the start
        j.record_occupied(24, [(130, 21)])                          # appeared later, no other drone hit it
        j.record_occupied(26, [(72, 25)])                           # appeared later, b's lidar hit it
        rc.on_crash('a', (7.5, 3.0), 30.0)
        out = rc.on_check('a', 'down', 40.0)
        rb = out['rollback']
        self.assertAlmostEqual(rb.since, 14.0)
        self.assertEqual(sorted(map(tuple, rb.cells['seen'].tolist())), [(70, 20), (72, 20), (130, 20)])
        keys, sx, sy, n = rb.hits
        self.assertEqual(keys.tolist(), [[99, 30]])
        self.assertEqual(int(n[0]), 2)
        self.assertAlmostEqual(sx[0], 19.9)
        self.assertEqual(rb.quarantine.tolist(), [[130, 21]])
        self.assertEqual(layout.space_at((7.5, 3.0)), layout.space_at((5.8, 3.0)))

    def test_rollback_is_capped(self):
        j = mr.ScanJournal()
        for t in range(0, 300, 10):
            j.record_pose('a', t, (2.0 + t * 0.001, 3.0))
        self.assertEqual(j.entry_time('a', 300, lambda xy: 1), 300 - mr.ROLLBACK_MAX_S)
        self.assertEqual(j.entry_time('z', 300, lambda xy: 1), 300 - mr.ROLLBACK_FALLBACK_S)

    def test_apply_rollback_to_a_map(self):
        class FakeMap:
            lock = threading.RLock()
            k0 = np.array([0, 0])
            seen = np.ones((10, 10), bool)
            searched = np.ones((10, 10), bool)
            flown = np.zeros((10, 10), bool)
            hit_x = np.full((10, 10), 10.0, np.float32)
            hit_y = np.full((10, 10), 10.0, np.float32)
            hit_n = np.full((10, 10), 4, np.int32)
            version = 0
            _derived = 'cached'
        m = FakeMap()
        rb = mr.Rollback('a', 0.0, {'seen': np.array([[1, 2], [50, 50]]), 'searched': np.empty((0, 2), np.int64)},
                         (np.array([[3, 3], [4, 4]]), np.array([5.0, 10.0]), np.array([5.0, 10.0]), np.array([2, 4])),
                         np.empty((0, 2), np.int64))
        self.assertEqual(mr.apply_rollback(m, rb), 1)
        self.assertFalse(m.seen[1, 2])
        self.assertEqual((m.hit_n[3, 3], m.hit_x[3, 3]), (2, 5.0))
        self.assertEqual((m.hit_n[4, 4], m.hit_x[4, 4]), (0, 0.0))
        self.assertIsNone(m._derived)


class RoomsAndLanesTest(unittest.TestCase):
    def test_tight_room_takes_one_drone(self):
        rooms = mr.RoomBook()
        tight = mr.Space(1, 'room', 5.0, 2.4, 2.1, True, True, 1, 0.45)
        rooms.claim('a', 1)
        self.assertFalse(rooms.may_enter('b', tight))
        self.assertTrue(rooms.may_enter('a', tight))
        rooms.release('a')
        self.assertTrue(rooms.may_enter('b', tight))

    def test_lanes_for_explorers_in_hallways(self):
        hall = mr.Space(2, 'hallway', 18.0, 10.0, 1.8, True, False, 2, 0.6)
        room = mr.Space(3, 'room', 30.0, 6.0, 5.0, True, False, 3, 0.6)
        lanes = mr.HallwayLanes(upper_lane=True)
        self.assertEqual(lanes.request('a', 'explorer', hall).altitude, mr.LANE_LOW_M)
        self.assertEqual(lanes.request('b', 'explorer', hall).altitude, mr.LANE_HIGH_M)
        self.assertIsNone(lanes.request('c', 'explorer', hall).altitude)          # both taken: single file
        self.assertEqual(lanes.request('a', 'explorer', hall).altitude, mr.LANE_LOW_M)  # keeps its lane
        self.assertIsNone(lanes.request('d', 'searcher', hall).altitude)
        self.assertIsNone(lanes.request('e', 'explorer', room).altitude)
        lanes.leave('b')
        self.assertIsNone(lanes.request('f', 'explorer', hall, hanging=True).altitude)

    def test_no_upper_lane_until_the_flight_loop_is_safe(self):
        hall = mr.Space(2, 'hallway', 18.0, 10.0, 1.8, True, False, 2, 0.6)
        lanes = mr.HallwayLanes()
        lanes.request('a', 'explorer', hall)
        self.assertIn('upper lane off', lanes.request('b', 'explorer', hall).why)
        self.assertIsNone(mr.HallwayLanes(enabled=False).request('a', 'explorer', hall).altitude)


if __name__ == '__main__':
    unittest.main()
