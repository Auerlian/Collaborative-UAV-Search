"""The exploration mission (explore_runner.py) on a simulated fleet: no ROS, no Gazebo.

The simulator flies each goal in a straight line at the commanded speed, gives the runner a lidar scan every 2 s
and the OctoMap cells they add, and makes detector boxes for targets the camera sees (in range, in the field of
view, not behind a wall). The runner knows only the number of targets.
"""
import math
import unittest

import numpy as np

import exploration as ex
from explore_runner import ExploreRunner

CAMERA = {'K': [467.74, 0, 320, 0, 467.74, 240, 0, 0, 1], 'mount_xyz_rpy': [0.2, 0, -0.02, 0, 0.35, 0],
          'resolution': {'width': 640, 'height': 480}}
WALLS = [(-0.05, -0.05, 12.05, 0.05), (-0.05, 3.95, 12.05, 4.05), (-0.05, -0.05, 0.05, 4.05),
         (11.95, -0.05, 12.05, 4.05), (5.95, -0.05, 6.05, 1.5), (5.95, 2.5, 6.05, 4.05)]


def ray_box(o, d, b):
    """Distance along a ray to an axis-aligned box (slab method), or None."""
    t0, t1 = -math.inf, math.inf
    for k, (lo, hi) in enumerate(((b[0], b[2]), (b[1], b[3]))):
        if abs(d[k]) < 1e-12:
            if not lo <= o[k] <= hi:
                return None
            continue
        a, c = (lo - o[k]) / d[k], (hi - o[k]) / d[k]
        t0, t1 = max(t0, min(a, c)), min(t1, max(a, c))
    return t0 if t1 >= max(t0, 0.0) and t0 > 0 else None


class Sim:
    def __init__(self, targets, starts, walls=WALLS, fake_cells=()):
        self.walls, self.targets = walls, targets
        self.fake_cells = list(fake_cells)        # OctoMap cells with nothing there (jambs mapped too wide)
        self.pos = {u: [x, y, 0.0, 0.0] for u, (x, y) in starts.items()}   # x, y, z, yaw
        self.goal, self.result = {}, {}
        self.mapped = set()
        self.t = 0.0
        self.sent = []          # (uav, xy, seen_free_at_send)
        self.legs = []          # (uav, from xy, to xyz, max speed)

    # transport
    def pose(self, u):
        x, y, z, yaw = self.pos[u]
        return (x, y, z), (0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)), int(self.t * 1e9), 0.05

    def camera_age(self, u):
        return 0.1

    def tilt_deg(self, u):
        return 0.0

    def send_goal(self, u, xyz, yaw=None, direct=False, max_speed=0.0):
        self.goal[u] = (xyz, yaw, max_speed or 0.5)
        self.result[u] = None
        self.sent.append((u, xyz[:2]))
        self.legs.append((u, tuple(self.pos[u][:2]), tuple(xyz), max_speed))

    def goal_result(self, u):
        r = self.result.get(u)
        self.result[u] = None
        return r

    def cancel(self, u):
        if u in self.goal:
            self.goal.pop(u)
            self.result[u] = 'CANCELED'

    def land(self, u):
        self.goal.pop(u, None)
        self.pos[u][2] = 0.0

    # world
    def first_hit(self, o, a, far=10.0):
        d = (math.cos(a), math.sin(a))
        hits = [t for b in self.walls if (t := ray_box(o, d, b)) is not None]
        t = min(hits, default=None)
        return None if t is None or t > far else t

    def scan(self, u):
        return self.scan_from(self.pos[u][:2])

    def scan_from(self, xy):
        x, y = xy
        pts = []
        for k in range(240):
            a = 2 * math.pi * k / 240
            t = self.first_hit((x, y), a)
            if t is not None:
                px, py = x + t * math.cos(a), y + t * math.sin(a)
                pts.append((px, py, 1.15))
                self.mapped.add((math.floor(px / 0.2) * 0.2 + 0.1, math.floor(py / 0.2) * 0.2 + 0.1))
        return pts

    def octomap(self):
        return [(x, y, z) for x, y in self.mapped for z in (0.7, 1.1, 1.5)] + self.fake_cells

    def detections(self, u):
        x, y, z, yaw = self.pos[u]
        if z < 1.0:
            return []
        boxes = []
        for tx, ty in self.targets:
            dx, dy = tx - x, ty - y
            r = math.hypot(dx, dy)
            rel = (math.atan2(dy, dx) - yaw + math.pi) % (2 * math.pi) - math.pi
            if not 1.4 <= r <= 4.0 or abs(rel) > 0.5:
                continue
            hit = self.first_hit((x, y), math.atan2(dy, dx))
            if hit is not None and hit < r:
                continue
            u_px, v_px = project((tx, ty), (x, y, z, yaw))
            _, v_top = project((tx, ty), (x, y, z, yaw), height=0.43)
            boxes.append({'x1': u_px - 8, 'x2': u_px + 8, 'y1': v_top, 'y2': v_px, 'confidence': 0.85})
        return boxes

    def step(self, dt):
        self.t += dt
        for u, (xyz, yaw, speed) in list(self.goal.items()):
            p = self.pos[u]
            p[2] = 1.15
            dx, dy = xyz[0] - p[0], xyz[1] - p[1]
            d = math.hypot(dx, dy)
            move = speed * dt
            if d > 1e-6:
                p[3] = math.atan2(dy, dx) if yaw is None else p[3]
            if d <= move:
                p[0], p[1] = xyz[0], xyz[1]
                if yaw is not None:
                    p[3] = yaw
                del self.goal[u]
                self.result[u] = 'SUCCEEDED'
            else:
                p[0] += dx / d * move
                p[1] += dy / d * move


def project(point, pose, height=0.0):
    """Pixel of a point (on the floor, or `height` above it) in the drone camera (as TargetMap.floor_point inverts)."""
    x, y, z, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    cam = np.array([x, y, z + 0.24]) + np.array([c * 0.2, s * 0.2, -0.02])
    d = np.array([point[0], point[1], height]) - cam
    d = np.array([c * d[0] + s * d[1], -s * d[0] + c * d[1], d[2]])
    p = 0.35
    d = np.array([math.cos(p) * d[0] - math.sin(p) * d[2], d[1], math.sin(p) * d[0] + math.cos(p) * d[2]])
    return 320 - 467.74 * d[1] / d[0], 240 - 467.74 * d[2] / d[0]


def fly(runner, sim, seconds, dt=0.5, check_goals=None, each=None):
    clock = {'t': 0.0}
    runner.clock = lambda: clock['t']
    runner.t0 = 0.0
    for k in range(int(seconds / dt)):
        clock['t'] += dt
        sim.step(dt)
        for u in runner.drones:
            if k % 4 == 0:
                runner.on_scan(sim.pos[u][:2], sim.scan(u))
            boxes = sim.detections(u)
            if boxes:
                x, y, z, yaw = sim.pos[u]
                runner.on_detections(u, sim.t, (x, y, z, yaw), boxes, 640, 480)
        if k % 4 == 0:
            runner.on_octomap(sim.octomap())
        sent = len(sim.sent)
        runner.tick()
        if check_goals is not None:
            for u, xy in sim.sent[sent:]:
                check_goals(u, xy)
        if each is not None:
            each()
        if runner.finished:
            return clock['t']
    return None


class ExploreRunnerTest(unittest.TestCase):
    def make(self, targets, full_search=False, **sim_args):
        starts = {'drone1': (1.0, 1.5), 'drone2': (1.0, 2.5)}
        sim = Sim(targets, starts, **sim_args)
        runner = ExploreRunner(list(starts), sim, run_id='test', targets_total=len(targets), full_search=full_search)
        runner.set_camera(CAMERA)
        return runner, sim

    def test_the_fleet_finds_every_target_then_all_land_where_they_are(self):
        runner, sim = self.make([(4.5, 0.8), (10.0, 3.2)])

        def only_seen(u, xy):     # every goal is in space the drones have seen empty
            c = runner.map.cell(xy)
            self.assertTrue(runner.map.inside(c) and runner.map.derived()['free'][c], f'{u} sent to unseen {xy}')
        end = fly(runner, sim, 1500, check_goals=only_seen)
        self.assertIsNotNone(end, f'mission did not finish: {runner.notes[-5:]}')
        summary = runner.summary()
        self.assertEqual(summary['targets']['found_count'], 2)
        self.assertEqual(summary['phase'], 'done')
        for u, p in sim.pos.items():
            self.assertEqual(p[2], 0.0, f'{u} landed')              # where it was: no flight home (human-run tests)
        self.assertEqual(summary['t'], summary['time_all_found_s'], 'the timer stopped at the last confirmation')
        self.assertFalse(any('returning to base' in n['note'] for n in runner.notes))
        found = sorted(tuple(t['xy']) for t in summary['targets']['found'])
        for (fx, fy), (tx, ty) in zip(found, sorted([(4.5, 0.8), (10.0, 3.2)])):
            self.assertLess(math.hypot(fx - tx, fy - ty), 0.6)

    def test_a_sighting_outside_the_mapped_space_never_counts(self):
        runner, sim = self.make([(10.5, 3.5)])   # the only real target is out of sight in the second room
        fly(runner, sim, 3)                       # take off and map the first room
        outside = (4.0, -1.5)                     # beyond the outer wall at y = 0
        pose = tuple(sim.pos['drone1'])
        for k in range(6):
            here = (pose[0] + 0.5 * k, pose[1], 1.15, -1.2)
            u, v = project(outside, here)
            _, top = project(outside, here, height=0.43)
            runner.on_detections('drone1', 10.0 + k, here,
                                 [{'x1': u - 8, 'x2': u + 8, 'y1': top, 'y2': v, 'confidence': 0.9}], 640, 480)
        self.assertEqual(runner.targets.summary()['found_count'], 0)

    def test_full_search_covers_the_building_before_going_home(self):
        runner, sim = self.make([(4.5, 0.8)], full_search=True)
        end = fly(runner, sim, 2500)
        self.assertIsNotNone(end, f'mission did not finish: {runner.notes[-5:]}')
        stats = runner.summary()['explore']
        self.assertGreater(stats['explored_m2'], 0.85 * 46)     # two 6 x 4 m rooms less the walls
        self.assertGreater(stats['searched_m2'], 0.8 * stats['explored_m2'])
        self.assertIn('nothing left to explore or search', ' '.join(n['note'] for n in runner.notes))

    def test_a_frontier_no_drone_can_reach_is_looked_at_from_closer_before_the_mission_ends(self):
        # The doorway is really 0.7 m wide: the lidar sees through it, but an X500 (0.78 m) cannot pass. The drones
        # must not just stop: one looks at it from the nearest safe place, nobody tries to fly through, and only
        # then does the mission end.
        walls = WALLS + [(5.95, 1.5, 6.05, 1.65), (5.95, 2.35, 6.05, 2.5)]
        runner, sim = self.make([(10.0, 3.2)], walls=walls)
        crossed = []
        end = fly(runner, sim, 1500, each=lambda: crossed.extend(u for u, p in sim.pos.items() if 5.8 < p[0] < 6.2))
        self.assertIsNotNone(end, f'mission did not finish: {runner.notes[-5:]}')
        self.assertFalse(crossed, 'a drone flew into the 0.7 m gap')
        self.assertTrue(any('from closer' in h['title'] and h['kind'] == 'explore' for h in runner.history))
        notes = ' '.join(n['note'] for n in runner.notes)
        self.assertIn('frontiers no drone can reach', notes)
        for u, p in sim.pos.items():
            self.assertLess(math.dist(p[:2], runner.drones[u].home), 0.5, f'{u} landed away from home')

    def test_no_route_home_is_retried_then_the_drone_lands_as_near_base_as_it_can(self):
        runner, sim = self.make([(10.5, 3.5)])
        fly(runner, sim, 20)                                   # airborne, mapping the first room
        for d in runner.drones.values():
            d.home = (-3.0, 2.0)                               # outside the west wall: no route there
        runner.phase = 'search'
        runner.targets_total = 0                               # "all found": go home now
        end = fly(runner, sim, 200)
        self.assertIsNotNone(end, f'mission did not finish: {runner.notes[-5:]}')
        notes = [n for n in runner.notes if 'no route home yet' in n['note'] or 'from base' in n['note']]
        self.assertTrue(any('no route home yet' in n['note'] for n in notes), runner.notes[-8:])
        landed = [n for n in notes if 'from base' in n['note']]
        self.assertTrue(landed, runner.notes[-8:])
        self.assertGreaterEqual(landed[0]['t'] - notes[0]['t'], 30.0 - 2.5)
        self.assertGreater(math.dist(sim.pos['drone1'][:2], sim.pos['drone2'][:2]), 0.9, 'landed on top of each other')
        for u, p in sim.pos.items():
            self.assertLess(p[0], 1.6, f'{u} should have flown as near base as it could before landing')
            self.assertEqual(p[2], 0.0)

    def test_no_goal_next_to_a_flying_teammate(self):
        # Small-building run, 1 Dec: a goal 0.4 m from a hovering teammate, then a leg straight through its spot.
        starts = {'drone1': (1.0, 1.0), 'drone2': (1.6, 1.0)}
        sim = Sim([], starts)
        runner = ExploreRunner(list(starts), sim, run_id='test', targets_total=1)
        for u, (x, y) in starts.items():
            d = runner.drones[u]
            d.airborne, d.last_xyz = True, (x, y, 1.15)
        exclude = runner._excluded(runner.drones['drone1'], 0.0)
        self.assertTrue(exclude((1.8, 1.4)), 'a goal 0.45 m from a flying teammate')
        self.assertFalse(exclude((4.0, 3.0)))
        runner.drones['drone2'].crashed = 'down'
        exclude = runner._excluded(runner.drones['drone1'], 0.0)
        self.assertFalse(exclude((2.9, 1.0)), 'a downed drone is kept away from as a crash site, not a teammate')

    def test_two_drones_never_meet_head_on_in_a_corridor(self):
        # Two rooms joined by a 6 m corridor 2 m wide: too narrow for two drones to pass (Gazebo run 092205).
        walls = [(-0.05, -0.05, 4.05, 0.05), (-0.05, 3.95, 4.05, 4.05), (-0.05, -0.05, 0.05, 4.05),
                 (3.95, -0.05, 4.05, 1.0), (3.95, 3.0, 4.05, 4.05),
                 (4.0, 0.95, 10.0, 1.05), (4.0, 2.95, 10.0, 3.05),
                 (9.95, -0.05, 10.05, 1.0), (9.95, 3.0, 10.05, 4.05), (9.95, -0.05, 14.05, 0.05),
                 (9.95, 3.95, 14.05, 4.05), (13.95, -0.05, 14.05, 4.05)]
        starts = {'drone1': (2.0, 2.0), 'drone2': (12.0, 2.0)}
        sim = Sim([], starts, walls=walls)
        runner = ExploreRunner(list(starts), sim, run_id='test', targets_total=1)
        runner.set_camera(CAMERA)
        for xy in ((2.0, 2.0), (5.0, 2.0), (7.0, 2.0), (9.0, 2.0), (12.0, 2.0), (2.0, 3.2), (12.0, 0.8)):
            runner.on_scan(xy, sim.scan_from(xy))
            runner.map.add_body(xy)
        runner.on_octomap(sim.octomap())
        from explore_runner import Goal
        for u, p in sim.pos.items():
            p[2] = 1.15
            d = runner.drones[u]
            d.airborne, d.home = True, tuple(p[:2])
        runner.tick()
        a = Goal('a', 'search', (12.5, 3.0), 0.0, title='Search far room')
        b = Goal('b', 'search', (1.5, 1.0), 0.0, title='Search far room')
        runner._start(runner.drones['drone1'], a, 0.0, sim.pose('drone1'))
        runner._start(runner.drones['drone2'], b, 0.0, sim.pose('drone2'))
        self.assertTrue(any(runner.drones['drone1'].single), 'the corridor should be single file')
        both = []

        def corridor():
            inside = [u for u, p in sim.pos.items() if 4.3 < p[0] < 9.7]
            if len(inside) == 2:
                both.append((sim.t, [tuple(round(v, 1) for v in sim.pos[u][:2]) for u in inside]))
        fly(runner, sim, 150, each=corridor)
        self.assertFalse(both, f'both drones in the corridor: {both[:3]}')
        done = {h['task'] for h in runner.history if h['status'] == 'completed'}
        self.assertTrue({'a', 'b'} <= done, runner.notes[-6:])
        self.assertTrue(any('waiting for' in n['note'] for n in runner.notes))
        # Mission control flew the corridor (a tight space, 2 m wide) and its doorways slowly.
        inside = [leg for leg in sim.legs if 4.6 < leg[2][0] < 9.4 and 1.2 < leg[2][1] < 2.8]
        self.assertTrue(inside)
        for u, a, b, speed in inside:
            self.assertLessEqual(speed, ex.RISK_SPEED_MPS[2] + 1e-9, f'{u} flew {a}->{b[:2]} at {speed} m/s')


class PowerSim(Sim):
    """The simulated fleet, where Mission Control can cut a drone's power: it drops to the floor and stays there."""
    def cut_power(self, u):
        self.goal.pop(u, None)
        self.dead = getattr(self, 'dead', set()) | {u}
        self.pos[u][2] = 0.05

    def step(self, dt):
        super().step(dt)
        for u in getattr(self, 'dead', set()):
            self.pos[u][2] = 0.05


class DroneControlsTest(unittest.TestCase):
    """Mission Control's buttons on the drone page: Home, Launch, Crash and Kidnap (ExploreRunner.command)."""

    def test_home_launch_crash_and_kidnap(self):
        starts = {'drone1': (1.0, 1.5), 'drone2': (1.0, 2.5), 'drone3': (1.5, 2.0)}
        sim = PowerSim([(10.0, 3.2), (4.5, 0.8), (11.0, 0.6)], starts)
        runner = ExploreRunner(list(starts), sim, run_id='controls', targets_total=4)
        runner.set_camera(CAMERA)
        fly(runner, sim, 30)
        d1, d2 = runner.drones['drone1'], runner.drones['drone2']
        self.assertFalse(runner.command('drone2', 'launch')[0], 'launch is for a drone on the ground')
        self.assertTrue(runner.command('drone2', 'home')[0])
        clock = runner.clock()
        for _ in range(400):                              # until it is home and landed
            if d2.done:
                break
            fly_more(runner, sim, 0.5)
        self.assertTrue(d2.done and d2.landed and sim.pos['drone2'][2] == 0.0, runner.notes[-5:])
        self.assertTrue(any(not d.done for d in runner.drones.values()), 'the others carry on')
        self.assertFalse(runner.command('drone2', 'home')[0])
        self.assertTrue(runner.command('drone2', 'launch')[0])
        for _ in range(240):
            if d2.airborne and sim.pos['drone2'][2] > 1.0 and not d2.landed:
                break
            fly_more(runner, sim, 0.5)
        self.assertTrue(d2.airborne and not d2.landed and not d2.done, runner.notes[-5:])
        self.assertTrue(runner.command('drone1', 'crash')[0])
        for _ in range(120):
            if d1.crashed:
                break
            fly_more(runner, sim, 0.5)
        self.assertTrue(d1.crashed, runner.notes[-5:])
        self.assertTrue(any('after Mission Control cut its power' in n['note'] for n in runner.notes))
        self.assertFalse(runner.command('drone1', 'launch')[0], 'a crashed drone is not relaunched')
        self.assertFalse(runner.command('drone1', 'crash')[0])
        self.assertTrue(runner.command('drone3', 'kidnap', {'xy': [9.0, 2.0]})[0])
        self.assertTrue(any('moved by Mission Control to (9.0, 2.0)' in n['note'] for n in runner.notes))
        self.assertFalse(runner.command('drone3', 'dance')[0])
        self.assertTrue(clock < runner.clock())


class KidnapSim(PowerSim):
    """PX4's own estimate follows the drone; SLAM (pose) does not see a kidnap until it relocalises."""
    def __init__(self, *a, **k):
        super().__init__(*a, **k)
        self.px4_offset = {u: [0.0, 0.0] for u in self.pos}

    def px4_xy(self, u):
        x, y = self.pos[u][:2]
        return x + self.px4_offset[u][0], y + self.px4_offset[u][1], 0.0

    def kidnap(self, u, dx, dy):
        self.px4_offset[u][0] += dx
        self.px4_offset[u][1] += dy


class KidnapTest(unittest.TestCase):
    def test_a_kidnapped_drone_is_landed_until_slam_relocalises(self):
        starts = {'drone1': (1.0, 1.5), 'drone2': (1.0, 2.5)}
        sim = KidnapSim([(10.0, 3.2), (4.5, 0.8)], starts)
        runner = ExploreRunner(list(starts), sim, run_id='kidnap', targets_total=3)
        runner.set_camera(CAMERA)
        fly(runner, sim, 30)
        d2 = runner.drones['drone2']
        self.assertFalse(any('localisation lost' in n['note'] for n in runner.notes), 'no false alarm in normal flight')
        sim.kidnap('drone2', 8.0, 0.0)
        for _ in range(8):
            fly_more(runner, sim, 0.5)
        self.assertTrue(d2.loc_lost and d2.landed and d2.done, runner.notes[-4:])
        self.assertTrue(any('localisation lost' in n['note'] for n in runner.notes))
        self.assertFalse(runner.command('drone2', 'launch')[0], 'SLAM has not relocalised')
        self.assertFalse(runner.drones['drone1'].done, 'the other drone carries on')
        sim.pos['drone2'][0] += 8.0                        # SLAM catches up: it relocalises
        sim.px4_offset['drone2'][0] -= 8.0
        fly_more(runner, sim, 0.5)
        self.assertFalse(d2.loc_lost['relocalised'], 'one agreeing sample is not enough')
        for _ in range(8):
            fly_more(runner, sim, 0.5)
        self.assertTrue(any('relocalised' in n['note'] and 'checked by position' in n['note'] for n in runner.notes),
                        runner.notes[-3:])
        self.assertTrue(runner.command('drone2', 'launch')[0])

    def kidnapped(self):
        starts = {'drone1': (1.0, 1.5), 'drone2': (1.0, 2.5)}
        sim = KidnapSim([(10.0, 3.2), (4.5, 0.8)], starts)
        runner = ExploreRunner(list(starts), sim, run_id='kidnap', targets_total=3)
        runner.set_camera(CAMERA)
        fly(runner, sim, 30)
        return sim, runner, runner.drones['drone2']

    def test_slam_that_runs_away_while_px4_stays_lands_the_drone_but_a_loop_closure_does_not(self):
        sim, runner, d2 = self.kidnapped()
        sim.pos['drone2'][0] += 1.0                         # a loop closure moves SLAM's pose 1 m at once
        sim.px4_offset['drone2'][0] -= 1.0
        for _ in range(10):
            fly_more(runner, sim, 0.5)
        self.assertIsNone(d2.loc_lost, runner.notes[-3:])
        for _ in range(8):                                  # SLAM runs off at 2 m/s on its own (seed 111, 5 Dec)
            sim.pos['drone2'][1] += 1.0
            sim.px4_offset['drone2'][1] -= 1.0
            fly_more(runner, sim, 0.5)
        self.assertTrue(d2.loc_lost and d2.loc_lost['cause'] == 'slam' and d2.landed, runner.notes[-3:])
        self.assertTrue(any('SLAM has diverged' in n['note'] for n in runner.notes))

    def test_slam_jumping_the_wrong_way_is_not_relocalised_and_gives_up_after_a_time(self):
        sim, runner, d2 = self.kidnapped()
        sim.kidnap('drone2', 8.0, 0.0)
        for _ in range(8):
            fly_more(runner, sim, 0.5)
        self.assertIsNotNone(d2.loc_lost['rotation'], 'the frames\' rotation was fitted in flight')
        sim.pos['drone2'][0] -= 8.0                        # SLAM jumps 8 m, but the wrong way
        sim.px4_offset['drone2'][0] += 8.0
        for _ in range(10):
            fly_more(runner, sim, 0.5)
        self.assertFalse(d2.loc_lost['relocalised'], 'as far as PX4 moved, but not where it moved')
        self.assertFalse(runner.command('drone2', 'launch')[0])
        t = runner.clock() + 200.0
        runner.clock = lambda: t
        runner.tick()
        self.assertEqual(d2.loc_lost['state'], 'unresolved')
        self.assertTrue(any('unresolved' in n['note'] for n in runner.notes))
        self.assertEqual(runner.summary()['drones']['drone2']['loc_state']['state'], 'unresolved')

    def test_a_lost_drone_s_sightings_are_kept_out(self):
        sim, runner, d2 = self.kidnapped()
        sim.kidnap('drone2', 8.0, 0.0)
        for _ in range(8):
            fly_more(runner, sim, 0.5)
        runner.on_detections('drone2', runner.now(), (1.0, 2.5, 1.15, 0.0), [{'x1': 300, 'x2': 340, 'y1': 300,
                                                                                'y2': 400, 'confidence': 0.9}], 640, 480)
        self.assertEqual(runner.targets.counts.get('drone localisation lost'), 1)

class FurnitureTaskTest(unittest.TestCase):
    def test_with_the_floor_searched_each_piece_of_furniture_is_a_task(self):
        from test_task_allocation import surfaces_world
        runner = ExploreRunner(['drone1'], Sim([], {'drone1': (3.4, 2.6)}), run_id='furniture', targets_total=1)
        m = surfaces_world()
        for x in np.arange(1.4, 4.0, 0.6):
            for y in np.arange(1.8, 3.0, 0.6):
                m.add_body((x, y), radius=0.6)
        m.searched[:] = True                                 # every floor cell searched
        runner.map = m
        drone = runner.drones['drone1']
        fields = {'drone1': m.costs_from((3.4, 2.6))}
        tasks = runner._candidates([drone], fields, None, 10.0)
        titles = sorted(t['title'] for t in tasks if t.get('feature'))
        self.assertEqual(titles, ['Look under table 0.8 m', 'Search top of low furniture 0.6 m'], titles)
        self.assertTrue(all(t['kind'] == 'search' and t['value'] >= 0.3 for t in tasks if t.get('feature')))


class AllFoundTest(unittest.TestCase):
    def test_when_every_target_is_found_the_timer_stops_and_all_land_where_they_are(self):
        starts = {'drone1': (1.0, 1.5), 'drone2': (1.0, 2.5)}
        sim = KidnapSim([(10.0, 3.2), (4.5, 0.8)], starts)
        runner = ExploreRunner(list(starts), sim, run_id='all-found', targets_total=3)
        runner.set_camera(CAMERA)
        fly(runner, sim, 30)
        where = {u: tuple(sim.pos[u][:2]) for u in starts}
        t_found = runner.now()
        runner._all_found_at(t_found)                     # the third confirmation (on_detections)
        for _ in range(6):
            fly_more(runner, sim, 0.5)
        for d in runner.drones.values():
            self.assertTrue(d.landed and d.done and d.goal is None, d.id)
            self.assertLess(math.dist(where[d.id], sim.pos[d.id][:2]), 0.5, 'landed where it was, not at base')
        self.assertTrue(runner.finished)
        summary = runner.summary()
        self.assertEqual(summary['t'], t_found, 'the timer stopped at the last confirmation')
        self.assertEqual(summary['time_all_found_s'], t_found)
        self.assertGreater(runner.now(), t_found + 2.0)
        self.assertFalse(any('returning to base' in n['note'] for n in runner.notes))


class VerifyTimingTest(unittest.TestCase):
    """Live seed 131 hard, 5 Dec: a verify look's frame came back 0.1 s after the look was judged, and a real target
    was written off. Frames count by when they were taken; a look is judged VERIFY_LATE_S after it ends."""

    def setup(self):
        from explore_runner import Goal
        starts = {'drone1': (1.0, 1.5), 'drone2': (1.0, 2.5)}
        sim = Sim([(4.5, 0.8)], starts)
        runner = ExploreRunner(list(starts), sim, run_id='verify', targets_total=2)
        runner.set_camera(CAMERA)
        fly(runner, sim, 3)
        self.box(runner, 'drone1', 4.0, (1.5, 0.8, 1.15, 0.0))           # in passing: a candidate, not confirmed
        target = runner.targets.targets[0]
        self.assertFalse(target['confirmed'])
        drone = runner.drones['drone2']
        drone.goal = Goal(f'confirm-{target["id"]}', 'confirm', (2.3, 0.8), 0.0, title='Verify target',
                          target=target['id'])
        runner._arrived(drone, 10.0)                                      # the look: 10.0 - 15.0
        runner._goal_done(drone, 15.0)
        return runner, target

    @staticmethod
    def box(runner, uav, stamp, pose, now=None):
        u, v = project((4.5, 0.8), pose)
        _, top = project((4.5, 0.8), pose, height=0.43)
        runner.clock = lambda: now if now is not None else stamp
        runner.on_detections(uav, stamp, pose, [{'x1': u - 8, 'x2': u + 8, 'y1': top, 'y2': v, 'confidence': 0.9}],
                             640, 480)

    def test_frames_taken_in_the_look_confirm_however_late_they_arrive(self):
        runner, target = self.setup()
        here = (2.3, 0.8, 1.15, 0.0)
        for stamp in (12.0, 14.5):                                        # taken during the look ...
            self.box(runner, 'drone2', stamp, here, now=16.0)             # ... returned after it ended
        self.assertTrue(target['confirmed'])
        runner._judge_verifies(20.0)
        self.assertFalse(any('not counted' in n['note'] for n in runner.notes))

    def test_a_look_that_sees_nothing_is_written_off_only_after_the_late_frames(self):
        runner, target = self.setup()
        runner._judge_verifies(18.0)
        self.assertFalse(any('not counted' in n['note'] for n in runner.notes), 'still waiting for late frames')
        runner._judge_verifies(15.0 + 5.1)
        self.assertTrue(any('not seen in its verify look' in n['note'] for n in runner.notes))
        self.box(runner, 'drone1', 25.0, (2.0, 0.8, 1.15, 0.0))           # sighted again later
        self.assertEqual(runner.verify_tries.get(target['id']), 0, 'it gets another look')
        self.assertTrue(any('gets another look' in n['note'] for n in runner.notes))

    def test_frames_just_after_the_look_count_only_at_the_verify_point(self):
        # 5 Dec: no frames in the 5 s look, three at 0.9 just after it, from the verify point.
        runner, target = self.setup()
        self.box(runner, 'drone2', 16.0, (3.6, 0.8, 1.15, 0.0), now=19.0)     # 1.3 m on: moving away, not the look
        self.assertFalse(target['confirmed'])
        for stamp in (15.8, 16.9):                                            # still at the verify point
            self.box(runner, 'drone2', stamp, (2.4, 0.9, 1.15, 0.0), now=19.0)
        self.assertTrue(target['confirmed'])

    def test_a_look_waits_for_frames_not_seconds(self):
        from explore_runner import Goal, VERIFY_FRAMES, VERIFY_LOOK_MAX_S
        runner, target = self.setup()
        drone = runner.drones['drone2']
        drone.goal = Goal('confirm-x', 'confirm', (2.3, 0.8), 0.0, title='Verify target', target=target['id'])
        runner._arrived(drone, 30.0)
        self.assertEqual(drone.hover_until, 30.0 + VERIFY_LOOK_MAX_S)
        here = (2.3, 0.8, 1.15, 0.0)
        runner.clock = lambda: 40.0
        for k in range(VERIFY_FRAMES - 1):                                   # empty frames from the point
            runner.on_detections('drone2', 31.0 + k, here, [], 640, 480)
        self.assertFalse(runner._look_done(drone), 'still waiting for frames, not for seconds')
        runner.on_detections('drone2', 34.0, (3.9, 0.8, 1.15, 0.0), [], 640, 480)   # not at the point
        self.assertFalse(runner._look_done(drone))
        runner.on_detections('drone2', 35.0, here, [], 640, 480)
        self.assertTrue(runner._look_done(drone), f'{VERIFY_FRAMES} frames from the point are back')

    def test_on_a_fast_machine_frames_taken_while_turning_or_settling_do_not_end_the_look(self):
        # A higher real-time factor brings ~1.5 frames per sim second instead of ~0.2: three can come back while the
        # drone is still turning to face the candidate, and the look ended before it was ever in view.
        from explore_runner import Goal, VERIFY_FRAMES
        runner, target = self.setup()
        drone = runner.drones['drone2']
        drone.goal = Goal('confirm-x', 'confirm', (2.3, 0.8), 0.0, title='Verify target', target=target['id'])
        runner._arrived(drone, 30.0)
        runner.clock = lambda: 40.0
        for k in range(VERIFY_FRAMES):                                       # just arrived: not settled
            runner.on_detections('drone2', 30.2 + 0.25 * k, (2.3, 0.8, 1.15, 0.0), [], 640, 480)
        for k in range(VERIFY_FRAMES):                                       # still turning: 60 degrees off
            runner.on_detections('drone2', 31.2 + 0.5 * k, (2.3, 0.8, 1.15, math.radians(60)), [], 640, 480)
        self.assertFalse(runner._look_done(drone), 'none of those frames could have seen the candidate')
        for k in range(VERIFY_FRAMES):                                       # settled, facing it
            runner.on_detections('drone2', 33.0 + 0.5 * k, (2.3, 0.8, 1.15, math.radians(5)), [], 640, 480)
        self.assertTrue(runner._look_done(drone))

    def test_a_look_ends_as_soon_as_its_target_is_confirmed(self):
        from explore_runner import Goal
        runner, target = self.setup()
        drone = runner.drones['drone2']
        drone.goal = Goal('confirm-x', 'confirm', (2.3, 0.8), 0.0, title='Verify target', target=target['id'])
        runner._arrived(drone, 30.0)
        self.box(runner, 'drone2', 31.0, (2.3, 0.8, 1.15, 0.0), now=32.0)     # one clear frame (0.9)
        self.assertTrue(target['confirmed'] and runner._look_done(drone))

    def test_a_verify_goes_back_to_where_the_target_was_seen_most_clearly(self):
        # 5 Dec: a figure in a bath, seen at 0.90 from 1.67 m in passing, was behind the rim from the 1.8 m ring.
        runner, target = self.setup()
        self.assertIsNotNone(target.get('best_view'))
        drone = runner.drones['drone2']
        runner.verify_tries.clear()
        runner.drones['drone1'].last_xyz = (5.0, 3.2, 1.15)              # the drone that saw it has flown on
        runner.transport.pos['drone1'][:2] = [5.0, 3.2]
        pose = runner.transport.pose('drone2')
        field = runner.map.costs_from(pose[0][:2])
        goal = runner._confirm_task(drone, field, runner._excluded(drone, 40.0))
        self.assertIsNotNone(goal)
        self.assertLess(math.dist(goal.xy, target['best_view']), 1e-6, (goal.xy, target['best_view']))

    def test_a_frame_taken_before_the_drone_reached_the_verify_point_does_not_count(self):
        runner, target = self.setup()
        for stamp in (8.0, 9.0):
            self.box(runner, 'drone2', stamp, (2.3, 0.8, 1.15, 0.0), now=16.0)
        self.assertFalse(target['confirmed'])


def fly_more(runner, sim, dt):
    """One more step of fly() on the clock the runner already has."""
    t = runner.clock() + dt
    runner.clock = lambda: t
    sim.step(dt)
    k = int(round(t / dt))
    for u in runner.drones:
        if k % 4 == 0:
            runner.on_scan(sim.pos[u][:2], sim.scan(u))
    if k % 4 == 0:
        runner.on_octomap(sim.octomap())
    runner.tick()

if __name__ == '__main__':
    unittest.main()


def test_stalled_goal_waits_for_cancel_result_and_returns_frontier():
    from explore_runner import Goal

    sim = Sim([], {'drone1': (0, 0)})
    runner = ExploreRunner(['drone1'], sim, run_id='progress', targets_total=1)
    drone = runner.drones['drone1']
    drone.goal = Goal('frontier-1', 'explore', (4.0, 0.0), title='Explore frontier')
    drone.points, drone.narrow, drone.single = [(4.0, 0.0)], [False], [False]
    drone.in_flight, drone.sent_at, drone.leg_limit = True, 0.0, 100.0
    drone.progress_distance, drone.altitude = 4.0, 1.15
    sim.pos['drone1'][2] = 1.15
    for t in (1.0, 2.0, 3.0):
        runner._advance(drone, t, sim.pose('drone1'))
    assert drone.cancelling_blocked
    assert drone.goal is not None
    runner._advance(drone, 4.0, sim.pose('drone1'))
    assert drone.goal is not None  # No replacement until the action has ended.
    sim.result['drone1'] = 'ABORTED'
    runner._advance(drone, 5.0, sim.pose('drone1'))
    assert drone.goal is None
    assert (4.0, 0.0) not in runner.map.visited_frontiers
    assert drone.skipped


def test_progress_and_stale_pose_do_not_cancel_goal():
    from explore_runner import Goal

    sim = Sim([], {'drone1': (0, 0)})
    runner = ExploreRunner(['drone1'], sim, run_id='progress', targets_total=1)
    drone = runner.drones['drone1']
    drone.goal = Goal('frontier-1', 'explore', (4.0, 0.0))
    drone.points, drone.narrow, drone.single = [(4.0, 0.0)], [False], [False]
    drone.in_flight, drone.sent_at, drone.leg_limit = True, 0.0, 100.0
    drone.progress_distance, drone.altitude = 4.0, 1.15
    sim.pos['drone1'][2] = 1.15
    for t in range(1, 6):
        sim.pos['drone1'][0] += 0.08
        runner._advance(drone, float(t), sim.pose('drone1'))
    assert not drone.cancelling_blocked
    stale = (*sim.pose('drone1')[:3], 999.0)
    for t in range(6, 12):
        runner._advance(drone, float(t), stale)
    assert not drone.cancelling_blocked


def test_investigation_standoff_respects_excluded_points():
    sim = Sim([], {'drone1': (0, 0)})
    runner = ExploreRunner(['drone1'], sim, run_id='standoff', targets_total=1)
    runner.map._ensure(np.array([[-40, -40], [40, 40]]))
    runner.map.seen[:] = True
    field = runner.map.costs_from((0.0, 0.0))
    first = runner._standoff(field, (0.0, 0.0))
    assert first is not None
    other = runner._standoff(field, (0.0, 0.0), exclude=lambda p: math.dist(p, first) < 1.0)
    assert other is not None and math.dist(other, first) >= 1.0
    assert runner._standoff(field, (0.0, 0.0), exclude=lambda p: True) is None


def ready_fleet(starts):
    sim = Sim([], starts)
    runner = ExploreRunner(list(starts), sim, run_id='tasks', targets_total=1)
    runner.map._ensure(np.array([[-40, -40], [100, 80]]))
    runner.map.seen[:] = True
    for name, drone in runner.drones.items():
        sim.pos[name][2] = 1.15
        drone.airborne = True
        drone.home = starts[name]
    return runner, sim


def test_new_search_turns_a_returning_drone_around_after_cancel():
    from explore_runner import Goal

    runner, sim = ready_fleet({'drone1': (0, 0)})
    drone = runner.drones['drone1']
    home = Goal('home-drone1', 'home', (0.5, 0.0), title='Home')
    runner._start(drone, home, 0, sim.pose(drone.id))
    runner._send(drone, 0, sim.pose(drone.id))
    runner._assign_tasks(1, {drone.id: sim.pose(drone.id)})
    assert drone.goal is home
    assert drone.switch_to.kind == 'search'
    runner._advance(drone, 1.5, sim.pose(drone.id))
    assert drone.goal is home
    runner._advance(drone, 2, sim.pose(drone.id))
    runner._advance(drone, 2.5, sim.pose(drone.id))
    assert drone.goal.kind == 'search'


def test_check_interrupts_search_and_gives_confirm_its_last_second():
    from explore_runner import Goal

    runner, sim = ready_fleet({'drone1': (0, 0), 'drone2': (0, 4)})
    search, confirm = runner.drones.values()
    search.goal = Goal('search-1', 'search', (3.0, 1.0), title='Search')
    confirm.goal = Goal('confirm-1', 'confirm', (3.0, 3.0), title='Confirm')
    confirm.observing_since, confirm.hover_until = 1.5, 4.5
    runner.incident_xy['lost'] = (5.0, 2.0)
    runner.map.add_incident((5.0, 2.0))
    runner._assign_tasks(4, {u: sim.pose(u) for u in runner.drones})
    assert search.goal.kind == 'check' and search.role == 'standard'
    assert confirm.goal.kind == 'confirm'


def test_closer_drone_waits_for_the_search_it_is_taking_over():
    from explore_runner import Goal

    runner, sim = ready_fleet({'drone1': (0, 0), 'drone2': (4, 2)})
    old, new = runner.drones.values()
    task = Goal('search-1', 'search', (6.0, 3.0), 0.0, title='Search')
    runner._start(old, task, 0, sim.pose(old.id))
    runner._send(old, 0, sim.pose(old.id))
    fields = {u: runner.map.costs_from(sim.pose(u)[0][:2]) for u in runner.drones}
    assert runner._take_over_search(new, fields[new.id], fields, 1) is task
    runner._advance(new, 1.5, sim.pose(new.id))
    assert new.goal is None
    runner._advance(old, 2, sim.pose(old.id))
    runner._advance(old, 2.5, sim.pose(old.id))
    runner._advance(new, 3, sim.pose(new.id))
    assert old.goal is None and new.goal is task


def test_role_mix_follows_work_and_rebalances_after_loss():
    runner, sim = ready_fleet({'drone1': (0, 0), 'drone2': (0, 4), 'drone3': (4, 0)})
    drones = list(runner.drones.values())
    fields = {u: runner.map.costs_from(sim.pose(u)[0][:2]) for u in runner.drones}
    runner.map.searched[:] = True
    frontiers = [{'xy': xy} for xy in ((1.0, 1.0), (4.0, 4.0), (7.0, 7.0))]
    runner._set_roles(drones, fields, frontiers)
    assert [d.role for d in drones] == ['explorer'] * 3
    runner.incident_xy['drone3'] = (4.0, 0.0)
    runner._set_roles(drones[:2], {u: fields[u] for u in ('drone1', 'drone2')}, [])
    assert [d.role for d in drones[:2]] == ['standard'] * 2


def test_a_leg_over_low_furniture_climbs_in_place_first():
    runner, sim = ready_fleet({'drone1': (0.0, 0.0)})
    drone = runner.drones['drone1']
    from explore_runner import Goal, ALTITUDE_M
    import exploration as ex
    runner.map.risk_along = lambda a, b: {'level': 1, 'kinds': ['furniture below'], 'speed': None,
                                         'altitude': ex.RAISED_ALTITUDE_M}
    drone.goal = Goal('search-1', 'search', (3.0, 0.0), None, title='Search')
    drone.points, drone.narrow, drone.single, drone.leg = [(3.0, 0.0)], [False], [False], 0
    runner._fly_leg(drone, 0.0, sim.pose('drone1'), (3.0, 0.0), None, 0.5)
    xyz = sim.goal['drone1'][0]
    assert drone.climbing and tuple(xyz[:2]) == (0.0, 0.0) and xyz[2] == ex.RAISED_ALTITUDE_M
    runner._leg_done(drone, 'SUCCEEDED', 1.0)
    assert drone.leg == 0 and not drone.climbing, 'the climb is not the leg'
    sim.pos['drone1'][2] = ex.RAISED_ALTITUDE_M
    runner._fly_leg(drone, 2.0, sim.pose('drone1'), (3.0, 0.0), None, 0.5)
    assert tuple(sim.goal['drone1'][0]) == (3.0, 0.0, ex.RAISED_ALTITUDE_M) and not drone.climbing
    assert ALTITUDE_M < ex.RAISED_ALTITUDE_M
