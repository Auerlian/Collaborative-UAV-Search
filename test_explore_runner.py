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
        self.goal.pop(u, None)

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

    def test_the_fleet_finds_every_target_then_flies_home_and_lands(self):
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
            self.assertLess(math.dist(p[:2], runner.drones[u].home), 0.5, f'{u} landed away from home')
            self.assertEqual(p[2], 0.0)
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

