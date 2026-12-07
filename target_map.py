"""Targets confirmed from the chameleon detector's boxes: shared by the mission (its stopping condition) and the
live feed (Mission Control). Each box is placed on the floor from the drone's own navigation pose and the camera
mount; line of sight is checked against the drones' own SLAM OctoMap, never the true map. The true target
positions, when given, are only used to say whether a confirmed target matches one (for the demo display).
"""
from __future__ import annotations

from collections import deque
import math

import numpy as np

TARGET_MERGE_M = 1.0           # sightings closer than this (or 15% of their range, if more) are the same target
TARGET_CONFIRM = 3             # sightings needed to confirm a target ...
TARGET_VIEWS = 2               # ... from this many viewpoints (camera positions VIEW_APART_M apart) ...
VIEW_APART_M = 1.0             # Gazebo run 032640: three sightings 0.3 m apart confirmed a piece of furniture
TARGET_MIN_CONF = 0.6          # ... with this mean detector confidence
TARGET_MAX_RANGE_M = 7.0       # a box further away places the target too loosely (0.7 m off at 9.5 m): skipped
CONFIRM_RANGE_M = 4.0          # only sightings this close count towards confirming (the cameras' search range). A
                               # sighting's error grows with the square of its range (1 degree of tilt: +-0.5 m at 4 m,
                               # +-1.6 m at 7 m). Further ones make a candidate to verify from close by: pilot runs
                               # seed 127 (4 Dec, twice) confirmed a second target 3 m from a real one.
VERIFY_MIN_CONF = 0.75         # ... with this mean confidence (verify frames on 5 Dec, seed 131 hard and seed 127:
                               # real targets 0.87-0.95, lookalikes 0.35-0.71; a lookalike passed a 0.6 mean, run e224b7)
VERIFY_SURE_CONF = 0.85        # ... or one frame there this sure: a clear look close up (the look got one frame, the
                               # target at 3.1 m at 0.88)
VERIFY_CONFIRM_SIGHTINGS = 2   # with verify_confirms (the mission): a target is confirmed by this many detector frames
                               # at one verify point, close by and facing it (as a person checks: seen from afar, then
                               # walked up to and checked once). Sightings from anywhere else only make candidates.
TARGET_HEIGHT_M = 0.43         # the chameleon figure (generate_world.TARGET): a box of the wrong size is not it
TARGET_MAX_BASE_M = 1.0        # a target met at an obstacle's face (in a bookshelf) sits at most this high: its boards
                               # are at 0.06-0.81 m; boxes higher up a wall (posters, mirrors) are not targets
ON_FURNITURE_MIN_SHARE = 0.12  # a target on furniture may show this little of itself (a figure poking 6-14 cm out of a
                               # mattress: generate_world's hard targets); on the floor it must show half or more
SIGHTING_MIN_HEIGHT_M = 0.6    # a drone lower than this (landed, crashed) is not searching
UNDER_TOP_M = 0.2              # a ray this far below a furniture top where it meets it passes under it (surface_point)
OPENING_EDGE_M = 0.3           # a solid this thin along the ray, with open space past it all the way down, is the edge
                               # of an opening (a door's jamb), not a shelf: seed 111, 7 Dec: a figure 3.75 m away seen
                               # through a doorway was put on the jamb 1.2 m away, 2.6 m short, and confirmed twice
TWIN_M = 2.0                   # sightings this close to a confirmed target are that target
VERIFY_SAME_M = 2.0            # a clear verify frame this close to the candidate looked at is that candidate, whichever
                               # candidate it lands nearest: one figure seen from afar is often two candidates 1.2-1.6 m
                               # apart, and a look at one credited its clear frames to the other (seed 808, 6 Dec: 7
                               # frames at 0.91 and 6 at 0.95 written off as 'not seen'; seed 505: 4 at 0.92)
TARGET_MATCH_M = 1.5           # a confirmed target this close to a true one matches it
BASE_LINK_HEIGHT_M = 0.0       # SLAM TF map -> droneN/base_link already reports base_link height above z=0 floor
OCTOMAP_STEP_M = 0.05          # OctoMap cells are given in steps of this
TRACE_KEEP = 300               # sighting decisions (accepted and rejected) kept for the mission record
POSE_MATCH_S = 0.2             # an image's pose is interpolated from navigation poses at most this far either side ...
POSE_FALLBACK_S = 1.0          # ... else the nearest within this (as before): SLAM's pose often lags the camera by more
                               # than 0.2 s on a loaded machine (live seed 131 hard, 5 Dec: 14 of 30 boxes were dropped
                               # for "no pose at the image time" with 0.2 s alone, two of them from a verify look)


def attitude(q) -> tuple:
    """(yaw, roll, pitch) in rad from a quaternion (x, y, z, w), Z-Y-X as ROS uses them (pitch > 0: nose down)."""
    x, y, z, w = q
    yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2.0 * (w * y - z * x))))
    return yaw, roll, pitch


def on_surface_top(heights, point) -> bool:
    """point is on a mapped furniture top (not just met at an obstacle's face)."""
    if heights is None:
        return False
    return bool(np.asarray(heights(np.asarray(point, float).reshape(1, 2))[0], float)[0] > 0)


def pose_between(history, t, max_gap: float = POSE_MATCH_S, fallback_gap: float = POSE_FALLBACK_S):
    """
    The pose at time t from history [(t, x, y, z, yaw[, roll, pitch]), ...]: interpolated between the poses either
    side (angles the short way) when each is within max_gap of t, else the nearest one within fallback_gap, else
    None. Returns (x, y, z, yaw[, roll, pitch]).
    """
    hist = sorted(history, key=lambda h: h[0])
    if not hist:
        return None
    before = [h for h in hist if h[0] <= t]
    after = [h for h in hist if h[0] > t]
    a, b = (before[-1] if before else None), (after[0] if after else None)
    if a is not None and b is not None and t - a[0] <= max_gap and b[0] - t <= max_gap:
        f = (t - a[0]) / max(1e-9, b[0] - a[0])
        out = [a[k] + (b[k] - a[k]) * f for k in (1, 2, 3)]
        for k in range(4, min(len(a), len(b))):
            d = (b[k] - a[k] + math.pi) % (2 * math.pi) - math.pi
            out.append(a[k] + d * f)
        return tuple(out)
    near = min((h for h in (a, b) if h is not None), key=lambda h: abs(h[0] - t))
    return tuple(near[1:]) if abs(near[0] - t) <= max(max_gap, fallback_gap) else None


def camera_from_sdf(path) -> dict:
    """The drone's own camera (intrinsics and mount) from its model's rgbcam sensor, e.g. px4_demo/drone.sdf."""
    import xml.etree.ElementTree as ET
    sensor = ET.parse(path).getroot().find(".//sensor[@name='rgbcam']")
    camera = sensor.find('camera')
    width, height = (int(camera.findtext(f'image/{axis}')) for axis in ('width', 'height'))
    focal = width / (2 * math.tan(float(camera.findtext('horizontal_fov')) / 2))
    return {'K': [focal, 0.0, width / 2, 0.0, focal, height / 2, 0.0, 0.0, 1.0],
            'mount_xyz_rpy': [float(v) for v in sensor.findtext('pose', '0 0 0 0 0 0').split()],
            'resolution': {'width': width, 'height': height}}


class TargetMap:
    """Merge the detector's sightings into targets on the floor."""

    def __init__(self, camera: dict | None, truth: list | None = None, verify_confirms: bool = False):
        self.verify_confirms = verify_confirms   # confirm by one verify visit (the mission); else by close views
        self.fx = None              # no camera yet: sightings are ignored
        if camera is not None:
            k = np.asarray(camera['K'], float).reshape(3, 3)
            self.fx, self.cx, self.cy = k[0, 0], k[0, 2], k[1, 2]
            mount = camera['mount_xyz_rpy']
            self.offset = np.asarray(mount[:3], float)
            self.pitch = float(mount[4])
        self.truth = truth or []
        self.targets: list[dict] = []
        self.next_id = 1          # target ids are never reused (len + 1 reused a merged-away target's id)
        self.blocked = set()      # (i, j) of OctoMap cells at wall height, in OCTOMAP_STEP_M steps
        self.counts = {'accepted': 0}             # sightings by decision: accepted, or why not
        self.trace = deque(maxlen=TRACE_KEEP)     # the latest decisions, with what they were based on

    def decide(self, drone, t, decision, context=None, **info):
        """Count and keep a sighting's decision: 'accepted' or the reason it was not used."""
        self.counts[decision] = self.counts.get(decision, 0) + 1
        entry = {'t': round(float(t), 2), 'drone': drone, 'decision': decision, **(context or {})}
        entry.update({k: (round(v, 2) if isinstance(v, float) else v) for k, v in info.items()})
        self.trace.append(entry)
        return None

    def set_occupancy(self, cells) -> None:
        """The drones' own OctoMap (cells as integer steps), used for line of sight. Never the true map. Per column:
        the lowest and highest occupied cell from 0.3 to 2.0 m, so a line can pass over a bed or under a table."""
        lo, hi = int(0.3 / OCTOMAP_STEP_M), int(2.0 / OCTOMAP_STEP_M)
        spans = {}
        for i, j, k in cells:
            if lo <= k <= hi:
                key = (int(i), int(j))
                a, b = spans.get(key, (k, k))
                spans[key] = (min(a, k), max(b, k))
        self.spans = spans
        self.blocked = set(spans)

    def line_of_sight(self, origin, point, base: float = 0.0) -> bool:
        """
        False when the mapped cells block the view from the camera to (just short of) the target's foot at `point`,
        `base` m up (on the floor, or on a furniture top). With the camera's height known (origin x, y, z) a column
        blocks only where the line passes through its occupied span (cells are 0.2 m: +-0.1 m); without it, any
        mapped column blocks.
        """
        if not self.blocked:
            return True
        start, end = np.asarray(origin[:2], float), np.asarray(point, float)
        oz = float(origin[2]) if len(origin) > 2 else None
        spans = getattr(self, 'spans', {})
        length = float(np.linalg.norm(end - start))
        steps = int(max(0.0, length - 0.45) / OCTOMAP_STEP_M)      # the target itself is mapped: stop short of it
        for n in range(1, steps):
            f = n * OCTOMAP_STEP_M / length
            x, y = start + (end - start) * f
            key = (int(round(x / OCTOMAP_STEP_M)), int(round(y / OCTOMAP_STEP_M)))
            if key not in self.blocked:
                continue
            if oz is None or key not in spans:
                return False
            z = oz + (base - oz) * f
            a, b = spans[key]
            if a * OCTOMAP_STEP_M - 0.1 <= z <= b * OCTOMAP_STEP_M + 0.1:
                return False
        return True

    def surface_point(self, point, heights):
        """
        Where the last projected ray (floor_point) first meets a furniture top on its way down to `point` on the
        floor: (xy, height). heights(xy array) -> (top, underside) arrays from the drones' map, 0 where there is
        none: a ray entering a top from above, not passing under a raised one. (point, 0.0) when it meets none.
        """
        origin, ray = self.last_origin, self.last_ray
        t_floor = -origin[2] / ray[2]
        n = max(2, int(t_floor * float(np.linalg.norm(ray)) / 0.05))
        ts = np.linspace(0.0, t_floor, n)
        pts = origin[None, :] + ts[:, None] * ray[None, :]
        found = heights(pts[:, :2])
        top, under = (np.asarray(a, float) for a in found[:2])
        solid = np.asarray(found[2], bool) if len(found) > 2 else np.zeros(len(pts), bool)
        # Landing on a top: the ray comes down to it, near or above its height (the map's top is the highest cell
        # around, so a ray onto a bath's rim meets it up to ~10 cm below). A ray well below a top where it meets it
        # runs under it (a table the map does not know is raised): seed 505, 6 Dec: a figure under a 1 m dining table,
        # seen from 1-2 m at 0.87-0.93, was put on the table's edge 1.9 m short of it, too far off to count as found.
        # With 5 cm here, the next run's bath target was put on the floor beyond the bath and every frame rejected.
        before = np.concatenate(([origin[2]], pts[:-1, 2]))
        on_top = (top > 0) & (pts[:, 2] <= top + 0.02) & (pts[:, 2] > under) & (before > top - UNDER_TOP_M)
        # The face of an obstacle with no top (a tall bookshelf): the target is in it, where the ray meets it. Carried
        # on to the floor behind, it was placed 1.4 m past the target and its view was "blocked on the map" (live
        # seed 131 hard, 5 Dec: a verify look saw it 6 times at 0.88-0.95, every one rejected).
        at_face = solid & (pts[:, 2] > 0.05)
        hit = on_top | at_face
        self.last_face = None
        if not hit.any():
            return np.asarray(point, float), 0.0
        k = int(np.argmax(hit))
        if not on_top[k]:
            # How thick the solid is along the ray, and whether the ray then runs clear down to the floor: add() uses
            # these to tell the edge of an opening (thin, open beyond) from a shelf (deep, or more solid behind).
            end = k
            while end < len(pts) and solid[end]:
                end += 1
            self.last_face = {'run_m': float(np.linalg.norm(pts[min(end, len(pts) - 1), :2] - pts[k, :2])),
                              'clear_after': end < len(pts) and not hit[end:].any()}
            return pts[max(0, k - 1), :2], float(pts[k, 2])
        # Where the ray crosses that top's height, between the last sample above it and this one (not the sample:
        # 5 cm along a ray this shallow is ~10 cm across the bed).
        t_cross = (top[k] - origin[2]) / ray[2]
        t_cross = min(max(t_cross, ts[max(0, k - 1)]), ts[min(k + 1, len(ts) - 1)])
        return origin[:2] + t_cross * ray[:2], float(top[k])

    def floor_point(self, pose, u: float, v: float, width: int, height: int):
        """
        Where the ray through pixel (u, v) meets the floor, from the drone pose (x, y, z, yaw[, roll, pitch]). The
        tilt matters: flying, the drones pitch over 2.8 degrees 10% of the time (Gazebo truth, seed 111, 5 Dec), and
        5 degrees at 5 m range puts a target anywhere from 3.5 to 8.2 m away.
        """
        x, y, z, yaw = pose[:4]
        roll, pitch = (float(pose[4]), float(pose[5])) if len(pose) >= 6 else (0.0, 0.0)
        sx = self.cx * 2.0 / width if width else 1.0      # the detector may see a scaled frame
        u, v = u * sx, v * sx
        ray = np.array([1.0, -(u - self.cx) / self.fx, -(v - self.cy) / self.fx])   # camera: x ahead, y left, z up
        c, s = math.cos(self.pitch), math.sin(self.pitch)
        ray = np.array([c * ray[0] + s * ray[2], ray[1], -s * ray[0] + c * ray[2]])  # pitched down by the mount
        cy_, sy_ = math.cos(yaw), math.sin(yaw)
        cp, sp = math.cos(pitch), math.sin(pitch)
        cr, sr = math.cos(roll), math.sin(roll)
        rot = (np.array([[cy_, -sy_, 0.0], [sy_, cy_, 0.0], [0.0, 0.0, 1.0]])
               @ np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]])
               @ np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]]))
        origin = np.array([x, y, z + BASE_LINK_HEIGHT_M]) + rot @ self.offset
        ray = rot @ ray
        if ray[2] >= -1e-3:
            return None                                     # at or above the horizon: no floor point
        t = -origin[2] / ray[2]
        if t > 12.0:
            return None
        self.last_origin, self.last_ray = origin, ray
        return origin[:2] + t * ray[:2]

    def plausible_size(self, box, origin, point, width, base: float = 0.0, height: int = 0) -> bool:
        """The box's height fits a TARGET_HEIGHT_M figure standing at that point, `base` m up (within a factor of 2;
        on furniture it may be mostly hidden in or behind it: ON_FURNITURE_MIN_SHARE). When a box is clipped at the
        top or bottom frame border, only part of the figure is visible so the lower height bound is relaxed."""
        scale = self.cx * 2.0 / width if width else 1.0
        pixels = (box['y2'] - box['y1']) * scale
        distance = math.dist(origin, (point[0], point[1], base + TARGET_HEIGHT_M / 2))
        expected = self.fx * TARGET_HEIGHT_M / max(distance, 0.3)
        clipped = height > 0 and (float(box['y2']) >= height - 2.0 or float(box['y1']) <= 2.0)
        if clipped and float(box.get('confidence', 0.0)) >= 0.70:
            return pixels <= expected * 2.0
        least = ON_FURNITURE_MIN_SHARE if (base > 0 or clipped) else 0.5
        return expected * least <= pixels <= expected * 2.0

    def through_opening(self, box, origin, floor, width) -> bool:
        """
        Whether the obstacle face surface_point stopped the ray at is only the edge of an opening the target was seen
        through: the solid is thin along the ray (OPENING_EDGE_M), the ray runs clear past it down to the floor, the
        box is a whole figure standing at that floor point (not a few cm poking out of a shelf), and the OctoMap's
        line of sight to it is clear. Then the target stands on the floor beyond, not in the jamb.
        """
        face = getattr(self, 'last_face', None)
        if not face or face['run_m'] > OPENING_EDGE_M or not face['clear_after']:
            return False
        return self.plausible_size(box, origin, floor, width, 0.0) and self.line_of_sight(origin, floor, 0.0)

    def add(self, drone: str, sim_t: float, pose, box: dict, width: int, height: int, accept=None, context=None,
            heights=None, verifying=False):
        """
        Add one box. accept(xy) -> False rejects a point (e.g. outside the space the drones have mapped).
        context: what the drone was doing (task, speed), kept with the decision (decide). heights: the drones' map's
        furniture tops (surface_point): a box whose ray meets one is a target standing on it, not on the floor
        beyond (generate_world's hard targets: on beds, in baths). verifying: the drone is at a verify point,
        looking at a candidate (only these sightings confirm when verify_confirms): True, or that candidate's id, when
        a sighting of any other target in the frame is not that look's (run e224b7: a lookalike next to the candidate
        being looked at was credited with the look and confirmed).
        """
        tilt = math.degrees(math.hypot(pose[4], pose[5])) if len(pose) >= 6 else None
        why = dict(context=context, conf=float(box.get('confidence', 0.0)), tilt_deg=tilt)
        if self.fx is None:
            return self.decide(drone, sim_t, 'no camera calibration', **why)
        if pose[2] < SIGHTING_MIN_HEIGHT_M:
            return self.decide(drone, sim_t, 'drone not flying', **why)
        point = self.floor_point(pose, (box['x1'] + box['x2']) / 2.0, box['y2'], width, height)
        if point is None:
            return self.decide(drone, sim_t, 'box bottom above the horizon', **why)
        origin = self.last_origin
        base = 0.0
        if heights is not None:
            floor = point
            point, base = self.surface_point(point, heights)
            if self.through_opening(box, origin, floor, width):
                point, base = floor, 0.0
                why.update(through_opening=True)
        reach = math.dist(origin[:2], point)
        why.update(range_m=reach, xy=[round(float(point[0]), 2), round(float(point[1]), 2)], base_m=base)
        if base > TARGET_MAX_BASE_M and not on_surface_top(heights, point):
            return self.decide(drone, sim_t, 'too high on a wall for a target', **why)
        if not self.plausible_size(box, origin, point, width, base, height=height):
            return self.decide(drone, sim_t, 'wrong size for its range', **why)
        if reach > TARGET_MAX_RANGE_M:
            return self.decide(drone, sim_t, 'too far', **why)
        if not self.line_of_sight(origin, point, base):
            return self.decide(drone, sim_t, 'view blocked on the map', **why)
        if accept is not None and not accept(point):
            return self.decide(drone, sim_t, 'off the mapped floor', **why)
        best, best_d = None, max(TARGET_MERGE_M, 0.15 * reach)
        for target in self.targets:
            d = math.dist(point, target['xy'])
            if d < best_d:
                best, best_d = target, d
        if best is None or not best['confirmed']:
            # A confirmed target seen again from further off lands loosely: Gazebo run 040439 confirmed the same
            # figure twice, 1.4 m apart. Sightings this close to a confirmed target are that target.
            twin = min((t for t in self.targets if t['confirmed']), key=lambda t: math.dist(point, t['xy']), default=None)
            if twin is not None and math.dist(point, twin['xy']) < max(TWIN_M, 0.15 * reach):
                best = twin
        conf = float(box.get('confidence', 0.0))
        looked = self.looked_at(verifying, point, reach, conf)
        if looked is not None and looked is not best and (best is None or not best['confirmed']):
            if best is not None:              # the same figure as the candidate looked at: one target, not two
                self.fold(best, into=looked)
            best = looked
        if best is None:
            best = {'id': self.next_id, 'xy': [float(point[0]), float(point[1])], 'sightings': 0,
                    'first_t': sim_t, 'drones': [], 'confidence': 0.0, 'confirmed': False, 'confirmed_t': None,
                    'views': [], 'conf_sum': 0.0, 'close_sightings': 0, 'close_views': [], 'close_conf': 0.0,
                    'weight': 0.0}
            self.next_id += 1
            self.targets.append(best)
        # Position: weighted by 1/range^4 (the error's spread grows with range^2), so close sightings decide it.
        w = 1.0 / max(reach, 1.0) ** 4
        total = best.get('weight', 0.0) + w
        best['xy'] = [(best['xy'][k] * (total - w) + float(point[k]) * w) / total for k in (0, 1)]
        best['weight'] = total
        best['sightings'] += 1
        best['last_t'] = sim_t
        best['base_m'] = round(base, 2)               # 0 on the floor; a furniture top's height when on one
        best['confidence'] = max(best['confidence'], conf)
        best['conf_sum'] += conf
        view = [float(origin[0]), float(origin[1])]
        # Where it was seen most clearly from close by: a verify goes back there (a person walks back to where they saw
        # it). From a point on a ring 1.8 m out, a figure standing in a bath was all behind the rim (5 Dec).
        if reach <= 3.5 and conf > best.get('best_conf', 0.0):
            best['best_view'], best['best_conf'] = view, conf
        if all(math.dist(v, view) >= VIEW_APART_M for v in best['views']):
            best['views'].append(view)
        if reach <= CONFIRM_RANGE_M:
            best['close_sightings'] = best.get('close_sightings', 0) + 1
            best['close_conf'] = best.get('close_conf', 0.0) + conf
            close_views = best.setdefault('close_views', [])
            if all(math.dist(v, view) >= VIEW_APART_M for v in close_views):
                close_views.append(view)
            if verifying is True or (verifying and verifying == best['id']):
                best['verify_sightings'] = best.get('verify_sightings', 0) + 1
                best['verify_conf'] = best.get('verify_conf', 0.0) + conf
                best['verify_best'] = max(best.get('verify_best', 0.0), conf)
        if drone not in best['drones']:
            best['drones'].append(drone)
        if self.verify_confirms:
            vn = best.get('verify_sightings', 0)
            ready = ((vn >= VERIFY_CONFIRM_SIGHTINGS and best['verify_conf'] / vn >= VERIFY_MIN_CONF)
                     or best.get('verify_best', 0.0) >= VERIFY_SURE_CONF)
        else:
            close_n = best.get('close_sightings', 0)
            ready = (close_n >= TARGET_CONFIRM and len(best.get('close_views', ())) >= TARGET_VIEWS
                     and best['close_conf'] / close_n >= TARGET_MIN_CONF)
        if not best['confirmed'] and ready:
            twin = next((t for t in self.targets if t is not best and t['confirmed']
                         and math.dist(t['xy'], best['xy']) < TWIN_M), None)
            if twin is not None:              # the same target seen again from further off: fold it in
                twin['sightings'] += best['sightings']
                twin['close_sightings'] = twin.get('close_sightings', 0) + best['close_sightings']
                twin['drones'] = sorted(set(twin['drones']) | set(best['drones']))
                self.targets.remove(best)
                self.decide(drone, sim_t, 'accepted', target=twin['id'], close=reach <= CONFIRM_RANGE_M,
                            confirmed=True, **why)
                return twin
            best['confirmed'], best['confirmed_t'] = True, sim_t
            best['found_by'] = drone
        self.decide(drone, sim_t, 'accepted', target=best['id'], close=reach <= CONFIRM_RANGE_M,
                    verifying=bool(verifying), confirmed=best['confirmed'], **why)
        match = min(self.truth, key=lambda t: math.dist(t['xy'], best['xy']), default=None)
        best['matches'] = (match['name'] if match and math.dist(match['xy'], best['xy']) <= TARGET_MATCH_M else None)
        return best

    def looked_at(self, verifying, point, reach, conf):
        """
        The candidate a verify look is at (verifying: its id), if this frame is a clear, close view of it: confident
        enough to count for a verify (VERIFY_MIN_CONF: real targets 0.87-0.95 there, lookalikes up to 0.71) and within
        VERIFY_SAME_M of it. Otherwise None, and the frame goes to the target it lands nearest.
        """
        if verifying is None or isinstance(verifying, bool) or reach > CONFIRM_RANGE_M or conf < VERIFY_MIN_CONF:
            return None
        return next((t for t in self.targets if t['id'] == verifying and not t['confirmed']
                     and math.dist(point, t['xy']) <= VERIFY_SAME_M), None)

    def fold(self, other: dict, into: dict) -> None:
        """Merge candidate other into candidate into (the same figure placed twice) and drop other."""
        w0, w1 = into.get('weight', 0.0), other.get('weight', 0.0)
        if w0 + w1 > 0:
            into['xy'] = [(into['xy'][k] * w0 + other['xy'][k] * w1) / (w0 + w1) for k in (0, 1)]
        into['weight'] = w0 + w1
        for key in ('sightings', 'conf_sum', 'close_sightings', 'close_conf', 'verify_sightings', 'verify_conf'):
            if key in into or key in other:
                into[key] = into.get(key, 0) + other.get(key, 0)
        for key in ('confidence', 'verify_best'):
            if key in into or key in other:
                into[key] = max(into.get(key, 0.0), other.get(key, 0.0))
        into['first_t'] = min(into['first_t'], other['first_t'])
        into['last_t'] = max(into.get('last_t', 0.0), other.get('last_t', 0.0))
        into['drones'] = sorted(set(into['drones']) | set(other['drones']))
        for key in ('views', 'close_views'):
            views = into.setdefault(key, [])
            for v in other.get(key, ()):
                if all(math.dist(u, v) >= VIEW_APART_M for u in views):
                    views.append(v)
        if other.get('best_conf', 0.0) > into.get('best_conf', 0.0):
            into['best_view'], into['best_conf'] = other['best_view'], other['best_conf']
        self.targets.remove(other)

    def candidates(self) -> list:
        """Sighted but not confirmed targets worth a look from somewhere else: [{'id', 'xy', 'views', 'sightings'}]."""
        return [t for t in self.targets if not t['confirmed'] and t['sightings'] >= 1
                and t['conf_sum'] / t['sightings'] >= TARGET_MIN_CONF]

    def summary(self) -> dict:
        confirmed = [t for t in self.targets if t['confirmed']]
        hidden = ('views', 'conf_sum', 'close_views', 'close_conf', 'weight', 'verify_conf', 'best_view')
        return {'total': len(self.truth),
                'found': [{k: (round(v, 2) if isinstance(v, float) else v) for k, v in t.items() if k not in hidden}
                          for t in confirmed],
                'found_count': len(confirmed),
                'matched_count': len({t['matches'] for t in confirmed if t.get('matches')}),
                'candidates': len(self.targets) - len(confirmed), 'sightings': dict(self.counts)}
