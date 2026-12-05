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
TARGET_HEIGHT_M = 0.43         # the chameleon figure (generate_world.TARGET): a box of the wrong size is not it
SIGHTING_MIN_HEIGHT_M = 0.6    # a drone lower than this (landed, crashed) is not searching
TWIN_M = 2.0                   # sightings this close to a confirmed target are that target
TARGET_MATCH_M = 1.5           # a confirmed target this close to a true one matches it
BASE_LINK_HEIGHT_M = 0.0       # SLAM TF map -> droneN/base_link already reports base_link height above z=0 floor
OCTOMAP_STEP_M = 0.05          # OctoMap cells are given in steps of this
TRACE_KEEP = 300               # sighting decisions (accepted and rejected) kept for the mission record
POSE_MATCH_S = 0.2             # an image's pose is interpolated from navigation poses at most this far from its stamp.
                               # It was the nearest pose within 1 s: up to 1.5 m or 20 degrees off in transit.


def attitude(q) -> tuple:
    """(yaw, roll, pitch) in rad from a quaternion (x, y, z, w), Z-Y-X as ROS uses them (pitch > 0: nose down)."""
    x, y, z, w = q
    yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2.0 * (w * y - z * x))))
    return yaw, roll, pitch


def pose_between(history, t, max_gap: float = POSE_MATCH_S):
    """
    The pose at time t from history [(t, x, y, z, yaw[, roll, pitch]), ...]: interpolated between the poses either
    side (angles the short way) when each is within max_gap of t, else the nearest one within max_gap, else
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
    return tuple(near[1:]) if abs(near[0] - t) <= max_gap else None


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

    def __init__(self, camera: dict | None, truth: list | None = None):
        self.fx = None              # no camera yet: sightings are ignored
        if camera is not None:
            k = np.asarray(camera['K'], float).reshape(3, 3)
            self.fx, self.cx, self.cy = k[0, 0], k[0, 2], k[1, 2]
            mount = camera['mount_xyz_rpy']
            self.offset = np.asarray(mount[:3], float)
            self.pitch = float(mount[4])
        self.truth = truth or []
        self.targets: list[dict] = []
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
        """The drones' own OctoMap (cells as integer steps), used for line of sight. Never the true map."""
        lo, hi = int(0.3 / OCTOMAP_STEP_M), int(2.0 / OCTOMAP_STEP_M)
        self.blocked = {(int(i), int(j)) for i, j, k in cells if lo <= k <= hi}

    def line_of_sight(self, origin, point) -> bool:
        """False when the mapped cells block the view from the camera to (just short of) the floor point."""
        if not self.blocked:
            return True
        start, end = np.asarray(origin[:2], float), np.asarray(point, float)
        length = float(np.linalg.norm(end - start))
        steps = int(max(0.0, length - 0.45) / OCTOMAP_STEP_M)      # the target itself is mapped: stop short of it
        for n in range(1, steps):
            x, y = start + (end - start) * (n * OCTOMAP_STEP_M / length)
            if (int(round(x / OCTOMAP_STEP_M)), int(round(y / OCTOMAP_STEP_M))) in self.blocked:
                return False
        return True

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
        self.last_origin = origin
        return origin[:2] + t * ray[:2]

    def plausible_size(self, box, origin, point, width) -> bool:
        """The box's height fits a TARGET_HEIGHT_M figure standing at that floor point (within a factor of 2)."""
        scale = self.cx * 2.0 / width if width else 1.0
        pixels = (box['y2'] - box['y1']) * scale
        distance = math.dist(origin, (point[0], point[1], TARGET_HEIGHT_M / 2))
        expected = self.fx * TARGET_HEIGHT_M / max(distance, 0.3)
        return expected / 2.0 <= pixels <= expected * 2.0

    def add(self, drone: str, sim_t: float, pose, box: dict, width: int, height: int, accept=None, context=None):
        """
        Add one box. accept(xy) -> False rejects a floor point (e.g. outside the space the drones have mapped).
        context: what the drone was doing (task, speed), kept with the decision (decide).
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
        reach = math.dist(origin[:2], point)
        why.update(range_m=reach, xy=[round(float(point[0]), 2), round(float(point[1]), 2)])
        if not self.plausible_size(box, origin, point, width):
            return self.decide(drone, sim_t, 'wrong size for its range', **why)
        if reach > TARGET_MAX_RANGE_M:
            return self.decide(drone, sim_t, 'too far', **why)
        if not self.line_of_sight(origin, point):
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
        if best is None:
            best = {'id': len(self.targets) + 1, 'xy': [float(point[0]), float(point[1])], 'sightings': 0,
                    'first_t': sim_t, 'drones': [], 'confidence': 0.0, 'confirmed': False, 'confirmed_t': None,
                    'views': [], 'conf_sum': 0.0, 'close_sightings': 0, 'close_views': [], 'close_conf': 0.0,
                    'weight': 0.0}
            self.targets.append(best)
        # Position: weighted by 1/range^4 (the error's spread grows with range^2), so close sightings decide it.
        w = 1.0 / max(reach, 1.0) ** 4
        total = best.get('weight', 0.0) + w
        best['xy'] = [(best['xy'][k] * (total - w) + float(point[k]) * w) / total for k in (0, 1)]
        best['weight'] = total
        best['sightings'] += 1
        best['last_t'] = sim_t
        conf = float(box.get('confidence', 0.0))
        best['confidence'] = max(best['confidence'], conf)
        best['conf_sum'] += conf
        view = [float(origin[0]), float(origin[1])]
        if all(math.dist(v, view) >= VIEW_APART_M for v in best['views']):
            best['views'].append(view)
        if reach <= CONFIRM_RANGE_M:
            best['close_sightings'] = best.get('close_sightings', 0) + 1
            best['close_conf'] = best.get('close_conf', 0.0) + conf
            close_views = best.setdefault('close_views', [])
            if all(math.dist(v, view) >= VIEW_APART_M for v in close_views):
                close_views.append(view)
        if drone not in best['drones']:
            best['drones'].append(drone)
        close_n = best.get('close_sightings', 0)
        if (not best['confirmed'] and close_n >= TARGET_CONFIRM and len(best.get('close_views', ())) >= TARGET_VIEWS
                and best['close_conf'] / close_n >= TARGET_MIN_CONF):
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
                    confirmed=best['confirmed'], **why)
        match = min(self.truth, key=lambda t: math.dist(t['xy'], best['xy']), default=None)
        best['matches'] = (match['name'] if match and math.dist(match['xy'], best['xy']) <= TARGET_MATCH_M else None)
        return best

    def candidates(self) -> list:
        """Sighted but not confirmed targets worth a look from somewhere else: [{'id', 'xy', 'views', 'sightings'}]."""
        return [t for t in self.targets if not t['confirmed'] and t['sightings'] >= 1
                and t['conf_sum'] / t['sightings'] >= TARGET_MIN_CONF]

    def summary(self) -> dict:
        confirmed = [t for t in self.targets if t['confirmed']]
        hidden = ('views', 'conf_sum', 'close_views', 'close_conf', 'weight')
        return {'total': len(self.truth),
                'found': [{k: (round(v, 2) if isinstance(v, float) else v) for k, v in t.items() if k not in hidden}
                          for t in confirmed],
                'found_count': len(confirmed),
                'matched_count': len({t['matches'] for t in confirmed if t.get('matches')}),
                'candidates': len(self.targets) - len(confirmed), 'sightings': dict(self.counts)}
