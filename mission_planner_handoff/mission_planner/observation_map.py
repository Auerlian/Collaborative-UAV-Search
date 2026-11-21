"""Exposure-stamped, idempotent environmental coverage in the selected room."""
import numpy as np
from target_mapping.geometry import camera_pose
from .region_map import blocked_segments


def pose_time_valid(stamp, match, limit_ns=75_000_000):
    if not isinstance(match, dict) or stamp <= 0:
        return False
    method = match.get('method')
    if method == 'bracket_position_linear_quaternion_slerp':
        return (0 <= stamp-match.get('before_stamp_ns', -limit_ns) <= limit_ns and
                0 <= match.get('after_stamp_ns', -limit_ns)-stamp <= limit_ns)
    other = match.get('matched_stamp_ns')
    return isinstance(other, int) and (
        (method == 'exact_timestamp' and other == stamp) or
        (method == 'bounded_nearest_sample' and abs(other-stamp) <= limit_ns))


def visibility(m, origin, rotation, k):
    indices = np.flatnonzero(m.free)
    delta = m.xyz[indices] - origin
    pc = delta @ rotation
    proj = pc @ k.T
    z = pc[:, 2]
    limit = m.cfg['effective_range_m']
    inside = ((z >= m.cal['clip_m']['near']) & (z <= m.cal['clip_m']['far']) &
              (np.linalg.norm(delta, axis=1) <= limit) &
              (proj[:,0] >= 0) & (proj[:,0] < m.cal['resolution']['width'] * z) &
              (proj[:,1] >= 0) & (proj[:,1] < m.cal['resolution']['height'] * z))
    indices = indices[inside]
    blocked = blocked_segments(origin, m.xyz[indices], m.local_boxes)
    return indices[~blocked], indices[blocked]


class Observation:
    def __init__(self, m):
        self.map = m
        self.checked = np.zeros(len(m.xyz), bool)
        self.occluded = np.zeros_like(self.checked)
        self.visible = np.zeros_like(self.checked)
        self.stamp = 0
        self.first_stamp = None

    def validate_exposure(self, frame):
        stamp = frame['stamp']
        pos, q, k = (np.asarray(frame[key],float) for key in ('position','quaternion','K'))
        if frame['status'] != 'COMPLETE' or not pose_time_valid(stamp,frame['match']):
            raise ValueError('inference or exposure-time pose unavailable')
        if not np.isfinite(frame['age_s']) or not 0 <= frame['age_s'] <= 2:
            raise ValueError('stale exposure')
        if (pos.shape != (3,) or q.shape != (4,) or not np.isfinite(pos).all() or
                not .99 < np.linalg.norm(q) < 1.01 or k.shape!=(3,3) or not np.allclose(k,self.map.k,atol=.02)
                or frame['optical_frame']!=getattr(self.map, 'optical_frame', 'drone_0/camera_optical_frame')):
            raise ValueError('pose or CameraInfo mismatch')
        return stamp,pos,q,k

    def update(self, frame):
        stamp,pos,q,k = self.validate_exposure(frame)
        if stamp <= self.stamp:
            raise ValueError('repeated or out-of-order frame')
        if self.map.region_at(pos) != self.map.region:
            raise ValueError('outside pilot region')
        camera_pose_fn = getattr(self.map, 'camera_pose', camera_pose)
        origin, rotation = camera_pose_fn(pos,q)
        visible, hidden = visibility(self.map,origin,rotation,k)
        initial = self.checked.sum()
        self.visible.fill(False)
        self.visible[visible] = True
        self.checked[visible] = True
        self.occluded.fill(False)
        self.occluded[hidden] = True
        self.stamp = stamp
        if self.first_stamp is None:
            self.first_stamp = stamp
        return int(self.checked.sum()-initial)

    def priority(self):
        c = self.map.cfg
        return (c['alpha']*(1-self.checked) + c['beta']*c['uniform_prior'])/(c['alpha']+c['beta'])
