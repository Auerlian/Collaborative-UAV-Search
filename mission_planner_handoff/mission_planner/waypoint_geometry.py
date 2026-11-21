"""Single-segment clearance and tracking for the checksum-verified MA52 simulation."""
import math
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation
from target_mapping.map_3d import pose
from .region_map import blocked_segments, mesh_vertices, FRAME

SOURCE = 'LIVE_RGB_SIM_POSE_DEBUG'
POS_TOL = .085
YAW_TOL = math.radians(4)
PLAN_MAX_AGE = 2.8


class Clearance:
    """Anonymous physical collision bounds; never used to score views or label targets."""
    def __init__(self, m):
        self.room = np.array(m.regions[m.region]['bounds'])
        self.margin = np.array([m.cfg['clearance_xy_m']]*2 + [m.cfg['clearance_z_m']])
        self.ceiling = m.ceiling_z
        if getattr(m, 'map_source', 'sdf_debug') == 'generated_sdf':
            # GeneratedRegionMap already expands generator wall and furniture
            # footprints into conservative world AABBs. Do not parse Fuel
            # includes as if they were inline MA52 package assets.
            self.boxes = np.unique(np.asarray(m.local_boxes, float), axis=0)
            return
        boxes=list(m.boxes)
        # The visible map intentionally omits some inline models. Include their solid
        # geometry for flight clearance, without exposing model identities to coverage.
        cache={}
        package=m.world.parents[1]
        for model in ET.parse(m.world).findall('world/model'):
            for link in model.findall('link'):
                base=pose(model)@pose(link)
                for coll in link.findall('collision'):
                    g=coll.find('geometry');t=base@pose(coll)
                    if g.find('mesh') is not None:
                        uri=g.findtext('mesh/uri')
                        if not uri.startswith('package://'):raise ValueError('unverified mesh URI')
                        path=package/uri[10:]
                        if path not in cache:cache[path]=mesh_vertices(path)
                        scale=np.fromstring(g.findtext('mesh/scale','1 1 1'),sep=' ')
                        verts=(cache[path]*scale)@t[:3,:3].T+t[:3,3]
                        bounds=[verts.min(0),verts.max(0)]
                    else:
                        if g.find('box') is not None: half=np.fromstring(g.findtext('box/size'),sep=' ')/2
                        elif g.find('cylinder') is not None:half=np.array([float(g.findtext('cylinder/radius'))]*2+[float(g.findtext('cylinder/length'))/2])
                        elif g.find('sphere') is not None:half=np.repeat(float(g.findtext('sphere/radius')),3)
                        else:raise ValueError('unsupported MA52 physical collision')
                        radius=abs(t[:3,:3])@half
                        bounds=[t[:3,3]-radius,t[:3,3]+radius]
                    boxes.append(bounds)
        # Retain bounds immediately outside the room as well (rotor sweep).
        self.boxes=np.unique(np.array(boxes),axis=0)
        lo,hi=self.room
        near=((self.boxes[:,1,:2]>=lo-self.margin[:2])&(self.boxes[:,0,:2]<=hi+self.margin[:2])).all(1)
        self.boxes=self.boxes[near]
        if not np.isfinite(self.boxes).all():raise ValueError('invalid collision bounds')

    def reachable(self, start, ends):
        start=np.asarray(start,float);ends=np.asarray(ends,float).reshape(-1,3)
        lo=np.r_[self.room[0],0]+self.margin
        hi=np.r_[self.room[1],self.ceiling]-self.margin
        # A straight segment between interior endpoints stays within the convex room.
        fits=((ends>lo)&(ends<hi)).all(1)&((start>lo)&(start<hi)).all()
        return fits & ~blocked_segments(start,ends,self.boxes,self.margin)


def errors(current, yaw, target, target_yaw):
    return float(np.linalg.norm(np.asarray(target)-current)),math.remainder(target_yaw-yaw,2*math.pi)


def track(current, attitude, target, target_yaw, align, max_xy=.15, max_z=.10, max_yaw=.25):
    # Gazebo's multicopter controller rotates linear commands from body to world
    # with the full attitude matrix. Keep the checked xyz direction under both caps.
    delta = np.asarray(target, dtype=float) - current
    body_delta = attitude.inv().apply(delta)
    horizontal = max(np.linalg.norm(delta[:2]), np.linalg.norm(body_delta[:2]))
    vertical = max(abs(delta[2]), abs(body_delta[2]))
    gain = min(.75, max_xy / max(1e-9, horizontal), max_z / max(1e-9, vertical))
    yaw = attitude.as_euler('xyz')[2]
    turn = np.clip(1.1 * math.remainder(target_yaw-yaw, 2*math.pi), -max_yaw, max_yaw) if align else 0.
    return [*(body_delta * gain).tolist(), float(turn)]


def validate_view(packet, m, run, launched, now, pose_stamp, require_selection=True, max_age=PLAN_MAX_AGE):
    if (packet.get('source')!=SOURCE or packet.get('pose_source')!='gazebo_ground_truth'
            or packet.get('map_source')!=getattr(m, 'map_source', 'sdf_debug')
            or packet.get('frame_id')!=getattr(m, 'frame_id', FRAME)
            or not run or packet.get('run_id')!=run or not launched
            or packet.get('input_launched_sha256')!=launched or packet.get('source_world_sha256')!=m.sha
            or packet.get('region_id')!=m.region):
        raise ValueError('wrong run, map, frame, room or source')
    # Receipt age is measured on the monotonic wall clock. Gazebo's simulation
    # clock can run much faster than wall time, so comparing its elapsed seconds
    # to max_age rejects healthy camera frames in an unthrottled simulation.
    # Keep the future-stamp guard in the shared pose/image clock domain; image
    # pose synchronization itself is checked by the mapper before publication.
    receipt_age=now-packet['exposure_monotonic']
    pose_delta=(pose_stamp-packet['stamp_ns'])/1e9
    if not 0<=receipt_age<=max_age:
        raise ValueError(f'stale recommendation receipt age {receipt_age:.3f}s')
    if pose_delta<-.075:
        raise ValueError(f'future recommendation by {-pose_delta:.3f} simulation seconds')
    if require_selection:
        if packet['state']!='SEARCHING' or not packet.get('selected'):raise ValueError('no current recommendation')
        goal=packet['selected']
        if np.shape(goal['xyz'])!=(3,) or not np.isfinite([*goal['xyz'],goal['yaw_rad']]).all():
            raise ValueError('invalid waypoint')
