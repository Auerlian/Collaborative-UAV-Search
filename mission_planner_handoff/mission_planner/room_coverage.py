"""Verified live coverage checkpoints. The original free-grid denominator is immutable."""
import hashlib
import json
from pathlib import Path
import re

import numpy as np
from target_mapping.geometry import camera_pose
from keybord_control.common import write_json_atomic
from .region_map import FRAME


def signature(value):
    content = json.dumps(value, sort_keys=True, allow_nan=False, separators=(',', ':'))
    return hashlib.sha256(content.encode()).hexdigest()


class RoomCoverage:
    def __init__(self, root, grid, run_id, launched_sha, stream_id, epoch):
        if (not re.fullmatch(r'run_[0-9A-Za-z_]+', run_id)
                or not re.fullmatch(r'[0-9a-f]{32}', stream_id)
                or type(epoch) is not int or epoch < 0):
            raise ValueError('invalid coverage reference')
        camera_pose_fn = getattr(grid, 'camera_pose', camera_pose)
        mount, optical = camera_pose_fn([0,0,0], [0,0,0,1])
        contract = dict(version=1, frame_id=getattr(grid, 'frame_id', FRAME),
                        map_source=getattr(grid, 'map_source', 'sdf_debug'),
                        pose_source='gazebo_ground_truth', units='metres',
                        source_world_sha256=grid.sha, region_id=grid.region,
                        free_indices_sha256=hashlib.sha256(np.flatnonzero(grid.free).astype('<i8').tobytes()).hexdigest(),
                        region_collision_sha256=hashlib.sha256(grid.local_boxes.astype('<f8').tobytes()).hexdigest(),
                        resolution=grid.step, layers=grid.layers.tolist(), origin=grid.origin.tolist(),
                        shape=list(map(int,grid.shape)), K=grid.k.tolist(), body_to_camera=[mount.tolist(),optical.tolist()],
                        clip=grid.cal['clip_m'], image=grid.cal['resolution'], effective_range_m=grid.cfg['effective_range_m'])
        self.reference = dict(run_id=run_id, launched_sha256=launched_sha, map_fingerprint=signature(contract),
                              pose_stream_id=stream_id, epoch=epoch, region_id=grid.region)
        self.path = Path(root)/run_id/'coverage'/stream_id/f'epoch_{epoch}'/f'room_{grid.region}.json'
        self.detections = 0
        self.confirmed = set()
        self.frames = 0
        self.restored_stamp = None

    def restore(self, obs):
        if not self.path.is_file():
            return
        record = json.loads(self.path.read_text())
        data = record['data']
        if record['sha256'] != signature(data) or data['reference'] != self.reference:
            raise ValueError('coverage checkpoint hash or coordinate contract mismatch')
        ids = data['checked']
        stamp = data['last_exposure_ns']
        if (not isinstance(ids, list) or any(type(i) is not int for i in ids)
                or len(set(ids)) != len(ids) or not set(ids) <= set(np.flatnonzero(obs.map.free))
                or type(stamp) is not int or stamp <= 0
                or not 0 < data['first_exposure_ns'] <= stamp
                or type(data['accepted_exposures']) is not int or data['accepted_exposures'] < 1
                or type(data['detection_records']) is not int or data['detection_records'] < 0
                or not all(isinstance(k,str) for k in data['confirmed_track_ids'])):
            raise ValueError('invalid coverage checkpoint contents')
        obs.checked[ids] = True
        obs.stamp = self.restored_stamp = stamp
        obs.first_stamp = data['first_exposure_ns']
        self.detections = data['detection_records']
        self.confirmed = set(data['confirmed_track_ids'])
        self.frames = data['accepted_exposures']

    def record(self, obs, frame):
        confirmed = frame.get('confirmed_ids',[])
        tracks = frame.get('observed_track_ids',[])
        prefix = f"{self.reference['pose_stream_id']}:{self.reference['epoch']}:"
        self.detections += frame['count']
        self.confirmed.update(prefix+str(i) for i in confirmed)
        self.frames += 1
        data = dict(reference=self.reference, checked=np.flatnonzero(obs.checked).tolist(),
                    last_exposure_ns=obs.stamp, first_exposure_ns=obs.first_stamp, accepted_exposures=self.frames,
                    detection_records=self.detections, confirmed_track_ids=sorted(self.confirmed))
        write_json_atomic(self.path, dict(data=data, sha256=signature(data)))
        return dict(map_fingerprint=self.reference['map_fingerprint'], pose_stream_id=self.reference['pose_stream_id'],
                    accepted_exposures=self.frames, detection_records=self.detections,
                    detection_record_scope='boxes in distinct accepted planner exposures from this room and pose epoch',
                    confirmed_track_ids=sorted(self.confirmed), frame_detection_count=frame['count'],
                    frame_observed_track_ids=[prefix+str(i) for i in tracks],
                    frame_confirmed_track_ids=[prefix+str(i) for i in confirmed],
                    tracking_log=frame.get('tracking_log'), first_restored_stamp_ns=self.restored_stamp,
                    coverage_checkpoint=str(self.path))
