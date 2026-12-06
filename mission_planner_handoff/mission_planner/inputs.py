"""Verify MA52 provenance and read saved RGB exposures without changing sessions."""
from datetime import datetime
import json
from pathlib import Path
import re
import xml.etree.ElementTree as ET
import numpy as np
from PIL import Image

from .region_map import ROOT, digest


def environment_signature(path):
    world = ET.parse(path).find('world')
    def signature(node):
        text = (node.text or '').strip()
        if '/ma52_scene/.runtime/models/' in text:
            text = 'package://assets/'+text.split('/ma52_scene/.runtime/models/',1)[1]
        elif text.startswith('/') and '/ma52_scene/' in text:
            text = 'package://'+text.split('/ma52_scene/',1)[1]
        elif text.startswith('/') and '/models/' in text:
            # Generated worlds name local props by absolute path; the launch copy points them at this
            # checkout (simulation.relocate_model_uris), so compare them independent of location.
            text = 'repo://models/'+text.rsplit('/models/',1)[1]
        return node.tag, sorted(node.attrib.items()), text, [signature(child) for child in node]
    # Never access poses of figures. The UAV is validated by its separate model hash.
    return [signature(n) for n in world if n.tag in ('include','frame') or
            (n.tag=='model' and not n.get('name','').startswith(('human_', 'drone_')))]


def verify_run(m, info, live=False):
    world, run = info['world'], info['run_id']
    generated = getattr(m, 'map_source', 'sdf_debug') == 'generated_sdf'
    selection = 'generated' if generated else 'ma52'
    model_sha = getattr(m, 'drone_model_sha256', m.cal.get('modified_camera_pose', {}).get('sha256'))
    if (not re.fullmatch(r'run_[0-9A-Za-z_]+',run) or info.get('pose_source')!='gazebo_ground_truth'
            or world.get('selection')!=selection or world.get('source_sha256')!=m.sha
            or world.get('drone_model_sha256')!=model_sha):
        raise ValueError('scene, UAV, run or pose source mismatch')
    copy = ROOT / 'current_others/logs' / (run+f'_{selection}_launched.sdf')
    launched_hash = world.get('launched_file_sha256')
    if digest(copy)!=launched_hash or environment_signature(copy)!=environment_signature(m.world):
        raise ValueError('archived launched world does not match environment')
    if live:
        state = json.loads((ROOT/'current_others/logs/simulation_state.json').read_text())
        if not state['active'] or state['run_id']!=run or digest(world['launched_file'])!=launched_hash:
            raise ValueError('live simulation or work copy mismatch')
    cam=world['fixed_camera']
    if generated:
        expected_pose = m.cal['camera_pose_xyz_rpy']
        expected_size = (m.cal['resolution']['width'], m.cal['resolution']['height'])
        expected_fov = m.cal['horizontal_fov']['rad']
    else:
        expected_pose, expected_size, expected_fov = [.2,0,-.02,0,0,0], (640,480), 1.2
    if (not np.allclose(cam['pose_xyz_rpy'], expected_pose) or
            (cam['width'],cam['height'])!=expected_size or abs(cam['horizontal_fov_rad']-expected_fov)>1e-6):
        raise ValueError('unexpected fixed camera')
    return launched_hash


def session_inventory(m):
    result = []
    for folder in sorted((ROOT/'raw_photo').glob('session_*')):
        row = dict(session=folder.name)
        try:
            info=json.loads((folder/'session.json').read_text())
            w=info.get('world') or {}
            row.update(scene=w.get('selection'),source_sha256=w.get('source_sha256'),
                       launched_sha256=w.get('launched_file_sha256'),pose_source=info.get('pose_source'))
            verify_run(m,info)
            row['status']='VERIFIED_MA52'
        except (ValueError, KeyError, TypeError, OSError) as e:
            row.update(status='EXCLUDED',reason=str(e))
        result.append(row)
    return result


def recorded_frames(m, folder):
    info = json.loads((folder/'session.json').read_text())
    launched = verify_run(m,info)
    for line in (folder/'metadata.jsonl').read_text().splitlines():
        try:
            r = json.loads(line)
            result = r['yolo']['result']
            stamp = r['image_header_timestamp']['ns']
            if (r['run_id']!=info['run_id'] or r['world_file_sha256']!=m.sha or
                    r['launched_world_sha256']!=launched or r['world']!='ma52' or
                    r['pose_source']!='gazebo_ground_truth' or r['pose_frame_id']!='map' or
                    r['pose_child_frame_id']!='drone_0' or (r['width'],r['height'],r['encoding'])!=(640,480,'rgb8') or
                    result.get('image_timestamp_ns')!=stamp or result.get('status')!='COMPLETE' or
                    not isinstance(result.get('detections'),list)):
                raise ValueError('incomplete or incompatible frame')
            path=(folder/r['filename']).resolve()
            if not path.is_relative_to(folder.resolve()):
                raise ValueError('invalid image path')
            with Image.open(path) as img:
                if img.size!=(640,480) or img.mode!='RGB':
                    raise ValueError('unexpected RGB format')
                img.load()
            pose=r['image_time_world_body_pose']
            age=(datetime.fromisoformat(r['save_key_event_utc'])-datetime.fromisoformat(r['image_received_utc'])).total_seconds()
            yield dict(stamp=stamp,match=r['pose_match'],position=[pose['position_m'][k] for k in 'xyz'],
                    quaternion=[pose['quaternion_xyzw'][k] for k in 'xyzw'],K=m.k.tolist(),status=result['status'],
                    optical_frame=r['original_frame_id'],age_s=age,count=len(result['detections']),source='RECORDED_RGB',
                    run_id=info['run_id'],launched_sha256=launched,image=str(path)), None
        except (KeyError,TypeError,ValueError,OSError) as e:
            yield None,str(e)
