#!/usr/bin/env python3
"""Triangulate operator-selected surface pixels using original saved-frame metadata."""
import argparse,json,sys
from pathlib import Path
import numpy as np
from PIL import Image
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
from target_mapping.geometry import camera_pose,triangulate

def main():
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('input',type=Path);p.add_argument('--output',type=Path,required=True);p.add_argument('--config',type=Path,default=ROOT/'target_mapping/config.json');a=p.parse_args()
 d=json.loads(a.input.read_text());cfg=json.loads(a.config.read_text());source=d['pose_source']
 if source!='SIM_POSE_DEBUG':raise ValueError('manual input currently supports verified Gazebo debug metadata only; SLAM adapter unavailable')
 obs=d['observations'];assert len(obs)==2,'exactly two views required'
 contract=json.loads((ROOT/'target_mapping/input_contract.json').read_text());K=np.asarray(contract['camera']['K'],float).reshape(3,3)
 poses=[];resolved=[];run_id=None
 for o in obs:
  image=Path(o['image_path']).resolve();metadata=Path(o['metadata_jsonl']).resolve()
  if not image.is_file() or not metadata.is_file():raise ValueError('saved original image and metadata JSONL required')
  with Image.open(image) as im:
   if im.size!=(640,480):raise ValueError('image must be original 640x480')
   im.verify()
  candidates=[json.loads(line) for line in metadata.read_text().splitlines() if (metadata.parent/json.loads(line)['filename']).resolve()==image]
  if len(candidates)!=1:raise ValueError('image must uniquely match saved metadata entry')
  record=candidates[0];st=record['image_header_timestamp']['ns'];pm=record.get('pose_match',{});body=record.get('image_time_world_body_pose')
  if record.get('pose_source')!='gazebo_ground_truth' or record.get('original_frame_id')!='drone_0/camera_optical_frame' or body is None:raise ValueError('unverified image or pose source')
  if record.get('world_file_sha256') != contract['actual_launch']['world_sha256']:raise ValueError('scene provenance does not match current camera contract')
  camera=record.get('camera_configuration')
  if camera is None:
   session_file=metadata.parent/'session.json'
   if not session_file.is_file():raise ValueError('missing saved camera configuration')
   saved=json.loads(session_file.read_text())['camera'];ext=saved['fixed_extrinsic_body_to_camera_sensor'];pos=ext['translation_m'];angles=ext['rpy_rad'];nom=saved['nominal_intrinsics_from_sdf']
   camera={'pose_xyz_rpy':[pos['x'],pos['y'],pos['z'],angles['roll'],angles['pitch'],angles['yaw']],'width':nom['width_px'],'height':nom['height_px'],'horizontal_fov_rad':nom['horizontal_fov_rad']}
  if not np.allclose(camera['pose_xyz_rpy'],[.2,0,-.02,0,0,0],atol=1e-8) or camera['width']!=640 or camera['height']!=480 or abs(camera['horizontal_fov_rad']-1.2)>1e-8:raise ValueError('saved camera configuration differs from runtime camera contract')
  if pm.get('method')=='bracket_position_linear_quaternion_slerp':
   if max(pm['before_delta_seconds'],pm['after_delta_seconds'])>cfg['max_pose_delta_s']:raise ValueError('pose bracket too old')
  elif pm.get('method') in ('exact_timestamp','bounded_nearest_sample'):
   if abs(pm.get('time_error_seconds',1e9))>cfg['max_pose_delta_s']:raise ValueError('pose sample too old')
  else:raise ValueError('unsupported pose matching method')
  if run_id is not None and run_id!=record['run_id']:raise ValueError('different runs may have different world alignments')
  run_id=record['run_id'];xy=np.asarray(o['pixel_xy'],float)
  if xy.shape!=(2,) or not (0<=xy[0]<640 and 0<=xy[1]<480):raise ValueError('pixel outside image')
  pos=body['position_m'];q=body['quaternion_xyzw'];c,r=camera_pose([pos[k] for k in 'xyz'],[q[k] for k in 'xyzw'],cfg['camera_translation_base_m']);poses.append((c,r))
  resolved.append({'image_path':str(image),'metadata_jsonl':str(metadata),'image_stamp_ns':st,'pose_match':pm,'pixel_xy':xy.tolist(),'body_xyz_m':[pos[k] for k in 'xyz'],'body_quaternion_xyzw':[q[k] for k in 'xyzw']})
 if resolved[0]['image_stamp_ns']==resolved[1]['image_stamp_ns']:raise ValueError('views must be distinct exposures')
 result=triangulate(resolved[0]['pixel_xy'],resolved[1]['pixel_xy'],*poses[0],*poses[1],K,cfg)
 result.update({'track_id':str(d['track_id']),'state':'TENTATIVE','method':'MANUAL_CORRESPONDENCE','position_semantics':'visible_surface_proxy','pose_source':source,'observation_count':2,'uncertainty':'No calibrated uncertainty; thresholds are engineering initial values; manual identity and surface correspondence require review','input_file':str(a.input.resolve()),'observations':resolved,'camera_K':K.tolist(),'camera_D':contract['camera']['D'],'run_id':run_id})
 a.output.parent.mkdir(parents=True,exist_ok=True)
 if a.output.exists():raise FileExistsError('refusing to overwrite diagnostic')
 a.output.write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n');print(json.dumps(result,ensure_ascii=False))
if __name__=='__main__':main()
