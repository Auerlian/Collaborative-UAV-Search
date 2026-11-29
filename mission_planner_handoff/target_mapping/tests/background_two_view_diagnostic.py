"""Manually selected stationary room corner; never interpreted as a person."""
import json,sys
from pathlib import Path
import numpy as np
from PIL import Image,ImageDraw
ROOT=Path(__file__).resolve().parents[2];sys.path.insert(0,str(ROOT))
from target_mapping.geometry import camera_pose,triangulate
p=ROOT/'target_mapping/runs/pilot_20261115';src=p/'recorded_views';records=[json.loads(l) for l in (src/'metadata.jsonl').read_text().splitlines()];cfg=json.loads((ROOT/'target_mapping/config.json').read_text());K=np.array(json.loads((ROOT/'target_mapping/input_contract.json').read_text())['camera']['K']).reshape(3,3)
a,b=records[4],records[5];pixels=[[365.,79.],[54.,23.]];poses=[]
for d in [a,b]:
 body=d['image_time_world_body_pose'];poses.append(camera_pose([body['position_m'][k] for k in 'xyz'],[body['quaternion_xyzw'][k] for k in 'xyzw']))
out=triangulate(pixels[0],pixels[1],*poses[0],*poses[1],K,cfg)
out.update({'classification':'BACKGROUND_ROOM_CORNER_ONLY','method':'MANUAL_CORRESPONDENCE_DIAGNOSTIC','is_person':False,'pose_source':'SIM_POSE_DEBUG','image_stamp_ns':[a['image_header_timestamp']['ns'],b['image_header_timestamp']['ns']],'image_files':[a['filename'],b['filename']],'pixels':pixels,'warning':'Manual correspondences are approximate; threshold is engineering initial value and reprojection residual alone does not prove absolute accuracy.'});(p/'background_geometry.json').write_text(json.dumps(out,indent=2)+'\n')
canvas=Image.new('RGB',(1280,510),'white');draw=ImageDraw.Draw(canvas)
for i,(d,xy) in enumerate(zip([a,b],pixels)):
 im=Image.open(src/d['filename']).convert('RGB');canvas.paste(im,(i*640,0));x,y=xy[0]+i*640,xy[1];draw.ellipse((x-8,y-8,x+8,y+8),outline='red',width=3);draw.line((x-13,y,x+13,y),fill='red',width=2);draw.line((x,y-13,x,y+13),fill='red',width=2)
draw.text((6,486),'BACKGROUND CORNER ONLY | manual point pair | SIM_POSE_DEBUG | not a human',fill='black');canvas.save(p/'background_correspondence.png');print(json.dumps(out,indent=2))
