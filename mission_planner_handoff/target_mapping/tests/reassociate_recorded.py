"""Offline exercise of conservative association on real pilot bearing logs (no identity truth)."""
import csv,json,sys
from collections import defaultdict,Counter
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parents[2];sys.path.insert(0,str(ROOT))
from target_mapping.tracking import associate
p=ROOT/'target_mapping/runs/pilot_20261115';cfg=json.loads((ROOT/'target_mapping/config.json').read_text());frames=defaultdict(list)
with (p/'target_observations.csv').open() as f:
 for r in csv.DictReader(f):
  if r['state']=='BEARING_ONLY':frames[int(r['image_stamp_ns'])].append(r)
tracks={};nextid=1;counts=Counter();samples=[]
for stamp,rows in sorted(frames.items()):
 now=stamp*1e-9;active={k:v for k,v in tracks.items() if 0<=now-v['time']<=cfg['track_timeout_s']};boxes=[json.loads(r['bbox_xyxy']) for r in rows];rays=[np.array(json.loads(r['ray_world_unit'])) for r in rows]
 for r,box,d,(state,tid) in zip(rows,boxes,rays,associate(boxes,rays,active,cfg)):
  counts[state]+=1
  if state=='ambiguous':continue
  if state=='new':tid=nextid;nextid+=1
  tracks[tid]={'bbox':box,'ray':d,'time':now};samples.append({'stamp_ns':stamp,'old_id':r['track_id'],'new_id':tid,'state':state})
out={'source':'real SIM_POSE_DEBUG pilot log, offline reassociation; not identity ground truth','frames':len(frames),'observations':sum(counts.values()),'association_counts':dict(counts),'old_track_ids':len({r['old_id'] for r in samples}),'new_track_ids':nextid-1,'limitations':'Lower track count does not prove identity accuracy; user must validate crossing and similar objects.'}
(p/'reassociation_summary.json').write_text(json.dumps(out,ensure_ascii=False,indent=2)+'\n');print(json.dumps(out,indent=2))
with (p/'reassociated_tracks.csv').open('w',newline='') as f:
 w=csv.DictWriter(f,fieldnames=['stamp_ns','old_id','new_id','state']);w.writeheader();w.writerows(samples)
