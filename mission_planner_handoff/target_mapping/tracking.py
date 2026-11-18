"""Conservative frame-to-frame bearing association; no metric-distance merging."""
import math
import numpy as np

def iou(a,b):
 ix=max(0,min(a[2],b[2])-max(a[0],b[0]));iy=max(0,min(a[3],b[3])-max(a[1],b[1]));inter=ix*iy
 area=lambda x:max(0,x[2]-x[0])*max(0,x[3]-x[1])
 return inter/max(area(a)+area(b)-inter,1e-9)

def compatible(box,direction,track,cfg):
 old=track['bbox'];wh=np.array([box[2]-box[0],box[3]-box[1]])/np.maximum([old[2]-old[0],old[3]-old[1]],1.)
 if np.any(wh<.67) or np.any(wh>1.5):return False
 angle=math.degrees(math.acos(float(np.clip(np.dot(direction,track['ray']),-1,1))))
 # Both shape and direction required; overlapping boxes alone never merge.
 return angle<=cfg['track_max_bearing_change_deg'] and (iou(box,old)>=cfg['track_iou_min'] or angle<=cfg['track_tight_bearing_change_deg'])

def associate(boxes,directions,tracks,cfg):
 ids=list(tracks);matrix=np.array([[compatible(box,d,tracks[k],cfg) for k in ids] for box,d in zip(boxes,directions)],dtype=bool).reshape(len(boxes),len(ids))
 out=[]
 for j in range(len(boxes)):
  hits=np.flatnonzero(matrix[j]);
  if len(hits)==0:out.append(('new',None))
  elif len(hits)==1 and int(matrix[:,hits[0]].sum())==1:out.append(('matched',ids[hits[0]]))
  else:out.append(('ambiguous',None))
 return out
