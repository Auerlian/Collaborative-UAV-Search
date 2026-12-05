"""Extract a synchronised recorded map and mission frame; never uses truth for drone poses."""
import argparse, hashlib, json
from pathlib import Path

HERE=Path(__file__).resolve().parent

def read_frames(path):
    with path.open() as f:
        for line in f:
            try:
                d=json.loads(line)
                if isinstance(d.get('mission_t'),(int,float)):
                    yield d
            except (ValueError, TypeError):
                continue

def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--live',required=True,type=Path,help='Recorded run live/ directory')
    p.add_argument('--time',type=float,default=60,help='Desired mission simulation time (s)')
    p.add_argument('--out',type=Path,default=HERE/'data')
    p.add_argument('--max-skew',type=float,default=0.5,help='Maximum frame/map mission-time difference (s)')
    a=p.parse_args(); a.out.mkdir(parents=True,exist_ok=True)
    maps=[]
    for f in (a.live/'explore').glob('*.json'):
        try:
            d=json.loads(f.read_text());t=d.get('t')
            if isinstance(t,(float,int)):maps.append((abs(t-a.time),f,d))
        except (OSError,ValueError):pass
    if not maps: raise SystemExit('No timestamped exploration snapshots')
    _,mp,mapdata=min(maps,key=lambda item:item[0]);frames=list(read_frames(a.live/'frames.jsonl'))
    if not frames: raise SystemExit('No timestamped mission frames')
    frame=min(frames,key=lambda d:abs(d['mission_t']-mapdata['t']))
    delta=abs(frame['mission_t']-mapdata['t'])
    if delta>a.max_skew:raise SystemExit(f'Map/frame skew {delta:.3f}s exceeds {a.max_skew}s')
    nx,ny=mapdata['shape']; expected=nx*ny
    if any(len(mapdata[k])!=expected for k in ('codes','risk')):raise SystemExit('Invalid map data length')
    result={'provenance':{'run':a.live.parent.name,'map_file':mp.name,'map_sha256':sha(mp),
             'frames_sha256':sha(a.live/'frames.jsonl'),'mission_time_map_s':mapdata['t'],
             'mission_time_frame_s':frame['mission_t'],'skew_s':delta,
             'note':'Planner state; UAV nav estimates, not Gazebo truth. Map is a 2D mission projection.'},
            'map':mapdata,'frame':frame}
    (a.out/'snapshot.json').write_text(json.dumps(result,separators=(',',':'))+'\n')
    # End at first finished frame; if no finish is recorded, retain only observed frames.
    timeline=[]
    for d in frames:
        timeline.append({'t':d['mission_t'],'roles':{k:v.get('role') for k,v in d.get('drones',{}).items()},
                         'states':{k:v.get('state') for k,v in d.get('drones',{}).items()},
                         'work':d.get('work_m2')})
        if d.get('finished'):break
    (a.out/'timeline.json').write_text(json.dumps({'run':a.live.parent.name,'rows':timeline},separators=(',',':'))+'\n')
    print(f"Extracted {a.live.parent.name}: map {mapdata['t']:.3f}s; frame {frame['mission_t']:.3f}s; skew {delta:.3f}s; {len(timeline)} timeline frames")

if __name__=='__main__':main()
