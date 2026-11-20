"""Offline figure generation and session replay, sharing the live planning core."""
import argparse
import csv
import json
from pathlib import Path
import numpy as np

from .inputs import recorded_frames, session_inventory
from .region_map import HERE, RegionMap
from .viewpoint_planner import DecisionLog, Planner


def snapshot(p,d):
    return dict(world_sha256=p.m.sha,region=p.m.region,checked=np.flatnonzero(p.obs.checked).tolist(),
                occluded=np.flatnonzero(p.obs.occluded).tolist(),decision=d)


def export_maps(p, folder, stage):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.colors import ListedColormap, LinearSegmentedColormap
    m=p.m
    if stage=='before':
        fig,ax=plt.subplots(figsize=(9,6))
        for rid,r in m.regions.items():
            lo,hi=np.array(r['bounds'])
            ax.add_patch(plt.Rectangle(lo,*(hi-lo),fill=False))
            ax.text(*((lo+hi)/2),f"{rid}\n{r['type']}",ha='center',va='center',fontsize=7)
            for door in r['doorways']:
                ax.plot(*door['xy'],'o',ms=4,color='teal')
        ax.autoscale();ax.set_aspect('equal');ax.set_title('MA52 regions and inferred openings · SDF_DEBUG')
        fig.savefig(folder/'room_regions.png',dpi=140);plt.close(fig)
    occ=p.m.occupied.astype(float)
    observed=np.where(p.obs.checked,1.,np.where(p.obs.occluded,.5,0.))
    fields=[('observation_'+stage,observed,ListedColormap(['#3964aa','#e8b447','#248958']),'unseen / occluded now / checked'),
            ('search_priority_'+stage,p.obs.priority(),LinearSegmentedColormap.from_list('priority', ['#3b3b42','#ff7a08']),'heuristic priority')]
    if stage=='before':
        fields.append(('occupancy_map',occ,ListedColormap(['#faf9f5','#414950']),'free / intersects geometry'))
    lo,hi=np.array(m.regions[m.region]['bounds'])
    for name,values,cmap,legend in fields:
        fig,axes=plt.subplots(1,len(m.layers),figsize=(13,3.9),layout='constrained')
        for k,ax in enumerate(axes):
            valid=m.pilot if name=='occupancy_map' else m.free
            grid=np.where(valid,values,np.nan).reshape(*m.shape,len(m.layers))[:,:,k].T
            ax.set_facecolor('#c6c5c1')
            im=ax.imshow(grid,origin='lower',extent=[m.origin[0],m.limit[0],m.origin[1],m.limit[1]],
                         cmap=cmap,vmin=0,vmax=1,interpolation='nearest')
            ax.set(xlim=(lo[0],hi[0]),ylim=(lo[1],hi[1]),title=f'{m.layers[k,0]:g}–{m.layers[k,1]:g} m',xlabel='world x (m)')
        axes[0].set_ylabel('world y (m)')
        if name.startswith('search_'):
            fig.colorbar(im,ax=axes,shrink=.7)
        fig.suptitle(f'Room {m.region} · {legend} · {stage} · SDF_DEBUG')
        fig.savefig(folder/(name+'.png'),dpi=130);plt.close(fig)


def dump(path, value):
    path.write_text(json.dumps(value,indent=2,ensure_ascii=False)+'\n')


def run(args):
    m=RegionMap();p=Planner(m);out=args.out
    log=DecisionLog(out)
    try:
        dump(out/'parameters.json',{'map_source':'sdf_debug','world':str(m.world),'sha256':m.sha,
              'config':m.cfg,'K':m.k.tolist(),'geometry_counts':m.geometry_counts,'furniture_instances':m.furniture_count})
        dump(out/'regions.json',m.regions)
        export_maps(p,out,'before')
        xyz=m.spawn.copy();xyz[2]=1.05
        frame=dict(position=xyz.tolist(),quaternion=[0.,0.,0.,1.],K=m.k.tolist(),stamp=1_000_000_000,
               match={'method':'exact_timestamp','matched_stamp_ns':1_000_000_000},status='COMPLETE',
               optical_frame='drone_0/camera_optical_frame',age_s=0.,source='SIMULATED_OBSERVATION',count=None)
        first=dict(frame,source='OFFLINE_INITIAL',stamp=0)
        d,table=p.decide(m.spawn,0,args.policy);log.write(d,table,dict(first,position=m.spawn.tolist()),0)
        dump(out/'initial_snapshot.json',snapshot(p,{**d,'source':'OFFLINE_INITIAL'}))
        issues=[]
        recorded_image=None
        if args.mode=='history':
            dump(out/'session_inventory.json',session_inventory(m))
            frames=recorded_frames(m,args.session)
        elif args.mode=='observe':
            repeat={**frame,'stamp':2_000_000_000,'match':{'method':'exact_timestamp','matched_stamp_ns':2_000_000_000}}
            frames=[(frame,None),(repeat,None)]
        else:
            frames=[]
        for frame,reason in frames:
            if reason:
                issues.append(reason);continue
            try:
                added=p.obs.update(frame)
            except ValueError as exc:
                issues.append(str(exc));continue
            d,table=p.decide(frame['position'],frame['stamp'],args.policy)
            log.write(d,table,frame,added)
            d={**d,'source':frame['source'],'run_id':frame.get('run_id')}
            recorded_image=frame.get('image')
        export_maps(p,out,'after')
        dump(out/'snapshot.json',{**snapshot(p,d),'recorded_image':recorded_image})
        dump(out/'rejected_frames.json',issues)
        with (out/'cells.csv').open('w',newline='') as f:
            w=csv.writer(f);w.writerow(['i','j','layer','region','x','y','z','occupied','pilot_eligible','visible_now','checked','occluded_now','priority'])
            for i,pt in enumerate(m.xyz):
                allowed=bool(m.free[i]);w.writerow([*m.indices[i],m.ids[i],*pt,int(m.occupied[i]),allowed,
                        bool(p.obs.visible[i]),bool(p.obs.checked[i]),bool(p.obs.occluded[i]),p.obs.priority()[i] if allowed else ''])
        print(f'{out}: regions={len(m.regions)} eligible={sum(m.free)} checked={sum(p.obs.checked)} decisions={log.sequence} rejected={len(issues)}')
    finally:
        log.close()


if __name__=='__main__':
    ap=argparse.ArgumentParser()
    ap.add_argument('mode',choices=['map','observe','history'])
    ap.add_argument('--out',type=Path,required=True,help='new output directory')
    ap.add_argument('--session',type=Path)
    ap.add_argument('--policy',choices=['coverage_only','search_priority'],default='search_priority')
    args=ap.parse_args()
    if args.mode=='history' and not args.session:
        ap.error('history requires --session')
    run(args)
