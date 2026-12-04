"""Four synchronised spatial representations from one recorded mission frame."""
import json
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap,BoundaryNorm
from matplotlib.lines import Line2D
from matplotlib.patches import Patch, Rectangle
from matplotlib.collections import PatchCollection
from style import ROOT,PALETTE as C,setup,save


def main():
    setup();record=json.loads((ROOT/'data/snapshot.json').read_text()); m=record['map']; frame=record['frame']; nx,ny=m['shape']
    codes=np.fromiter((int(x) for x in m['codes']),np.uint8).reshape(nx,ny).T
    risk=np.fromiter((int(x) for x in m['risk']),np.uint8).reshape(nx,ny).T
    ox,oy=m['origin'];res=m['res'];extent=[ox,ox+nx*res,oy,oy+ny*res]
    coords=np.argwhere(codes>0); ymin,xmin=coords.min(axis=0);ymax,xmax=coords.max(axis=0)
    bounds=[ox+max(xmin-5,0)*res,ox+min(xmax+6,nx)*res,oy+max(ymin-5,0)*res,oy+min(ymax+6,ny)*res]
    occupancy=np.where(codes==4,2,np.where(codes>0,1,0))
    taskbase=np.where(codes==4,2,np.where(codes>0,1,0))
    riskview=np.where(codes==0,0,np.where(codes==4,1,np.where(risk>0,risk+1,5)))
    maps=[(occupancy,['#ffffff','#eaece8',C['occupied']]),
          (codes,[C['unknown'],C['free'],C['searched'],C['frontier'],C['occupied']]),
          (taskbase,['#ffffff','#f3f3ef',C['occupied']]),
          (riskview,['#ffffff',C['occupied'],C['low'],C['medium'],C['high'],'#f1f1ed'])]
    fig,axes=plt.subplots(2,2,figsize=(3.5,4.05)); fig.subplots_adjust(left=.08,right=.98,bottom=.19,top=.96,hspace=.22,wspace=.10)
    names=['(a) Occupancy','(b) Coverage and frontiers','(c) Tasks','(d) Risk levels']
    for ax,(array,colors),name in zip(axes.flat,maps,names):
        # Merge consecutive same-colour cells into vector rectangles. Unknown is white background.
        for code in range(1,len(colors)):
            rectangles=[]
            for row in range(array.shape[0]):
                mask=array[row]==code
                edges=np.diff(np.r_[False,mask,False].astype(np.int8))
                for start,end in zip(np.flatnonzero(edges==1),np.flatnonzero(edges==-1)):
                    rectangles.append(Rectangle((ox+start*res,oy+row*res),(end-start)*res,res))
            if rectangles:
                ax.add_collection(PatchCollection(rectangles,facecolor=colors[code],edgecolor='none',linewidth=0))
        ax.set_xlim(bounds[:2]);ax.set_ylim(bounds[2:]);ax.set_aspect('equal');ax.set_title(name,pad=2)
        ax.tick_params(length=2,pad=1);ax.locator_params(axis='x',nbins=3);ax.locator_params(axis='y',nbins=3)
        for drone in frame.get('drones',{}).values():
            pose=drone.get('nav')
            if pose and len(pose)>=2:ax.plot(pose[0],pose[1],marker='^',ms=3.4,mec='black',mew=.35,mfc=C['explore'],zorder=5)
    seen=set()
    for t in frame.get('tasks',[]):
        if t.get('status') not in ('running','pending') or t.get('kind') not in ('search','explore','confirm') or not t.get('xy'):continue
        xy=t['xy']; k=(t['kind'],round(xy[0],1),round(xy[1],1))
        if k in seen:continue
        seen.add(k);kind=t['kind']; mk={'explore':'D','search':'o','confirm':'s'}[kind]
        axes[1,0].plot(*xy,marker=mk,ms=3.6,mfc='white',mec=C[kind],mew=.8,linestyle='none',zorder=4)
    legends=[Line2D([],[],marker='^',ms=4,mfc=C['explore'],mec='black',mew=.35,ls='',label='UAV (SLAM)'),
        Patch(fc=C['occupied'],label='Occupied'),Patch(fc=C['searched'],label='Est. searched'),Patch(fc=C['frontier'],label='Frontier'),
        Line2D([],[],marker='D',ms=4,mfc='white',mec=C['explore'],ls='',label='Explore task'),
        Line2D([],[],marker='o',ms=4,mfc='white',mec=C['search'],ls='',label='Search task'),
        Patch(fc=C['low'],label='Low risk'),Patch(fc=C['medium'],label='Medium risk'),Patch(fc=C['high'],label='High risk')]
    fig.legend(handles=legends,ncol=3,loc='lower center',bbox_to_anchor=(.5,.025),frameon=False,columnspacing=.8,handletextpad=.3)
    save(fig,'figure1_spatial')
if __name__=='__main__':main()
