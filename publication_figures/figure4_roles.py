"""Recorded per-drone role timeline and mission-node workload estimates."""
import json
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle,Patch
from style import ROOT,PALETTE as C,setup,save


def main():
    setup();data=json.loads((ROOT/'data/timeline.json').read_text());rows=data['rows'];times=[r['t'] for r in rows]
    if not rows:raise SystemExit('No recorded frames')
    names=sorted({name for r in rows for name in r['roles']}); end=times[-1]
    fig,(a,b)=plt.subplots(2,1,figsize=(3.5,2.9),gridspec_kw={'height_ratios':[1,1.35]},sharex=True);fig.subplots_adjust(left=.17,right=.98,top=.96,bottom=.30,hspace=.26)
    for idx,name in enumerate(names):
        segments=[]
        for i,row in enumerate(rows[:-1]):
            dt=times[i+1]-row['t']
            role=row['roles'].get(name)
            state=row.get('states',{}).get(name)
            color=C[role] if state == 'flying' and role in ('explorer','standard','searcher') else '#d8d8d8'
            if not 0 < dt <= 2:
                continue
            if segments and segments[-1][2] == color and abs(segments[-1][1]-row['t']) < 1e-6:
                segments[-1]=(segments[-1][0],times[i+1],color)
            else:
                segments.append((row['t'],times[i+1],color))
        for start,stop,color in segments:
            a.add_patch(Rectangle((start,len(names)-1-idx-.32),stop-start,.64,fc=color,ec='none'))
    a.set_yticks(range(len(names)),[f'D{n.removeprefix("drone")}' for n in reversed(names)])
    a.set_ylim(-.5,len(names)-.5);a.set_title('(a) Role by UAV',loc='left',pad=3)
    for key,color,label in [('explore',C['explore'],'Explore work'),('search',C['search'],'Search work')]:
        x=[];y=[]
        for r in rows:
            w=r.get('work') or {};value=w.get(key)
            if isinstance(value,(int,float)):x.append(r['t']);y.append(value)
        if x:b.step(x,y,where='post',color=color,label=label,lw=1)
    b.set_title('(b) Estimated work remaining',loc='left',pad=3);b.set_ylabel(r'Area (m$^2$)');b.set_xlabel('Mission simulation time (s)');b.set_xlim(0,max(end,1));b.grid(axis='y',color='#dddddd',lw=.4)
    fig.legend(handles=[Patch(fc=C[k],label=k.title()) for k in ('explorer','standard','searcher')] + [Patch(fc='#d8d8d8',label='Not flying / unknown')],ncol=2,loc='lower center',bbox_to_anchor=(.5,.01),frameon=False,columnspacing=.9,handlelength=.8,handletextpad=.3)
    b.legend(loc='upper right',frameon=False,ncol=1,handlelength=1.2)
    save(fig,'figure4_roles')
if __name__=='__main__':main()
