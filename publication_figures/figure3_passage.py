"""Schematic of passage coordination. Dimensions and trajectories are not measurements."""
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle,Patch
from matplotlib.lines import Line2D
from style import PALETTE as C,setup,save


def environment(ax):
    ax.set(xlim=(0,10),ylim=(0,5),aspect='equal');ax.axis('off')
    # A vertical wall with an actual opening between y=2 and y=3.
    for x0,y0,x1,y1 in [(0,0,10,0),(0,5,10,5),(0,0,0,5),(10,0,10,5),(5,0,5,2),(5,3,5,5)]:
        ax.plot([x0,x1],[y0,y1],color='#252525',lw=1.1,solid_capstyle='butt',zorder=3)
    ax.add_patch(Rectangle((4.45,1.65),1.1,1.7,fc=C['high'],ec='none',alpha=.55,zorder=0))

def drone(ax,x,y,label):
    ax.plot(x,y,marker='^',mfc=C['explore'],mec='black',ms=5,mew=.45,zorder=4)
    ax.annotate(label,(x,y),xytext=(0,5),textcoords='offset points',ha='center',fontsize=6)

def arrow(ax,x0,x1,y,color,ls='-'):
    ax.annotate('',xy=(x1,y),xytext=(x0,y),arrowprops=dict(arrowstyle='->',color=color,lw=.9,ls=ls,shrinkA=0,shrinkB=0))

def main():
    setup();fig,axes=plt.subplots(2,1,figsize=(3.5,3.6));fig.subplots_adjust(left=.04,right=.98,top=.96,bottom=.18,hspace=.33)
    for ax in axes:environment(ax)
    a,b=axes;a.set_title('(a) Approaching the same passage',loc='left',pad=3);b.set_title('(b) Reservation and yielding',loc='left',pad=3)
    drone(a,2,2.5,'D1');drone(a,8,2.5,'D2');arrow(a,2.4,4.7,2.5,C['explore']);arrow(a,7.6,5.3,2.5,C['search'])
    drone(b,4.15,2.5,'D1');drone(b,7.9,3.75,'D2')
    arrow(b,4.5,6.5,2.5,C['explore']);b.plot([7.7,6.6,6.6],[3.7,3.7,2.9],color=C['search'],ls='--',lw=.9)
    b.plot([4.8,5.3,5.8,6.3],[2.5]*4,marker='o',mfc='white',mec=C['explore'],mew=.6,ms=2,ls='none')
    fig.legend(handles=[Patch(fc=C['high'],alpha=.55,label='Doorway risk'),
        Line2D([],[],color=C['explore'],lw=.9,label='Reserved route'),
        Line2D([],[],color=C['search'],ls='--',lw=.9,label='Yield / approach'),
        Line2D([],[],marker='o',mfc='white',mec=C['explore'],ls='',ms=3,label='Waypoint')],
        loc='lower center',bbox_to_anchor=(.5,.015),ncol=2,frameon=False,columnspacing=1.4,handletextpad=.4)
    save(fig,'figure3_passage')
if __name__=='__main__':main()
