"""Conceptual workload and linear assignment flow; symbols are illustrative."""
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle,FancyArrowPatch
from style import PALETTE as C,setup,save


def panel(ax,title):
    ax.set(xlim=(0,1),ylim=(0,1));ax.axis('off');ax.set_title(title,loc='left',pad=3,fontweight='normal')

def main():
    setup(); fig,axs=plt.subplots(2,2,figsize=(3.5,3.6));fig.subplots_adjust(left=.04,right=.98,top=.96,bottom=.04,wspace=.18,hspace=.34)
    a,b,c,d=axs.flat
    panel(a,'(a) Estimate work');a.text(.02,.82,'Exploration',fontweight='bold');a.text(.02,.59,r'$W_E=2(3\,\mathrm{m})\sum_f L_f q_f$',fontsize=6.1)
    a.text(.02,.32,'Search',fontweight='bold');a.text(.02,.09,r'$W_S=\max(0,A_{free}-A_{searched})$',fontsize=5.8)
    panel(b,'(b) Distribute roles');b.text(.03,.82,r'$p_E=W_E/(W_E+W_S)$',fontsize=6.2)
    for y,color,txt in [(.56,C['explorer'],'Explorer'),(.34,C['standard'],'Standard'),(.12,C['searcher'],'Searcher')]:
        b.add_patch(Rectangle((.04,y),.11,.12,facecolor=color,edgecolor='black',lw=.4));b.text(.2,y+.06,txt,va='center')
    panel(c,'(c) Score candidate pairs');c.text(.02,.79,r'$U_{ij}=\frac{V_j\prod_k F_{ijk}}{D_{ij}/v_{ref}+T_j}$',fontsize=6.1)
    left,bottom,w,h=.19,.06,.20,.16
    for i in range(3):
        c.text(.08,bottom+(2-i)*h+.08,f'D{i+1}',va='center',fontsize=6)
        for j in range(3):
            c.add_patch(Rectangle((left+j*w,bottom+(2-i)*h),w,h,facecolor='#edf3ee' if i==j else 'white',edgecolor='black',lw=.45))
            c.text(left+(j+.5)*w,bottom+(2-i+.5)*h,rf'$u_{{{i+1}{j+1}}}$',ha='center',va='center',fontsize=6)
    for j in range(3):c.text(left+(j+.5)*w,.56,f'T{j+1}',ha='center',fontsize=6)
    panel(d,'(d) Assign ordinary tasks');d.text(.02,.82,'Maximise total utility',fontsize=6.7);d.text(.02,.62,r'$\max\;\sum_{ij}U_{ij}x_{ij}$',fontsize=6.6)
    d.text(.02,.42,'At most one per UAV and task',fontsize=6.1);d.text(.02,.23,'Then check goal spacing',fontsize=6.1);d.text(.02,.04,'Checks / confirmations: priority pass',fontsize=5.7)
    save(fig,'figure2_allocation')
if __name__=='__main__':main()
