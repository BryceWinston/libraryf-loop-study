"""Replot paired discrepancies, including every held-out offset.
Requires matplotlib 3.6+ and numpy. No bag access or measurement changes."""
import os,json,argparse
from pathlib import Path
import numpy as np
os.environ.setdefault('MPLBACKEND','Agg')
import matplotlib as mpl
from matplotlib import pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.ticker import NullLocator
mpl.rcParams.update({'font.family':'DejaVu Sans','font.size':8.8,'axes.titlesize':10.1,'axes.labelsize':9.,
 'xtick.labelsize':8.,'ytick.labelsize':8.,'pdf.fonttype':42,'ps.fonttype':42,'svg.fonttype':'none',
 'svg.hashsalt':'field-sensor-shift','axes.linewidth':.62,'figure.facecolor':'white','axes.unicode_minus':True})
ink='#132d42';history='#71798c';ocean='#00786f';negative='#c44923';rules='#d8e2e7'
def draw(source,destination):
    dataset=json.loads(source.read_bytes())
    fig=plt.figure(figsize=(8.2,6.35),dpi=130)
    fig.text(.017,.957,'Field   /   Position difference along the route',color=ink,weight='bold',fontsize=13.3)
    fig.text(.018,.923,'Each run is compared with the same version using every message. No surveyed positions are available.',
            color='#425a68',fontsize=8.7)
    handles=[Line2D([],[],marker='o',markeredgecolor=history,markeredgewidth=1.12,markerfacecolor='white',lw=0,label='M244'),
       Line2D([],[],marker='o',markerfacecolor=ocean,markeredgecolor='white',lw=0,label='M260'),
       Line2D([],[],marker='^',markerfacecolor=negative,markeredgecolor='white',lw=0,label='M260 higher by over 1 cm')]
    fig.legend(handles=handles,loc='center left',bbox_to_anchor=(.007,.883),handletextpad=.33,columnspacing=1.5,ncol=3,frameon=False,labelcolor=ink,fontsize=8.6)
    for panel,(family,count,tag,caption) in enumerate([('shift',9,'P','A    Development cases'),('offset',6,'B','B    Cases tested after version selection')]):
        data=dataset[family]['records']
        nums=list(range(1,10))if count==9 else list(range(1,12,2))
        groups=['2','6']
        keys=[tag+k+'r'+str(i)for k in groups for i in nums]
        assert len(keys)==2*count and set(keys)==set(data)-{'Clean','P2r0','P6r0'}
        raw=np.asarray([[data[k][v]['common']['p90']for v in ['M244','M260']]for k in keys])
        assert np.isfinite(raw).all()and raw.min()>.1 and raw.max()<300
        bottom=.535-.390*panel
        fig.text(.019,bottom+.297,caption,color=ink,fontsize=10.3,weight='bold')
        fig.text(.978,bottom+.297,'Median     %.2f m   to   %.2f m'%tuple(np.median(raw,axis=0)),ha='right',color=ink,fontsize=9.4)
        for g,k in enumerate(groups):
            left=.090+.466*g
            y=raw[g*count:(g+1)*count,:]
            ax=fig.add_axes([left,bottom,.421,.227])
            ax.set_yscale('log');ax.set_ylim(.12,260);ax.set_xlim(.35,count+.65)
            ax.set_yticks([.2,1,5,20,100],['0.2','1','5','20','100'])
            ax.yaxis.set_minor_locator(NullLocator())
            ax.set_xticks(range(1,count+1),list(map(str,nums)))
            ax.set_axisbelow(True)
            ax.grid(axis='y',color=rules,lw=.60)
            ax.set_title('Mask '+k,loc='left',pad=4.3,fontsize=8.7,color=ink)
            for side in ('right','top','left'):ax.spines[side].set_visible(False)
            ax.spines['bottom'].set_color('#a4b5c1')
            ax.tick_params(length=0,pad=3.2,labelcolor=ink)
            if g==0:ax.set_ylabel('P90  (m, log scale)',labelpad=5,color=ink)
            for i,(a,b)in enumerate(y,1):
                # A slight horizontal offset separates coincident measurements.
                d=.077*count/9.
                bad=b>a+.01
                ax.plot([i-d,i+d],[a,b],zorder=2,color='#8fabb4',lw=.95)
                ax.scatter([i-d],[a],s=29,zorder=3,facecolor='white',edgecolor=history,lw=1.)
                ax.scatter([i+d],[b],s=38 if bad else 31,zorder=4,marker='^'if bad else 'o',
                       facecolor=negative if bad else ocean,edgecolor='white',lw=.55)
    fig.text(.019,.062,'Each number is the shift index within one mask. Panel A uses tenths of the interior recording, panel B odd twelfths.',
             color='#425a68',fontsize=8.15)
    fig.text(.019,.034,'P90 is computed from 3D differences sampled once per second. Smaller values mean closer agreement with the complete replay.',
             color='#425a68',fontsize=8.15)
    destination.mkdir(parents=True,exist_ok=True)
    fig.savefig(destination/'timing.png',dpi=316,metadata={'Software':'Matplotlib'})
    fig.savefig(destination/'timing.pdf',metadata={'Creator':'Matplotlib','CreationDate':None,'ModDate':None})
    plt.close(fig)
if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('json',type=Path)
    parser.add_argument('out',type=Path)
    opt=parser.parse_args()
    draw(opt.json,opt.out)
