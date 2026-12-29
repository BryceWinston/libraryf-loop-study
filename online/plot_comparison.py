"""Create matched technical plots directly from original data arrays."""
import os,sys
from pathlib import Path as P
os.environ.update(OMP_NUM_THREADS='1',OPENBLAS_NUM_THREADS='1')
import numpy as np
import json,hashlib,gc
import matplotlib as mpl
mpl.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.ticker import MultipleLocator
from matplotlib.patches import Rectangle
def digest(p):
    h=hashlib.sha256()
    with p.open('rb')as f:
        for b in iter(lambda:f.read(1048576),b''):h.update(b)
    return h.hexdigest()
def read(p):return json.loads(p.read_bytes())
def pair(kit,reference,candidate,visits,out,dpi=132):
    kit=P(kit).resolve();root=P(out).resolve();root.mkdir(exist_ok=False,parents=True)
    raw=[P(z).resolve()for z in (reference,candidate)]
    cfg=kit/'library-compare.json';params=read(cfg);report=read(P(visits))
    assert digest(cfg)==report['config_sha256']
    records=[]
    for p in raw:
        outline=read(p/'outline.json');info=read(p/'passes.json')
        assert digest(cfg)==outline['config_sha256']and info['label']==outline['label']
        dx=report['results'][info['label']]
        assert dx['views_sha256']==info['source_sha256']
        assert digest(p/'points.xyz')==outline['points_sha256']
        x=np.memmap(p/'points.xyz',mode='r',dtype='<f4').reshape(-1,3)
        assert len(x)==outline['points']
        layers=[]
        for i,a in enumerate(info['events']):
            src=p/f'pass{i}.npz'
            assert digest(src)==a['hash']
            with np.load(src,allow_pickle=False)as data:pts=data['points']
            assert len(pts)==dx['points'][i]==a['count'] and np.isfinite(pts).all()
            layers.append(pts)
        records.append((outline['bands'][0],dx,x,layers))
    ink='#132D3A';soft='#456272';green='#006E63';line='#DAE4E8';hue=['#005AA5','#E15B0E']
    mpl.rcParams.update({'font.family':'DejaVu Sans','font.size':10.5,'text.color':ink,'axes.labelcolor':soft,
        'xtick.color':soft,'ytick.color':soft,'axes.edgecolor':line,'axes.spines.top':False,'axes.spines.right':False,
        'xtick.major.size':0,'ytick.major.size':0,'axes.axisbelow':True,'figure.facecolor':'white'})
    def opening(page,title,note):
        f=plt.figure(figsize=(14.4,9.5))
        f.text(.055,.946,'LIBRARYF     /     M20 PRO                                       ROS 2     /     1× RECORDING REPLAY',
               color=green,fontsize=11,weight='bold')
        f.text(.947,.946,page,ha='right',color=soft,weight='bold')
        f.text(.054,.887,title,fontsize=23,weight='bold')
        f.text(.055,.847,note,color=soft,fontsize=12)
        return f
    def frame(ax,box,xstep,ystep,ytitle):
        ax.set_xlim(*box[:2]);ax.set_ylim(*box[2:]);ax.set_xlabel('Map x  (m)');ax.set_ylabel(ytitle)
        ax.grid(color=line,lw=.65,alpha=.72);ax.xaxis.set_major_locator(MultipleLocator(xstep))
        ax.yaxis.set_major_locator(MultipleLocator(ystep))
        ax.tick_params(pad=5,labelsize=9.3)
    def save(f,name):
        f.savefig(root/(name+'.png'),dpi=int(dpi),metadata={'Software':'Matplotlib'})
        plt.close(f);gc.collect()
    names=('Upstream','Ordered loop closure')
    for page in (1,3):
        facade=page==1
        if facade:
            f=opening('01 / 03','Main library     ·     Four independent walls',
                'Same map coordinates, crop and scale. Points at heights from 2 to 14 m. The fit does not enforce right angles.')
            box=params['building']['side_roi']
        else:
            f=opening('03 / 03','Surroundings     ·     Saved maps',
                'All heights. The box marks the same library crop as the first plot. Neither point cloud is aligned to the other.')
            box=[-90,205,-265,40]
        l,r,bt,tp=box
        for i,(fit,ref,xyz,views)in enumerate(records):
            x=.072+.484*i
            ax=f.add_axes([x,.208 if facade else .152,.388,.585 if facade else .642])
            color=green if i else ink
            ax.set_title(names[i],loc='left',fontsize=15,pad=12,weight='bold',color=color)
            mask=(xyz[:,0]>=l)&(xyz[:,0]<r)&(xyz[:,1]>=bt)&(xyz[:,1]<tp)
            if facade:mask&=(xyz[:,2]>=2)&(xyz[:,2]<14)
            pts=xyz[mask]
            ax.scatter(pts[:,0],pts[:,1],s=.96 if facade else .40,color=ink,lw=0,alpha=.38 if facade else .22,rasterized=True)
            ax.set_aspect('equal',adjustable='box')
            frame(ax,box,25 if facade else 50,25 if facade else 50,'Map y  (m)')
            if facade:
                assert fit['valid'] and fit['z_m']==[2,14]
                f.text(x,.121,f"Largest corner deviation    {fit['largest_angle_error']:.2f}°",color=color,fontsize=14,weight='bold')
                f.text(x,.087,f"Longest / shortest side    {fit['length_ratio']:.4f}        Wall residual    {fit['p90_mean']:.2f} m",fontsize=10.6)
                f.text(x,.057,f"{len(pts):,} plotted points",color=soft,fontsize=10)
            else:
                a,b,c,d=params['building']['side_roi']
                ax.add_patch(Rectangle((a,c),b-a,d-c,lw=1.2,ec=green,fill=False))
                f.text(x,.056,f"{len(pts):,} points in frame     /     {len(xyz)-len(pts):,} outside",fontsize=11)
        if facade:f.text(.072,.019,'Wall residual is the average of four P90 values for segment medians. These describe map geometry without surveyed coordinates.',color=soft,fontsize=9.5)
        save(f,'facades'if facade else'overview')
    f=opening('02 / 03','Upper bend     ·     Repeat observations',
              'Same x–z projection and magnification for both runs. No shift, flattening or height correction in the plot.')
    low,high=params['roi_xy'][:2]
    for i,(fit,r,xyz,views)in enumerate(records):
        col=green if i else ink
        ax=f.add_axes([.08,.543-.33*i,.853,.222])
        frame(ax,(low,high,-2.6,.2),10,.5,'Map z  (m)')
        if i==0:ax.set_xlabel('')
        ax.set_title(names[i],weight='bold',loc='left',pad=11,fontsize=14,color=col)
        stats=r['scales']['0.75']['same_cells']['low_height_abs_m']
        ax.text(1.,1.066,f"P90   {100*stats['p90']:.2f} cm     /     {stats['count']} shared cells",ha='right',
            transform=ax.transAxes,weight=700,fontsize=12,color=col)
        for j,z in enumerate(views):
            ax.scatter(z[:,0],z[:,2],s=.98,marker='.',alpha=.115,lw=0,color=hue[j],rasterized=True)
        outside=sum(int(((z[:,2]> .2)|(z[:,2]<-2.6)).sum())for z in views)
        if outside:
            ax.text(1.,-.196,f'{outside:,} returns outside the common vertical limits',transform=ax.transAxes,
                    ha='right',fontsize=9,color=soft)
    f.text(.08,.102,'First pass     0–115 s',color=hue[0],weight=700,fontsize=12)
    f.text(.40,.102,'Return     824–950 s',color=hue[1],weight=700,fontsize=12)
    f.text(.08,.059,'Sensor range 1–11 m, relative height −1.4 to −0.2 m. The plots include all returns passing the same spatial and time filters.',fontsize=10,color=soft)
    f.text(.08,.03,'The statistic uses 0.75 m cells in both runs and the absolute difference in 15th-percentile height between passes. Grid selection is independent of the plot.',fontsize=9.8,color=soft)
    save(f,'visits')
if __name__=='__main__':pair(*sys.argv[1:])
