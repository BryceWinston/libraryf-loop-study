"""Read-only technical figures. There is no best-fit transform, cropping by
method, point correction, interpolation of missing samples or postprocessing.
The same bounds, colors and physical scales apply to both methods.
"""
import os
os.environ.update(OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1',MPLCONFIGDIR=os.path.abspath('plot-cache'))
from visit_metrics import *
import matplotlib as mpl
mpl.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.ticker import MultipleLocator
from matplotlib.colors import LinearSegmentedColormap
from matplotlib.lines import Line2D
import gc,sys
ink='#102A3B';blue='#0A5C95';orange='#CA5708';jade='#00665D';sub='#506A7B';faint='#D7E2E7'
mpl.rcParams.update({'font.family':'DejaVu Sans','text.color':ink,'axes.labelcolor':sub,'xtick.color':sub,'ytick.color':sub,
    'axes.edgecolor':faint,'font.size':11,'axes.spines.top':False,'axes.spines.right':False,
    'axes.titlelocation':'left','axes.titlecolor':ink,'axes.titleweight':'bold',
    'axes.titlesize':15,'axes.titlepad':15,'lines.solid_capstyle':'round',
    'figure.facecolor':'white','savefig.facecolor':'white'})
def frame(ax,box,dy,xt,yt):
    ax.set_xlim(box[:2]);ax.set_ylim(box[2:]);ax.set_axisbelow(True)
    ax.set_xlabel('Map x  (m)');ax.set_ylabel(dy)
    ax.xaxis.set_major_locator(MultipleLocator(xt));ax.yaxis.set_major_locator(MultipleLocator(yt))
    ax.tick_params(labelsize=9.6,length=0,pad=6)
    ax.grid(True,linewidth=.6,color=faint,alpha=.68)
def label(f,no,title,note):
    f.text(.055,.954,'M20     /     LIBRARYF                                       OFFLINE  REPLAY      '+no,weight=700,size=11,color=jade)
    f.text(.055,.89,title,size=22,weight='bold')
    f.text(.055,.846,note,size=12,color=sub)
def plot_cloud(ax,xyz,box,cut=None):
    xl,xh,yl,yh=box
    keep=(xyz[:,0]>=xl)&(xyz[:,0]<xh)&(xyz[:,1]>=yl)&(xyz[:,1]<yh)
    if cut is not None:keep&=(xyz[:,2]>=cut[0])&(xyz[:,2]<cut[1])
    p=xyz[keep]
    ax.scatter(p[:,0],p[:,1],color=ink,alpha=.34 if cut else .18,linewidths=0,s=.95 if cut else .36,rasterized=True)
    frame(ax,box,'Map y  (m)',25 if cut else 50,25 if cut else 50)
    ax.set_aspect('equal',adjustable='box')
    return len(p)
def setup(config,compare,labels,out,dpi):
    cfg=json.loads(Path(config).read_text(encoding='utf8'))
    report=json.loads(Path(compare).read_text(encoding='utf8'))
    assert report['config_sha256']==digest(config)
    out=Path(out);out.mkdir(exist_ok=True)
    names=['Upstream','Candidate']
    def save(f,file):
        f.savefig(out/(file+'.png'),dpi=dpi,metadata={'Software':'Matplotlib data plot'})
        plt.close(f);gc.collect()
    def points(l):
        p=Path('measured')/l
        slopes=json.loads(Path('outline-'+l+'.json').read_text())
        assert slopes['config_sha256']==digest(config)
        assert slopes['points_sha256']==digest(p/'points.xyz')
        return np.memmap(p/'points.xyz',dtype='<f4',mode='r').reshape(-1,3),slopes['bands'][0]
    f=plt.figure(figsize=(15,9.8))
    label(f,'01','Main library  /  plan view','Same map frame and scale. All exported points inside the fixed crop at 2 to 14 m elevation.')
    for i,l in enumerate(labels):
        ax=f.add_axes([.068+.49*i,.18,.392,.596])
        p,w=points(l)
        assert w['valid'] and w['z_m']==[2,14]
        count=plot_cloud(ax,p,cfg['building']['side_roi'],w['z_m'])
        ax.set_title(names[i])
        x=.068+.49*i
        f.text(x,.095,f"Max. corner error   {w['largest_angle_error']:.2f}°       Longest / shortest side   {w['length_ratio']:.3f}",size=12,weight=700,color=jade if i else ink)
        f.text(x,.061,'Corner angles     '+'     '.join(f"{s:.1f}°"for s in w['angles_deg']),size=11,color=sub)
    f.text(.055,.015,'Each wall is fitted separately to occupied segment medians. Estimates describe shape consistency, without surveyed corner positions.',size=10,color=sub)
    save(f,'facades')
    f=plt.figure(figsize=(15,9.8))
    label(f,'02','Upper bend  /  repeated passes','Same x–z projection for both runs. The vertical scale is enlarged equally in each panel.')
    stamp=base_stamp(cfg['bag'])
    x0,x1,y0,y1=cfg['roi_xy']
    for i,l in enumerate(labels):
        v=Views(Path('measured')/l);r=report['results'][l]
        assert v.data['views_sha256']==r['views_sha256'] and v.data['bag_sha256']==report['input_sha256']
        row=r['scales']['0.75'];g=row['same_cells']['low_height_abs_m']
        top=.765-.333*i
        ax=f.add_axes([.076,top-.224,.858,.218])
        ax.set_title(names[i],pad=8)
        ax.text(1.,1.045,f"Matched-cell P90   {g['p90']:.3f} m     /     {g['count']} cells",transform=ax.transAxes,ha='right',weight=700,color=jade if i else ink,size=12)
        for h,window in enumerate(cfg['windows_s']):
            p,idx,n,support=extract(v,window,cfg['roi_xy'],*cfg['range'],stamp,cfg['sensor_delta_z_m'])
            assert len(p)==r['points'][h] and n==r['window_keyframes'][h]
            ax.scatter(p[:,0],p[:,2],marker='.',s=1.,c=[blue,orange][h],alpha=.10,linewidths=0,rasterized=True)
        frame(ax,[x0,x1,-2.6,0.2],'Map z  (m)',10,.5)
        if i==0:ax.set_xlabel('')
    for x,name,col in [(.085,'First pass   /   0–115 s',blue),(.355,'Return   /   824–950 s',orange)]:
        f.text(x,.114,name,size=12,color=col,weight=700)
    f.text(.945,.114,'Unregistered coordinates, no level shift',ha='right',size=11,color=sub)
    f.text(.077,.069,f"Window: x [{x0}, {x1}) m, y [{y0}, {y1}) m. Sensor range 1–11 m, return z relative to sensor −1.4 to −0.2 m. No cell thinning in the plot.",size=10.2,color=sub)
    f.text(.077,.035,"P90 is the 90th percentile of absolute differences in 15th-percentile height over shared low-spread cells, 0.75 m per side.",size=10.2,color=sub)
    save(f,'visits')
    f=plt.figure(figsize=(15,9.8))
    label(f,'03','Route context  /  exported point clouds','Same axes and point style. All elevations are included. Outlying points outside this map window are counted below.')
    for i,l in enumerate(labels):
        ax=f.add_axes([.067+.48*i,.127,.404,.645]);p,w=points(l)
        count=plot_cloud(ax,p,[-90,205,-265,40])
        ax.set_title(names[i])
        f.text(.067+.48*i,.036,f'{count:,} points within view     /     {len(p)-count:,} outside',size=11,color=sub)
    save(f,'reconstruction')
if __name__=='__main__':
    setup(sys.argv[1],sys.argv[2],sys.argv[3:5],sys.argv[5],int(sys.argv[6]))
