"""Generate the paper-style map and section figures from audited sensor replays.
Width 7.12 inches; no randomness, no smoothing or reference shape inserted.
Inputs: measured/*/{measured.json,poses.csv,points.xyz,views.xyzbin} and geometry2/*.json.
Only aggregate results and figures are intended for public release.
"""
from measure31 import *
import csv,itertools
os.environ['MPLCONFIGDIR']=str(P('plot-cache').resolve())
os.environ['MPLBACKEND']='Agg'
import matplotlib as mpl
mpl.use('Agg')
from matplotlib import pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.patches import Rectangle
from matplotlib.colors import LinearSegmentedColormap
mpl.rcParams.update({'font.family':'DejaVu Sans','font.size':7.7,'axes.titlesize':8.5,'axes.labelsize':7.5,
   'xtick.labelsize':7,'ytick.labelsize':7,'axes.linewidth':.64,'pdf.fonttype':42,'ps.fonttype':42,
   'axes.unicode_minus':True,'svg.fonttype':'none','svg.hashsalt':'lidar-20261231','figure.facecolor':'#ffffff'})
ink='#152a3b';soft='#4a6071';grid='#dce4ea';accent='#007f88'
palette=['#566370','#97642a',accent]
blue='#175f98';red='#c84e18'
cmap=LinearSegmentedColormap.from_list('occupied',['#ffffff','#a7bac7','#516e81',ink],N=256)
def output(fig,target):
    # Axis boxes are specified in inches. Vector outputs preserve axis text.
    for suffix in ['png','pdf','svg']:
        source=target.with_suffix('.'+suffix)
        if suffix=='svg':meta=dict(Date=None,Title=target.name)
        elif suffix=='pdf':meta=dict(CreationDate=None,ModDate=None,Title=target.name)
        else:meta=dict(Software='Matplotlib')
        fig.savefig(source,format=suffix,dpi=335,metadata=meta)
    plt.close(fig)
def frame(ax,show_ticks=True):
    ax.tick_params(colors=soft,length=2.5,width=.6,pad=1.6)
    for k,v in ax.spines.items():
        v.set_color('#a6b8c3')
        if k in ('top','right')and show_ticks:v.set_visible(False)
    if not show_ticks:ax.set_xticks([]);ax.set_yticks([])
def meta(fig,title,note):
    fig.text(.035,.966,title,fontsize=11.5,fontweight='bold',color=ink,va='top')
    fig.text(.035,.911,note,color=soft,va='top',fontsize=7.6)
def stats(key):
    return json.loads(P('geometry2',key+'.json').read_bytes())
def gridmap(key,where='bend'):
    return {(x,y):v for x,y,v in json.loads(P('geometry2',key+'-grid.json').read_bytes())[where]}
def label(x):return 'n/a' if x is None else ('%.2f'%x)
def scale(ax,left,bottom,width):
    ax.plot([left,left+width],[bottom,bottom],color=ink,lw=1.5,solid_capstyle='butt')
    ax.text(left+.5*width,bottom+width*.10,str(width)+' m',color=ink,ha='center',va='bottom',fontsize=6.4)
def histogram(ax,p,box,cell,limit):
    a,b,c,d=box
    size=(round((b-a)/cell),round((d-c)/cell))
    h=np.histogram2d(p[:,0],p[:,1],range=((a,b),(c,d)),bins=size)[0].T
    ax.imshow(np.log1p(h),origin='lower',extent=box,cmap=cmap,vmin=0,vmax=np.log1p(limit),
              aspect='equal',interpolation='none',rasterized=True)
    ax.set(xlim=(a,b),ylim=(c,d))
    frame(ax,False)
    return {'cell_m':cell,'saturation_count':int(limit),'shape':list(h.shape),'included':int(h.sum()),
            'density_sha256':hashlib.sha256(h.astype('<u4').tobytes()).hexdigest()}
def make_maps(root,keys,names,hz):
    fig=plt.figure(figsize=(7.12,6.45),dpi=150)
    meta(fig,'LibraryF    /    Footprint and return path',f'{platform}     •     {hz} Hz target     •     Full recording, offline     •     Identical scales')
    fig.text(.035,.853,'a    Full map',fontweight='bold',color=ink,fontsize=8.3)
    fig.text(.965,.853,'Dashed box marks the crop below',fontsize=7,color=soft,ha='right')
    fig.text(.035,.449,'b    Library facades',fontweight='bold',color=ink,fontsize=8.3)
    fig.text(.965,.449,'Returns 0.8–18 m above the sensor',fontsize=7,color=soft,ha='right')
    rows=[]
    for j,(key,caption) in enumerate(zip(keys,names)):
        v,p=load(key);m=stats(key);x=.035+.317*j;w=.296
        ax=fig.add_axes([x,.478,w,w*7.12/6.45]);cloud=histogram(ax,p,(-187,223,-307,103),.41,16)
        ax.plot(v.pos[:,0],v.pos[:,1],color=palette[j],lw=.54,alpha=.78,solid_capstyle='round')
        ax.add_patch(Rectangle((-28,-252),160,160,fill=False,lw=.8,ls=(0,(4,2)),color=ink))
        scale(ax,-165,67,60)
        ax.text(.50,1.035,caption,fontsize=8.4,color=palette[j],fontweight='bold',transform=ax.transAxes,ha='center',va='bottom')
        segs=[]
        for i,a in v.frames(near=1.0,far=65.):
            h=a[:,2]-v.pos[i,2]
            segs.append(a[(h>.8)&(h<=18.),:2])
        ax=fig.add_axes([x,.101,w,w*7.12/6.45])
        crop=histogram(ax,np.concatenate(segs),(-28,132,-252,-92),.16,10)
        scale(ax,-19,-246,20)
        ax.text(.96,.025,'n = '+format(len(v.pos),','),transform=ax.transAxes,ha='right',va='bottom',color=ink,
                fontsize=6.7,bbox=dict(boxstyle='round,pad=.17',facecolor='white',alpha=.90,edgecolor='none'))
        theta=m['native'].get('rms')
        fig.text(x+w*.5,.068,'Angle RMS  '+(f'{theta:.3f}°' if theta is not None else 'unavailable'),
                 ha='center',color=palette[j],fontsize=7.4,fontweight='bold')
        rows.append(dict(label=caption,source=key,cloud=cloud,crop=crop,keyframes=len(v.pos),map=m['map_sha'],views=m['data_sha']))
    fig.text(.035,.033,'Log counts. The colored line follows the saved poses.  n = keyframes.',color=soft,fontsize=6.65)
    fig.text(.035,.012,'Corner RMS uses four independently fitted walls in the native map, 2–14 m height band.',color=soft,fontsize=6.65)
    output(fig,root/'Map')
    save(root/'map-density.json',rows)
def sample_bend(key):
    v,_=load(key);ref,_=load('LibraryAX')
    r,t,_=align(v,ref);a=Frame(v,r,t)
    c=[]
    for h in cfg['windows_s']:
        q=extract(a,h,cfg['roi_xy'],*cfg['range'],stamp,cfg['sensor_delta_z_m'])
        c.append(cells(q,.75,cfg['min_points']))
    early,late=c
    thin={k for k in set(early)&set(late)if max(early[k][2],late[k][2])<=cfg['spread_max_m']}
    m={k:(early[k][0],late[k][0])for k in thin}
    prior=gridmap(key)
    assert set(m)==set(prior)and all(abs(abs(v[0]-v[1])-prior[k])<2.e-6 for k,v in m.items())
    return m
def section(shared):
    runs=[]
    for d in [0,1]:
        for key in sorted(shared):
            prev=list(key);prev[d]-=1
            if tuple(prev)in shared:continue
            run=[];p=list(key)
            while tuple(p)in shared:
                run.append(tuple(p));p[d]+=1
            runs.append((d,key[1-d],key[d],run))
    assert runs
    return min(runs,key=lambda a:(-len(a[3]),a[0],a[1],a[2]))
def compare_grid(root,keys,names):
    out={}
    for z in windows:
        q=[gridmap(k,z)for k in keys]
        common=set.intersection(*(set(f)for f in q))
        active=[i for i,v in enumerate(q) if len(v)>=cfg['min_shared_cells']]
        if len(common)<cfg['min_shared_cells']:
            active=[len(keys)-2,len(keys)-1]
            common=set.intersection(*(set(q[i])for i in active))
        data=[]
        for i,v in enumerate(q):
            item=dict(name=names[i],key=keys[i],n=len(v),p90_cm=None,common=None,common_p90_cm=None,within5_cm=None)
            if len(v)>=cfg['min_shared_cells']:item['p90_cm']=float(np.quantile(list(v.values()),.9)*100)
            if i in active and len(common)>=cfg['min_shared_cells']:
                y=[v[k]for k in sorted(common)]
                item.update(common=len(y),common_p90_cm=float(np.quantile(y,.9)*100),within5_cm=sum(w<=.05 for w in y))
            data.append(item)
        out[z]=data
    save(root/'zones.json',out)
    return out
def profiles(root,keys,names,hz):
    bands=[sample_bend(k)for k in keys]
    shared=set.intersection(*[set(x)for x in bands])
    paired=len(shared)<30
    if paired:shared=set(bands[1])&set(bands[2])
    assert len(shared)>=30
    axis,fixed,start,segment=section(shared)
    assert len(segment)>=8
    x=(np.arange(len(segment))+start+.5)*.75
    def series(k):return np.array([bands[k][z]for z in segment])
    ys=[None if paired and k==0 else series(k)for k in range(len(keys))]
    low=math.floor(min(v.min()for v in ys if v is not None)*5)/5-.1
    high=math.ceil(max(v.max()for v in ys if v is not None)*5)/5+.1
    fig=plt.figure(figsize=(7.12,4.52),dpi=150)
    meta(fig,'LibraryF    /    Heights on the upper bend',
          f'{platform}   •   {hz} Hz target   •   {len(shared)} cells shared by '+('two' if paired else 'three')+
          f' methods     •     Longest section, {len(segment)} cells')
    fig.text(.065,.811,'a    Road section',fontsize=8.5,fontweight='bold',color=ink)
    legend=[Line2D([0],[0],color=blue,marker='o',lw=1.0,ms=3,label='First pass'),Line2D([0],[0],color=red,marker='^',lw=1.0,ms=3,ls='--',label='Return')]
    fig.legend(handles=legend,ncol=2,loc='center right',bbox_to_anchor=(.98,.823),fontsize=7,frameon=False)
    for i,y in enumerate(ys):
        ax=fig.add_axes([.084+.306*i,.516,.265,.217]);frame(ax)
        ax.set(xlim=(x.min()-.65,x.max()+.65),ylim=(low,high))
        ax.grid(axis='y',color=grid,lw=.5)
        if y is None:
            ax.set_title(names[i],color=palette[i],fontweight='bold',pad=3.8,fontsize=7.8)
            ax.set_ylabel('Height (m)',color=soft)
            ax.set_xlabel('XY'[axis]+' (m)',labelpad=1.7,color=soft)
            ax.text(.5,.5,'No valid shared\nsection',ha='center',va='center',color=soft,transform=ax.transAxes,
                    bbox=dict(facecolor='white',edgecolor='none',pad=2.2))
            continue
        for j,(col,mark,line)in enumerate(zip([blue,red],['o','^'],['-','--'])):
            ax.plot(x,y[:,j],color=col,marker=mark,ms=2.3,lw=.88,ls=line,markevery=2)
        if i==0:ax.set_ylabel('Height (m)',color=soft)
        else:ax.tick_params(labelleft=False)
        ax.set_title(names[i],color=palette[i],fontweight='bold',pad=3.8,fontsize=7.8)
        ax.set_xlabel('XY'[axis]+' (m)',labelpad=1.7,color=soft)
    fig.text(.065,.362,'b    Absolute difference between passes',fontsize=8.5,fontweight='bold',color=ink)
    fig.text(.962,.362,'All shared cells, P90 marked',fontsize=7,color=soft,ha='right')
    ax=fig.add_axes([.091,.125,.515,.188]);frame(ax)
    ax.set_xscale('log');ax.grid(axis='y',color=grid,lw=.48)
    ax.set(ylim=(0,102),xlim=(.1,250.))
    ax.set_yticks([0,50,90]);ax.set_xticks([.1,1.,10.,100.]);ax.set_xticklabels(['0.1','1','10','100'])
    ax.set_ylabel('Cells (%)',labelpad=2,color=soft)
    ax.set_xlabel('Absolute height difference (cm, log scale)',labelpad=1.8,color=soft)
    data=[]
    for j,(key,v) in enumerate(zip(keys,bands)):
        if paired and j==0:
            row=.292
            fig.text(.645,row,names[j],fontsize=7.3,color=palette[j],fontweight='bold')
            fig.text(.962,row,'n/a',fontsize=7.9,ha='right',color=palette[j],fontweight='bold')
            data.append(dict(name=names[j],key=key,total=None,p90_cm=None,within5=None))
            continue
        errors=np.array([abs(v[k][0]-v[k][1])*100 for k in sorted(shared)])
        q=np.quantile(errors,.90)
        ax.step(np.r_[1.e-7,np.maximum(1.e-6,np.sort(errors)),max(250.,errors.max())],
                np.r_[0.,100*np.arange(1,len(errors)+1)/len(errors),100.],where='post',color=palette[j],
                lw=1.22,ls=[':','--','-'][j])
        ax.scatter([q],[90],s=13,color=palette[j],marker=['s','^','o'][j],edgecolors='white',linewidths=.3,zorder=4)
        row=.292-j*.069
        fig.text(.645,row,names[j],fontsize=7.3,color=palette[j],fontweight='bold')
        fig.text(.962,row,label(q)+' cm',fontsize=7.9,ha='right',color=palette[j],fontweight='bold')
        data.append(dict(name=names[j],key=key,total=len(errors),p90_cm=float(q),within5=int(np.sum(errors<=5.))))
    label_axis='XY'[1-axis]
    fig.text(.048,.021,f'0.75 m cells, {label_axis} from {fixed*.75:g} to {(fixed+1)*.75:g} m. Heights are within-cell 15th percentiles. No smoothing.',color=soft,fontsize=6.8)
    output(fig,root/'Section')
    save(root/'section.json',dict(results=data,coordinate=label_axis,fixed_tile=int(fixed),length=len(segment),scale=.75))
    with (root/'profile.csv').open('x',encoding='utf8',newline='')as f:
        w=csv.writer(f,lineterminator='\n');w.writerow(['method','distance_m','early_m','late_m'])
        for k,y in enumerate(ys):
            if y is None:continue
            for a,b in zip(x,y):w.writerow([names[k],float(a),float(b[0]),float(b[1])])
if __name__=='__main__':
    out=P('gallery')/sys.argv[1];out.mkdir(exist_ok=False,parents=True)
    keys=sys.argv[3:6];names=['Upstream',sys.argv[6],sys.argv[7]];hz=int(sys.argv[2])
    platform=sys.argv[8]
    make_maps(out,keys,names,hz)
    results=compare_grid(out,keys,names)
    if len([s for s in results['bend']if s['common']])>=2:profiles(out,keys,names,hz)
    print('verified',out,[(v['common'],v['common_p90_cm'])for v in results['bend']])
