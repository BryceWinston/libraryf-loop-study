"""Evaluate maps, never consumed by the mapping code. Original preset for the upper bend.
A second, independent facade fit uses the mode of long segments rather than
the median of every return in an over-wide box. No orthogonality constraint."""
import json,sys,re,hashlib
from pathlib import Path as P
def save(path,value):
    if path.exists():
        assert json.loads(path.read_bytes())==value, "Use a fresh results folder"
    else:
        with path.open('x',encoding='utf8')as out:json.dump(value,out,indent=1,allow_nan=False)
import os,math
os.environ.update(OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1',MKL_NUM_THREADS='1')
import numpy as np
kit=P(__file__).resolve().parent.parent
sys.path.insert(0,str(kit/'tools'))
from views_read import Views,digest
from footprint import region
from visit_metrics import cells,metric,extract
cfg=json.loads((kit/'library-compare.json').read_bytes())
stamp=int(re.search(r'nanoseconds_since_epoch:\s*(\d+)',(kit/'public-metadata.yaml').read_text(encoding='utf8'))[1])*1.e-9
windows=dict(bend=(cfg['windows_s'],cfg['roi_xy']),upper=([[0,165],[780,975]],[-28,174,-53,17]),
  west=([[435,607],[990,1112]],[-65,2,-224,-96]),tail=([[435,540],[1090,1112]],[-65,2,-224,-135]))
class Frame:
    def __init__(self,v,R,t):
        self.R,self.d=R,t;self.before=v
        self.pos=v.pos@R+t;self.t=v.t
    def frames(self,**kw):
        for i,x in self.before.frames(**kw):yield i,x@self.R+self.d
def align(v,ref,axes=2):
    query=np.arange(np.ceil(max(v.t[0],ref.t[0])),np.floor(min(v.t[-1],ref.t[-1]))+1.)
    assert len(query)>650
    def sample(x):return np.array([np.interp(query,x.t,j)for j in x.pos.T]).T
    x,y=sample(v),sample(ref)
    a,b=x.mean(0),y.mean(0)
    u,s,h=np.linalg.svd((x-a)[:,:axes].T@(y-b)[:,:axes])
    if np.linalg.det(u@h)<0:u[:,-1]*=-1
    R=np.eye(3);R[:axes,:axes]=u@h;shift=b-a@R
    assert .99999<np.linalg.det(R)<1.00001
    err=np.linalg.norm((x@R+shift)-y,axis=1)
    return R,shift,float(np.sqrt(np.mean(err**2)))
def facade(xy,p0,p1,span=.36,gate=1.4):
    u=(p1-p0)/np.linalg.norm(p1-p0)
    norm=np.array([-u[1],u[0]])
    center=(p0+p1)*.5
    p=xy.copy();p[:,:2]-=center
    a=p[:,:2]@u;b=p[:,:2]@norm
    include=(abs(a)<np.linalg.norm(p1-p0)*span)&(abs(b)<17)
    a=a[include];b=b[include];z0=p[include,2]
    if len(a)<150:return None
    # Seek one independent line per side. Each 2 m stripe has bounded support.
    stripe=np.floor((a+50)/2.).astype(int)
    cnt=np.bincount(stripe)
    # Weights balance vertical support and coverage along the facade.
    # An object confined to just one low height band is not a tall facade.
    iz=(z0-z0.min()).astype(int).clip(0,90)
    index=100*stripe+iz
    pop=np.bincount(index)
    weight=1./np.sqrt(np.maximum(cnt[stripe],22)*np.maximum(pop[index],4))
    scores=[]
    for angle in np.arange(-20.,20.01,.4):
        e=(b-a*np.tan(np.deg2rad(angle)))*5+120.
        ids=np.floor(e).astype(int)
        h=np.bincount(ids.clip(0,239),weights=weight,minlength=240)
        f=np.convolve(h,[1.,2.,3.,2.,1.],mode='same')
        index=f[33:207].argmax()+33
        scores.append((f[index],float(angle),.2*(index-119.5)))
    _,alpha,c=max(scores);s=np.tan(np.deg2rad(alpha))
    for w in (gate*1.4,gate,gate,.7*gate,.65*gate,.65*gate,.65*gate):
        r=b-c-a*s
        z=(1.-np.minimum(1.,(r/w)**2))**2
        wgt=z/np.maximum(np.bincount(stripe,weights=z)[stripe],9)
        m=wgt.sum()
        if m<8:return None
        x=float(wgt@a/m);y=float(wgt@b/m)
        s=float(wgt@((a-x)*(b-y))/(wgt@((a-x)**2)))
        c=y-s*x
    residual=abs(b-c-a*s)/np.hypot(1,s)
    z=(residual<=gate)
    good=np.flatnonzero(np.bincount(stripe[z],minlength=51)>=3)
    if len(good)<15 or np.mean(z)<.25:return None
    h10,h90=np.quantile(z0[z],[.10,.90])
    if h90-h10<1.75 or np.sum(np.bincount(iz[z])>=6)<4:return None
    direction=u+s*norm;direction/=np.linalg.norm(direction)
    return dict(t=direction.tolist(),p=(center+norm*c).tolist(),error_deg=float(np.rad2deg(np.arctan(s))),center=float(c),
                count=int(z.sum()),support=int(len(good)),height80=float(h90-h10),share=float(np.mean(z)),rms_m=float(np.mean(residual[z]**2)**.5),
                p90_m=float(np.quantile(residual[z],.90)))
def footprint(xyz,band=(2,14),span=.36,gate=1.4):
    pts=xyz[(xyz[:,2]>=band[0])&(xyz[:,2]<band[1])&(xyz[:,0]>-24)&(xyz[:,0]<126)&(xyz[:,1]>-247)&(xyz[:,1]<-90),:3]
    v=np.array(cfg['building']['outline_guess'],dtype=float)
    walls=[facade(pts,v[i],v[(i+1)%4],span,gate)for i in range(4)]
    if not all(walls):return dict(valid=False,wall_evidence=walls)
    cross=[];angles=[]
    for i in range(4):
        a,b=walls[i-1],walls[i]
        u,v=np.array(a['t']),np.array(b['t'])
        x,y=np.array(a['p']),np.array(b['p'])
        cross.append(x+u*np.linalg.solve(np.stack([u,-v],axis=1),y-x)[0])
        angles.append(float(np.degrees(np.arccos(-u@v))))
    delta=np.array(angles)-90.
    length=np.linalg.norm(np.array(cross)-np.roll(cross,1,axis=0),axis=1)
    return dict(valid=True,walls=walls,corners=np.array(cross).tolist(),angles=angles,errors_deg=delta.tolist(),
                rms=float(np.mean(delta**2)**.5),worst=float(max(abs(delta))),length=length.tolist(),ratio=float(length.max()/length.min()),
                mean_rms_m=float(np.mean([w['rms_m']for w in walls])),share=float(np.mean([w['share']for w in walls])))
def surfaces(v,scale=.75):
    data={};tables={}
    for where,(period,roi) in windows.items():
        early,late=[extract(v,z,roi,*cfg['range'],stamp,cfg['sensor_delta_z_m'])for z in period]
        a,b=[cells(k,scale,cfg['min_points']) for k in [early,late]]
        common={z for z in set(a)&set(b)if max(a[z][2],b[z][2])<=cfg['spread_max_m']}
        data[where]=dict(low=metric(a,b,common)['low_height_abs_m'],unfiltered=metric(a,b)['low_height_abs_m'],
             both=len(set(a)&set(b)),supported=[len(a),len(b)],valid=len(common)>=cfg['min_shared_cells'])
        tables[where]={key:abs(a[key][0]-b[key][0])for key in common}
    return data,tables
def load(name):
    assert name.isalnum()
    f=P('measured',name)
    v=Views(f)
    assert v.data['bag']=='library'and v.data['all_sensor_messages']
    assert digest(f/'points.xyz')==v.data['points_sha256']
    xyz=np.memmap(f/'points.xyz',dtype='<f4',mode='r').reshape(-1,3)
    assert len(xyz)==v.data['points']and np.isfinite(xyz).all()
    return v,xyz
def report(name,v,xyz,ref):
    assert v.data['bag_sha256']==ref.data['bag_sha256']
    R,d,rmse=align(v,ref,2)
    u=Frame(v,R,d)
    p=xyz@R+d
    data=dict(key=name,n_frames=len(v.t),preset=digest(kit/'library-compare.json'),input_sha=v.data['bag_sha256'],
              data_sha=v.data['views_sha256'],map_sha=v.data['points_sha256'],heading_shift=R.tolist(),shift=d.tolist(),rms_control=rmse,
              path=float(np.linalg.norm(np.diff(v.pos,axis=0),axis=1).sum()),z_span=float(np.ptp(v.pos[:,2])))
    data['bands']=[footprint(p,z) for z in [[2,14],[1,18],[4,12]]]
    data['wide']=footprint(p,(2,14),.425,1.8)
    data['narrow']=footprint(p,(2,14),.30,.85)
    data['old']=region(p,cfg['building'],[2,14])
    data['native']=footprint(xyz.astype(float))
    data['zones'],tables=surfaces(u)
    return data,tables
def evaluate(name):
    out=P('geometry2');out.mkdir(exist_ok=True)
    v,p=load(name);ref,_=load('LibraryAX')
    d,t=report(name,v,p,ref)
    save(out/(name+'.json'),d)
    save(out/(name+'-grid.json'),{k:[[int(i),int(j),s]for (i,j),s in sorted(v.items())]for k,v in t.items()})
    return d
def summary(d):
    print(d['key'], 'rms2ref',round(d['rms_control'],2), 'KFs',d['n_frames'],'zrange',round(d['z_span'],2),
      'theta',*[round(x.get('rms',-1.),3) for x in [*d['bands'],d['wide'],d['narrow'],d['native']]],
      'aspect',round(d['bands'][0].get('ratio',-1.),4),'wall',round(d['bands'][0].get('mean_rms_m',-1.),4),
      'oldMax',round(d['old'].get('largest_angle_error',-1),3),
      'cm(n)',*[(str(round(100*d['zones'][r]['low']['p90'],2))if d['zones'][r]['valid']else'NA')+'('+str(d['zones'][r]['low']['count'])+')'for r in windows],flush=True)
if __name__=='__main__':
    for name in sys.argv[1:]:
        summary(evaluate(name))
