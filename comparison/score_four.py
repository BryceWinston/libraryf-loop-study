"""Supplemental read-only alignment diagnostic for a fixed public LiDAR recording.
Use all overlapping motion times, never a corner, map feature or known endpoint
as the registration signal. Transform temporary measurement arrays only.
"""
from pathlib import Path as P
import json,sys,hashlib,os,math
import numpy as np
base=P(__file__).resolve().parent.parent
sys.path.insert(0,str(base/'tools'))
import footprint as fp,visit_metrics as vm
from views_read import Views,digest
class Aligned:
    def __init__(self,source,R,t):
        self.R,self.shift=R,t;self.source=source
        self.pos=source.pos @ R+t;self.t=source.t
    def frames(self,**kw):
        for i,x in self.source.frames(**kw):yield i,x @ self.R+self.shift
def quant(v):
    return {k:round(float(x),5)for k,x in zip(['p50','p90','p99','maximum'],np.quantile(v,[.5,.9,.99,1.]))}
def kabsch(a,b,n=3):
    l=a.mean(0);r=b.mean(0)
    u,s,v=np.linalg.svd((a-l)[:,:n].T @ (b-r)[:,:n])
    if np.linalg.det(u @ v)<0.:u[:,-1]*=-1
    R=np.eye(3);R[:n,:n]=u @ v;t=r-l @ R
    assert np.allclose(R.T @ R,np.eye(3)) and abs(np.linalg.det(R)-1)<1.e-9
    return R,t
def stats(a,b,R,t):
    v=a @ R+t-b
    return dict(path_xyz_m=quant(np.linalg.norm(v,axis=1)),abs_z_m=quant(abs(v[:,2])),
                z_bias_m=float(v[:,2].mean()),rms_m=float(np.mean(np.sum(v*v,axis=1))**.5),
                R=R.tolist(),shift=t.tolist())
def score(root,recs,names):
    os.chdir(root)
    cfg=base/'library-compare.json';par=json.loads(cfg.read_bytes());building=par['building']
    assert digest(cfg)=='799caa80ff5d550e288e07a2591ad9878412268174b3eaf0c5e35956f0fd58de'
    view={};points={}
    for s in names:
        f=q=root/'measured'/s
        v=Views(q)
        assert v.data['all_sensor_messages'] and v.data['bag']=='library'
        file=f/'points.xyz'
        assert digest(file)==v.data['points_sha256']
        pts=np.memmap(file,dtype='<f4',mode='r').reshape(-1,3)
        assert len(pts)==v.data['points'] and np.isfinite(pts).all()
        view[s]=v;points[s]=pts
    assert len(set(v.data['bag_sha256']for v in view.values()))==1
    first=max(v.t[0]for v in view.values());last=min(v.t[-1]for v in view.values())
    t=np.arange(math.ceil(first),math.floor(last)+1,dtype=float)
    sample={s:np.array([np.interp(t,v.t,q)for q in v.pos.T]).T for s,v in view.items()}
    dst=sample[names[0]];stamp=vm.base_stamp('library')
    summary=dict(reference=names[0],uniform_hz=1,samples=len(t),times=[first,last],
                 input_digest=view[names[0]].data['bag_sha256'],config_digest=digest(cfg),diagnostics=[])
    for dim in (2,3):
        records={};pair={};common={}
        for s in names:
            R,offset=kabsch(sample[s],dst,dim)if s!=names[0]else(np.eye(3),np.zeros(3))
            report=stats(sample[s],dst,R,offset)
            temp=points[s] @ R+offset
            report['band']=[fp.region(temp,building,b)for b in building['height_bands_m']]
            del temp
            w=Aligned(view[s],R,offset)
            spans=[vm.extract(w,h,par['roi_xy'],*par['range'],stamp,par.get('sensor_delta_z_m'))for h in par['windows_s']]
            report['data']=[len(k[0])for k in spans]
            report['poses_sha256']=digest(root/'measured'/s/'poses.csv')
            report['scale']={};records[s]=report
            for g in par['cell_m']:
                a,b=[vm.cells(k,g,par['min_points'])for k in spans]
                thin={z for z in set(a)&set(b)if max(a[z][2],b[z][2])<=par['spread_max_m']}
                pair[s,g]=a,b;common[g]=common[g]&thin if g in common else thin
                report['scale'][g]=dict(thin=vm.metric(a,b,thin))
        for k,r in records.items():
            for g in par['cell_m']:
                r['scale'][g]['common']=vm.metric(*pair[k,g],common[g])
                r['scale'][g]['valid']=len(common[g])>=par['min_shared_cells']
            b=r['band'][0]
            road=r['scale'][.75]['common']['low_height_abs_m']
            print(dim,k,round(r['rms_m'],3),*[round(b.get(z,-1.),4)for z in ('largest_angle_error','length_ratio','p90_mean')],
                  road['count'],round(road.get('p90',-1.),4),r['scale'][.75]['valid'],flush=True)
        summary['diagnostics'].append(dict(axes=dim,records=records))
    with recs.open('x')as f:json.dump(summary,f,indent=2,allow_nan=False)
if __name__=='__main__':
    if not __debug__:raise RuntimeError('keep assertions enabled')
    home=P(sys.argv[1]).resolve()
    folder=home/'measured'
    assert folder.is_dir()and not (home/'pairReg31A.json').exists()and not (home/'pairRead31A.json').exists()
    os.chdir(home)
    cfg=base/'library-compare.json'
    meta=home/'public-metadata.yaml'
    if not meta.exists():
        import shutil
        shutil.copyfile(base/'public-metadata.yaml',meta)
    assert digest(meta)==digest(base/'public-metadata.yaml')
    names=['LibraryAX','LibraryGradeX','LibraryPeerX10','LibraryPair31']
    report=vm.compare(cfg,names)
    for name in names:
        report['results'][name]['outline']=fp.analyze(cfg,name)
    with (home/'pairRead31A.json').open('x')as f:json.dump(report,f,ensure_ascii=False,indent=1,allow_nan=False)
    score(home,home/'pairReg31A.json',names)
