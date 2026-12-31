"""Describe four independently fitted facade segments in an exported PCD.
The approximate ROI and directions are fixed by the control. No angle,
aspect-ratio, equal-length, plane-height, or closure prior is imposed.
"""
import os
os.environ.update(OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1')
from views_read import *
from pathlib import Path
import math
def fit(points,start,end,cfg):
    tangent=end-start;length=np.linalg.norm(tangent);tangent/=length
    normal=np.array([-tangent[1],tangent[0]])
    mid=.5*(start+end)
    p=points-mid
    u=p@tangent;z=p@normal
    span=length*(.5-cfg['trim_fraction'])
    good=(abs(u)<span)&(abs(z)<cfg['half_width_m'])
    u,z=u[good],z[good]
    size=cfg['block_m'];n=max(4,int(np.ceil(2*span/size)))
    idx=((u+span)*n/(2*span)).astype(int).clip(0,n-1)
    counts=np.bincount(idx,minlength=n)
    valid=np.flatnonzero(counts>=cfg['minimum_bin_points'])
    cover=len(valid)/n
    out={'points':len(u),'segments':n,'populated':len(valid),'fraction':cover,'usable':False}
    if cover<cfg['minimum_bin_fraction']:return out
    # An independent median measurement per occupied longitudinal bin.
    # Each bin has the same weight, irrespective of point density.
    x=np.array([np.median(u[idx==i]) for i in valid])
    y=np.array([np.median(z[idx==i]) for i in valid])
    dx=x[:,None]-x;dy=y[:,None]-y
    diverse=np.abs(dx)>.35*length
    if not np.any(diverse):return out
    m=float(np.median(dy[diverse]/dx[diverse]));b=float(np.median(y-m*x))
    width=cfg['fit_cut_m']
    for _ in range(12):
        e=y-(m*x+b);weight=1/np.maximum(1.,np.abs(e)/width)
        a=np.column_stack((x,np.ones(len(x))));w=np.sqrt(weight)
        m,b=map(float,np.linalg.lstsq(a*w[:,None],y*w,rcond=None)[0])
    direction=tangent+normal*m;direction/=np.linalg.norm(direction)
    point=mid+b*normal
    d=np.abs(y-m*x-b)/math.hypot(1,m)
    raw=np.abs(z-m*u-b)/math.hypot(1,m)
    out.update(heading_deg=float(math.degrees(math.atan2(direction[1],direction[0]))),
       point=point.tolist(),direction=direction.tolist(),signed_offset=b,slope=m,
       midline_rms_m=float(np.sqrt(np.mean(d*d))),midline_p90_m=float(np.quantile(d,.9)),
       raw_band_p90_m=float(np.quantile(raw,.90)),fit_support=int(np.sum(d<=width)),
       usable=abs(math.degrees(math.atan(m)))<=cfg['angle_limit_deg'] and abs(b)<cfg['half_width_m'])
    return out
def region(points,cfg,band):
    a,b=band
    xl,xh,yl,yh=cfg['side_roi']
    masks=(points[:,0]>xl)&(points[:,0]<xh)&(points[:,1]>yl)&(points[:,1]<yh)&(points[:,2]>=a)&(points[:,2]<b)
    p=points[masks,:2].astype(float)
    corners=np.array(cfg['outline_guess'],float)
    f=[fit(p,corners[i],corners[(i+1)%4],cfg)for i in range(4)]
    out=dict(z_m=band,selected=len(p),walls=f,valid=False)
    if not all(q['usable']for q in f):return out
    cross=[];angles=[]
    for i in range(4):
        prev,curr=f[(i-1)%4],f[i]
        s=np.array(prev['point']);t=np.array(curr['point'])
        u=np.array(prev['direction']);v=np.array(curr['direction'])
        coeff=np.column_stack([u,-v])
        if abs(np.linalg.det(coeff))<.4:return out
        pos=np.linalg.solve(coeff,t-s)
        cross.append(s+pos[0]*u)
        angles.append(float(np.degrees(np.arccos(np.clip(np.dot(-u,v),-1,1)))))
    pts=np.asarray(cross)
    lengths=np.linalg.norm(pts-np.roll(pts,1,axis=0),axis=1)
    diag=np.linalg.norm(pts[:2]-pts[2:],axis=1)
    if lengths.min()<1. or diag.min()<1.:return out
    out.update(valid=True,corners=pts.tolist(),angles_deg=angles,lengths_m=lengths.tolist(),
        diagonals_m=diag.tolist(),largest_angle_error=float(np.max(np.abs(np.array(angles)-90.))),
        mean_angle_error=float(np.mean(np.abs(np.array(angles)-90.))),
        length_ratio=float(lengths.max()/lengths.min()),diagonal_ratio=float(diag.max()/diag.min()),
        p90_max=max(w['midline_p90_m']for w in f),p90_mean=float(np.mean([w['midline_p90_m']for w in f])))
    return out
def analyze(config,label):
    params=json.loads(Path(config).read_text(encoding='utf8'));cfg=params['building']
    root=Path('measured')/label
    meta=json.loads((root/'measured.json').read_text())
    assert meta['bag']==params['bag'] and meta['all_sensor_messages']
    assert meta['points_sha256']==digest(root/'points.xyz')
    p=np.memmap(root/'points.xyz',dtype='<f4',mode='r').reshape(-1,3)
    assert len(p)==meta['points'] and np.isfinite(p).all()
    out=dict(id=label,points=meta['points'],points_sha256=meta['points_sha256'],config_sha256=digest(config))
    out['bands']=[region(p,cfg,b)for b in cfg['height_bands_m']]
    return out
def show(q):
    for n in q['bands']:
        print(q['id'],n['z_m'],n['valid'],[w['populated']for w in n['walls']],end=' ')
        if n['valid']:print(np.round(n['angles_deg'],2),np.round(n['lengths_m'],1),np.round([n['length_ratio'],n['diagonal_ratio'],n['p90_mean']],4))
        else:print()
if __name__=='__main__':
    cfg=sys.argv[1]
    for label in sys.argv[2:]:
        q=analyze(cfg,label);show(q)
        with Path('outline-'+label+'.json').open('x')as f:json.dump(q,f,indent=1,allow_nan=False)
