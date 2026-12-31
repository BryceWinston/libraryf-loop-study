"""Timing-sensitive trajectory comparison for a public controlled interruption experiment.
No pose alignment, no path modification. Held-out clocks are reported separately."""
from pathlib import Path as P
import numpy as np, math, csv, sys, json, hashlib
def sha(p):
    h=hashlib.sha256()
    with p.open('rb')as f:
        for x in iter(lambda:f.read(4194304),b''):h.update(x)
    return h.hexdigest()
def path(root,key):
    m=json.loads((root/key/'measured.json').read_bytes());assert m['all_sensor_messages']
    f=root/key/'poses.csv'
    a=np.loadtxt(f,skiprows=1,delimiter=',')
    assert np.isfinite(a).all()and len(a)==m['keyframes']and np.all(np.diff(a[:,1])>0)
    return a
def evaluate(reference,test):
    lo=max(reference[0,1],test[0,1]);hi=min(reference[-1,1],test[-1,1])
    assert hi-lo>4.
    t=np.arange(lo,hi,1.)
    def interpolation(a):
        j=np.searchsorted(a[:,1],t,side='right').clip(1,len(a)-1)
        time=a[j,1]-a[j-1,1]
        return np.column_stack([np.interp(t,a[:,1],v)for v in a[:,5:].T]),time
    a,dt0=interpolation(reference);b,dt1=interpolation(test)
    aligned=np.linalg.norm(a-b,axis=1)
    support=np.maximum(dt0,dt1)<=3.
    def percentile(v):
        return dict(n=len(v),median=float(np.median(v)),p90=float(np.quantile(v,.9)),
                    rms=float(np.sqrt(np.mean(v**2))),peak=float(max(v))) if len(v) else dict(n=0)
    return dict(all=percentile(aligned),within_three_seconds=percentile(aligned[support]),
                endpoint=float(np.linalg.norm(test[-1,5:]-test[0,5:])),signed_dz=float(test[-1,7]-test[0,7]),
                time_span=float(test[-1,1]-test[0,1]),frames=len(test)),t-lo,np.where(support,aligned,np.nan)
def matrix(out,root,cases):
    assert len(cases)>=2
    ref=path(root,cases[0])
    findings={}
    table=[]
    for k in cases:
        a=path(root,k)
        stats,t,y=evaluate(ref,a)
        stats['pose_digest']=sha(root/k/'poses.csv')
        findings[k]=stats
        table.extend((k,int(i),float(v) if np.isfinite(v)else '')for i,v in zip(t,y))
    with (out/'field-intervals.csv').open('x',newline='',encoding='utf8')as f:
        w=csv.writer(f,lineterminator='\n');w.writerow(['label','relative_s','difference_m']);w.writerows(table)
    with (out/'field.json').open('x',encoding='utf8')as f:
        json.dump(dict(reference=cases[0],metrics=findings),f,indent=1,allow_nan=False)
    return findings
if __name__=='__main__':
    out=P(sys.argv[1]);out.mkdir(parents=True,exist_ok=True)
    for k,v in matrix(out,P('measured'),sys.argv[2:]).items():
        print(k,round(v['endpoint'],4),v['all']['p90'],v['within_three_seconds'].get('p90'))
