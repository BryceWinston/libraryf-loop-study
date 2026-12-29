"""Compare two complete replays of the same input and configuration.
Output aggregate values only. This is a repeatability test, not a pose truth source.
"""
from pathlib import Path as P
import json,struct,hashlib,sys
import numpy as np
def load(folder):
    src=P(folder)
    index=src/'places.bin';pcd=src/'global.pcd'
    data=index.read_bytes()
    magic,version,endian,n=struct.unpack_from('<8s3I',data)
    dt=np.dtype([('p','<f8',7),('features','<f4',1200)])
    assert magic==b'LLMPLACE'and n>0 and 28+dt.itemsize*n==len(data)
    a=np.frombuffer(data,dt,n,28)
    assert np.all(np.isfinite(a['p'])) and np.all(np.isfinite(a['features']))
    assert np.max(abs(np.linalg.norm(a['p'][:,3:],axis=1)-1.))<1.e-6
    return (magic,version,endian,n),a,hashlib.sha256(data).hexdigest(),hashlib.sha256(pcd.read_bytes()).hexdigest()
def stats(x):
    return {'median':float(np.median(x)),'p95':float(np.quantile(x,.95)),'maximum':float(np.max(x))}
def compare(a,b):
    header,A,sa,ma=load(a)
    other,B,sb,mb=load(b)
    if header!=other:raise ValueError('Incompatible headers or keyframe counts')
    if not np.array_equal(A['features'],B['features']):raise ValueError('Different keyframe features')
    p=A['p'];q=B['p']
    a=p[:,3:];b=q[:,3:]
    # Pick the antipodal sign nearest to the reference. The chord length
    # gives zero exactly for identical quaternions without arccos noise.
    chord=np.minimum(np.linalg.norm(a-b,axis=1),np.linalg.norm(a+b,axis=1))
    angles=4.*np.arcsin(np.clip(.5*chord,0.,1.))*180./np.pi
    return dict(records=len(p),equal_features=True,pose_components_different=int(np.sum(p!=q)),
                places_identical=sa==sb,map_identical=ma==mb,
                shift_m=stats(np.linalg.norm(p[:,:3]-q[:,:3],axis=1)),rotation_deg=stats(angles))
if __name__=='__main__':
    if not __debug__:raise RuntimeError('Keep assertions enabled')
    a,b,target=sys.argv[1:]
    d=compare(a,b)
    with P(target).open('x')as f:json.dump(d,f,indent=2,allow_nan=False)
    print(d['records'],d['places_identical'],d['map_identical'],d['shift_m'],d['rotation_deg'])
