"""Build aggregate images with a common scale. No measured file is written.
Inputs: pairReg31A.json from rigid_judge.py and the four measured runs.
Store a 25 cm square grid for z in [2, 14] m; do not smooth or auto-crop.
"""
from pathlib import Path as P
import numpy as np
import json,sys,hashlib
def digest(p):
    h=hashlib.sha256()
    with p.open('rb')as f:
        for w in iter(lambda:f.read(1048576),b''):h.update(w)
    return h.hexdigest()
def draw(summary,output):
    root=P(summary).resolve().parent/'measured'
    r=json.loads(P(summary).read_bytes());block=next(q['records']for q in r['diagnostics']if q['axes']==3)
    labels=['LibraryAX','LibraryGradeX','LibraryPeerX10','LibraryPair31']
    assert set(labels)==set(block)
    counts=[];totals=[];heights=[]
    for name in labels:
        d=root/name;meta=json.loads((d/'measured.json').read_bytes())
        assert meta['all_sensor_messages'] and meta['bag_sha256']==r['input_digest']
        f=d/'points.xyz';assert digest(f)==meta['points_sha256']
        z=block[name];R=np.asarray(z['R']);shift=np.asarray(z['shift'])
        assert np.allclose(R.T@R,np.eye(3))and np.linalg.det(R)>.99999
        cloud=np.memmap(f,dtype='<f4',mode='r').reshape(-1,3)
        assert len(cloud)==meta['points']
        q=cloud@R+shift
        keep=q[(q[:,2]>=2.)&(q[:,2]<=14.)]
        hist,_,_=np.histogram2d(keep[:,1],keep[:,0],bins=544,range=[[-234,-98],[-17,119]])
        assert np.all(np.isfinite(hist)) and hist.sum()>5000 and hist.max()<65000
        counts.append(hist.astype(np.uint16));totals.append(int(hist.sum()))
        print(name,totals[-1],int(hist.max()),flush=True)
    with P(output).open('xb')as f:
        np.savez_compressed(f,density=np.stack(counts),names=labels,totals=totals,
            checksum=digest(P(summary)),edges=[-17,119,-234,-98])
if __name__=='__main__':draw(*sys.argv[1:])
