"""Read de-skewed keyframe points and place each one with its own exported pose.
No ICP, fitting, ground replacement or frame-specific adjustment is done here.
"""
from pathlib import Path
import csv,json,struct,hashlib,sys
import numpy as np
def digest(p):
    sha=hashlib.sha256()
    with Path(p).open('rb')as f:
        for b in iter(lambda:f.read(1048576),b''):sha.update(b)
    return sha.hexdigest()
def matrix(q):
    x,y,z,w=q
    assert abs(np.linalg.norm(q)-1)<1.e-8
    return np.array([[1-2*y*y-2*z*z,2*x*y-2*z*w,2*x*z+2*y*w],
                     [2*x*y+2*z*w,1-2*x*x-2*z*z,2*y*z-2*x*w],
                     [2*x*z-2*y*w,2*y*z+2*x*w,1-2*x*x-2*y*y]])
class Views:
    def __init__(self,root):
        self.path=Path(root);self.data=json.loads((self.path/'measured.json').read_text())
        src=self.path/'views.xyzbin'
        assert self.data['views_sha256']==digest(src)
        self.rows=np.loadtxt(self.path/'poses.csv',delimiter=',',skiprows=1,ndmin=2)
        self.records=[]
        with src.open('rb')as f:
            assert f.read(8)==b'LIOVIEW1'
            n,=struct.unpack('<I',f.read(4))
            assert n==len(self.rows)==self.data['keyframes']
            for i in range(n):
                ix,pts,t,*pose=struct.unpack('<II8d',f.read(72))
                assert ix==i and pts>0 and pts<=10000000
                assert np.all(np.isfinite(pose)) and np.isfinite(t)
                assert abs(self.rows[i,1]-t)<.002
                assert np.allclose(self.rows[i,5:],pose[:3],rtol=0,atol=1.e-9)
                loc=np.array(pose[:3]);rot=matrix(pose[3:])
                self.records.append((t,loc,rot,pts,f.tell()))
                f.seek(12*pts,1)
            assert f.tell()==src.stat().st_size and not f.read(1)
        self.src=src
        self.t=np.array([r[0]for r in self.records])
        self.pos=np.asarray([r[1]for r in self.records])
        assert np.all(np.diff(self.t)>0)
    def frames(self,indices=None,near=None,far=None):
        with self.src.open('rb')as f:
            for i in (range(len(self.records))if indices is None else indices):
                t,pos,rot,n,offset=self.records[i]
                f.seek(offset)
                local=np.fromfile(f,dtype='<f4',count=3*n).reshape(-1,3)
                assert len(local)==n and np.all(np.isfinite(local))
                if near is not None or far is not None:
                    dist=np.linalg.norm(local,axis=1)
                    mask=dist>=(near or 0.)
                    if far is not None:mask&=dist<=far
                    local=local[mask]
                yield i,local.astype(np.float64)@rot.T+pos
    def compare(self,peer):
        peer=Path(peer);rec=json.loads((peer/'measured.json').read_text())
        assert self.data['bag_sha256']==rec['bag_sha256'] and self.data['cfg_sha256']==rec['cfg_sha256']
        raw=np.loadtxt(peer/'poses.csv',delimiter=',',skiprows=1,ndmin=2)
        print(self.path.name,'vs',peer.name,'same_xyz',self.data['points_sha256']==rec['points_sha256'],
              'same_poses',np.array_equal(self.rows,raw),'retained_indices',self.data.get('outliers_at_last'))
if __name__=='__main__':
    frame=Views(Path('measured',sys.argv[1]))
    print(len(frame.rows),round(frame.t[-1]-frame.t[0],4),sum(len(q)for i,q in frame.frames()))
    if len(sys.argv)>2:frame.compare(Path('measured',sys.argv[2]))
