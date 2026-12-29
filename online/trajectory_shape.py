"""Secondary trajectory diagnostics, with no rescaling or map changes.
The main comparison remains in the saved frame. Input poses use x,y,z,qx,qy,qz,qw.
"""
from pathlib import Path as P
import json,sys
import numpy as np
from compare_index import load,stats
def orient(q):
    x,y,z,w=q/np.linalg.norm(q)
    return np.array([[1-2*(y*y+z*z),2*(x*y-w*z),2*(x*z+w*y)],
                     [2*(x*y+w*z),1-2*(x*x+z*z),2*(y*z-w*x)],
                     [2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)]])
def distances(x,stride):
    return np.linalg.norm(x[stride:]-x[:-stride],axis=1)
def analyze(p,q):
    assert p.shape==q.shape and p.shape[1]==7 and len(p)>=3
    x=p[:,:3];y=q[:,:3]
    def errors(a,b):return stats(np.linalg.norm(a-b,axis=1))
    a=(x-x[0])@orient(p[0,3:]);b=(y-y[0])@orient(q[0,3:])
    left=x-x.mean(axis=0);right=y-y.mean(axis=0)
    u,d,vt=np.linalg.svd(left.T@right)
    if np.linalg.det(u@vt)<0:u[:,-1]*=-1.
    rot=u@vt
    assert abs(np.linalg.det(rot)-1)<1.e-7
    near=min(1.,abs(float(np.dot(p[0,3:],q[0,3:])))/(np.linalg.norm(p[0,3:])*np.linalg.norm(q[0,3:])))
    return dict(records=len(x),raw_m=errors(x,y),
        first_distance_m=float(np.linalg.norm(x[0]-y[0])),
        first_angle_deg=float(360.*np.arccos(near)/np.pi),
        each_in_first_frame_m=errors(a,b),
        rigid_least_squares_m=errors(left@rot,right),
        path_length_m=[float(distances(a,1).sum()),float(distances(b,1).sum())],
        chord_difference_m={str(k):stats(abs(distances(x,k)-distances(y,k)))for k in (1,10,50)if k<len(x)})
def evaluate(src,dest):
    header,a,sa,_=load(src)
    other,b,sb,_=load(dest)
    assert header==other and np.array_equal(a['features'],b['features'])
    rep=analyze(a['p'],b['p'])
    return dict(reference_index_sha256=sa,candidate_index_sha256=sb,**rep)
def test():
    r=np.random.default_rng(123).normal(size=(129,3))
    p=np.column_stack([r,np.tile([0.,0.,0.,1.],(len(r),1))])
    for k in ([.2,.4,-.3,.9],[0.,0.,1.,1.],[-1.,0.,0.,0.]):
        k=np.array(k);k=k/np.linalg.norm(k)
        q=np.column_stack([r@orient(k).T+[2.,-4.,3.],np.tile(-k,(len(r),1))])
        rep=analyze(p,q)
        assert rep['raw_m']['maximum']>1
        for name in ('each_in_first_frame_m','rigid_least_squares_m'):
            assert rep[name]['maximum']<1.e-10
        q[:,:3]*=1.1
        assert analyze(p,q)['rigid_least_squares_m']['maximum']>.1
        q[:,0]*=-1./1.1;q[:,1:3]/=1.1
        assert analyze(p,q)['rigid_least_squares_m']['maximum']>.1
if __name__=='__main__':
    if not __debug__:raise RuntimeError('Keep assertions enabled')
    test()
    if len(sys.argv)>1:
        args=sys.argv[2:]
        assert len(args)>=3 and len(args)%3==0
        rows={args[k]:evaluate(args[k+1],args[k+2])for k in range(0,len(args),3)}
        assert len(rows)==len(args)//3
        with P(sys.argv[1]).open('x')as f:json.dump(rows,f,indent=2,allow_nan=False)
    else:print('Rotations, translations, scale and reflection checks passed')
