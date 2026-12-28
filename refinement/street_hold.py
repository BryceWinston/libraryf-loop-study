"""New generated facade, loop and slope diagnostics, without any recorded data.
The only input to the C++ algorithm is a set of poses and synthetic laser
surface samples. Truth and perturbations are reserved for scoring.
"""
import numpy as np,sys,struct,math,json
from scipy.spatial.transform import Rotation
from pathlib import Path as P
def build(seed,kind):
    rng=np.random.default_rng(seed)
    # A rounded street on a slope, with vertical facades on four sides.
    # The units are metres, seconds and radians.
    X,Y=rng.uniform(27.,62.,2)
    if kind==6:X,Y=19.,86.
    m=104 if kind!=3 else 40
    laps=1 if kind==3 else 2
    beta=rng.uniform(-.66,.66)
    p=np.arange(m*laps+1)/m*2*np.pi
    angle=p+.012*np.sin(5*p)
    x=X*np.tanh(2.6*np.cos(angle))
    y=Y*np.tanh(2.6*np.sin(angle))
    z=(rng.uniform(.008,.033)*x+rng.uniform(-.032,.013)*y+.28*np.sin(3*p))
    if kind==5:z=.12*x-.08*y+.72*np.cos(2*p)
    ground=Rotation.from_euler('z',beta).as_matrix()
    pos=np.column_stack([x,y,z])@ground.T
    origin=pos[0].copy();pos-=origin
    yaw=np.arctan2(np.gradient(y),np.gradient(x))+beta
    trueR=Rotation.from_euler('ZYX',np.column_stack([yaw,.023*np.sin(3*p),.008*np.sin(5*p)])).as_matrix()
    # Model smoothly correlated orientation errors integrated along travel.
    scale=.0 if kind==0 else rng.uniform(.009,.024)
    horizontal=scale*(1.-np.cos(2*p))*.68+scale*.52*np.sin(4*p)
    vertical=scale*np.sin(2*p)+scale*.34*(1.-np.cos(4*p))
    if kind==7:horizontal*=0;vertical*=0
    twist=scale*(1.6*np.sin(2*p)-.78*np.sin(4*p))
    if kind==8:twist*=.15
    gb=Rotation.from_rotvec(np.column_stack([-vertical,horizontal,p*0.])).as_matrix()
    b=gb@Rotation.from_euler('z',twist).as_matrix()
    near=np.einsum('ijk,ik->ij',.5*(b[1:]+b[:-1]),np.diff(pos,axis=0))
    approx=np.vstack([np.zeros(3),np.cumsum(near,axis=0)])
    noise=rng.normal(0,.01,size=pos.shape);noise[0]=0.;approx+=noise
    rot=b@trueR
    lateral=12.;dome=kind==1;corridor=kind==2
    def observations(i):
        scans=[]
        here=np.array([x[i],y[i],z[i]])
        if dome:
            aa=p[i]+rng.uniform(-.64,.64,690)
            pts=np.column_stack([(X+lateral)*np.cos(aa),(Y+lateral)*np.sin(aa),z[i]+rng.uniform(1.,11.,len(aa))])
            scans.append(pts)
        else:
            for d in (0,1):
                if d==1 and corridor:continue
                size=(X,Y)[d]
                if abs(here[d])<size*.22:continue
                sign=1. if here[d]>0 else -1.
                axis=1-d;k=(X,Y)[axis]+5.
                width=24.0
                length=380 if kind!=4 else 225
                tang=rng.uniform(max(-k,here[axis]-width),min(k,here[axis]+width),length)
                h=rng.uniform(1.1,10.5,length)
                pts=np.zeros((length,3))
                pts[:,axis]=tang
                pts[:,d]=sign*(size+lateral)
                pts[:,2]=here[2]+h
                if kind==9:
                    # Slanted cladding, not a vertical surface.
                    pts[:,d]+=.26*h
                if kind==4:
                    remove=(np.sin(tang*.79+1.2)<-.52)
                    pts=pts[~remove]
                scans.append(pts)
        garbage=310 if kind==4 else 115
        extra=rng.uniform([-26.,-26.,-1.1],[26.,26.,12.],(garbage,3))
        scans.append(here+extra)
        cloud=np.vstack(scans)-here
        cloud+=rng.normal(0.,.019,cloud.shape)
        return (cloud@ground.T@trueR[i]).astype('<f4')
    return pos,approx,trueR,rot,observations
def emit(folder):
    folder.mkdir(exist_ok=False)
    cases=[]
    for seed in range(3,8):
        for kind in range(10):
            ident=kind+(seed-3)*10
            pos,approx,trueR,rot,measure=build(963823+seed*1919+kind*32157,kind)
            orient=Rotation.from_matrix(rot).as_quat()
            path=folder/f'cloud{ident}.bin'
            with path.open('xb')as f:
                f.write(b'LIOVIEW1'+struct.pack('<I',len(pos)))
                for i in range(len(pos)):
                    a=measure(i)
                    f.write(struct.pack('<II8d',i,len(a),.85*i,*approx[i],*orient[i]))
                    f.write(a.tobytes())
            np.savez_compressed(folder/f'ref{ident}.npz',pos=pos,approx=approx,r=trueR,est=rot)
            cases.append([ident,kind,len(pos),round(np.ptp(pos[:,2]),5)])
    with (folder/'cases.json').open('x')as f:json.dump(cases,f)
    print('new sets',len(cases))
def grade(folder):
    sizes=json.loads((folder/'cases.json').read_text())
    rows=[]
    for ident,kind,count,_ in sizes:
        with np.load(folder/f'ref{ident}.npz',allow_pickle=False)as data:
            p=data['pos'];base=data['approx'];r=data['r'];est=data['est']
        report=np.loadtxt(folder/f'result{ident}.dat',ndmin=2)
        assert len(report)==count and report.shape[1]==8
        do=bool(report[0,0]);tilt=bool(report[0,1])
        after=base+report[:,[2,3,7]]
        rot=Rotation.from_euler('z',report[:,4]).as_matrix()@est
        g,h=report[:,5:7].T;q=np.hypot(g,h)
        u=np.arctan(q)/np.maximum(q,1.e-10)
        final=Rotation.from_rotvec(np.column_stack([h*u,-g*u,np.zeros(count)])).as_matrix()@rot
        err=lambda z:float(np.sqrt(np.mean(z*z)))
        def tilt_err(v):return float(np.degrees(np.sqrt(np.mean(np.arccos(np.clip((r[:,2,:]*v[:,2,:]).sum(axis=1),-1.,1.))**2))))
        row=dict(id=ident,kind=kind,planar=do,tilt=tilt,xy0=err((base-p)[:,:2]),xy1=err((after-p)[:,:2]),z0=err((base-p)[:,2]),z1=err((after-p)[:,2]),rot0=tilt_err(est),rot1=tilt_err(final))
        rows.append(row)
    for k in range(10):
        s=[r for r in rows if r['kind']==k]
        print(k,sum(r['planar']for r in s),sum(r['tilt']for r in s),[round(np.mean([r[key]for r in s]),4).item()for key in 'xy0 xy1 z0 z1 rot0 rot1'.split()])
    with (folder/'audit.json').open('x')as f:json.dump(rows,f,indent=2,allow_nan=False)
if __name__=='__main__':(emit if sys.argv[1]=='make' else grade)(P(sys.argv[2]))
