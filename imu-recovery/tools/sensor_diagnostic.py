"""Optional, offline check of short relative orientation increments in a public ROS bag.
The application never sees these statistics. No coordinates, timestamps or streams are exported."""
from pathlib import Path
import argparse,sqlite3,json,hashlib
from contextlib import closing
import numpy as np
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Imu

def exp_map(x):
    t=np.linalg.norm(x,axis=1)
    k=np.zeros((len(x),3,3))
    k[:,0,1]=-x[:,2];k[:,0,2]=x[:,1]
    k[:,1,0]=x[:,2];k[:,1,2]=-x[:,0]
    k[:,2,0]=-x[:,1];k[:,2,1]=x[:,0]
    return np.eye(3)+np.sinc(t/np.pi)[:,None,None]*k+(.5*np.sinc(t/(2.*np.pi))**2)[:,None,None]*(k@k)
def rotations(q):
    u=q/np.linalg.norm(q,axis=1)[:,None]
    u[u[:,3]<0]*=-1.
    a=np.linalg.norm(u[:,:3],axis=1)
    factor=np.divide(2*np.arctan2(a,u[:,3]),a,out=np.full_like(a,2.),where=a>0.)
    return exp_map(u[:,:3]*factor[:,None])

def digest(f):
    sha=hashlib.sha256()
    with f.open('rb')as stream:
        for part in iter(lambda:stream.read(4<<20),b''):sha.update(part)
    return sha.hexdigest()

def report(db,scene):
    meta=json.loads((Path(__file__).resolve().parent.parent/'inputs.json').read_bytes())[scene]
    db=db.resolve()
    if db.stat().st_size!=meta['bytes']or digest(db)!=meta['sha256']:raise ValueError('Unknown recording')
    samples=[]
    with closing(sqlite3.connect(db.as_uri()+'?mode=ro&immutable=1',uri=True))as con:
        con.execute('PRAGMA query_only=ON')
        con.execute('PRAGMA trusted_schema=OFF')
        channel,=con.execute("SELECT id FROM topics WHERE name='/IMU' AND type='sensor_msgs/msg/Imu'").fetchone()
        for data, in con.execute('SELECT data FROM messages WHERE topic_id=? ORDER BY timestamp,id',(channel,)):
            m=deserialize_message(data,Imu)
            q=m.orientation;w=m.angular_velocity
            samples.append([m.header.stamp.sec+m.header.stamp.nanosec*1.e-9,q.x,q.y,q.z,q.w,w.x,w.y,w.z,
                            *[m.orientation_covariance[k]for k in (0,4,8)]])
    if len(samples)!=meta['counts']['/IMU']:raise ValueError('Message count')
    d=np.asarray(samples);t=d[:,0];dt=np.diff(t)
    if not np.all(np.isfinite(d)) or np.min(dt)<=0.:raise ValueError('Non-monotonic or invalid record')
    valid=np.abs(np.linalg.norm(d[:,1:5],axis=1)-1.)<.02
    valid&=(d[:,8:]>=0.).all(axis=1)&(d[:,8:]<=.12).all(axis=1)
    if not valid.all():return dict(scene=scene,total=len(t),usable=int(valid.sum()),compared=False)
    attitude=rotations(d[:,1:5])
    w=d[:,5:8]-np.median(d[:300,5:8],axis=0)
    inc=exp_map(.5*(w[1:]+w[:-1])*dt[:,None])
    r=np.empty((len(t),3,3));r[0]=np.eye(3)
    for j,m in enumerate(inc):r[j+1]=r[j]@m
    table={}
    for seconds in (.025,.1,.25,.5,1.,2.,4.,8.,30.):
        a=np.arange(0,len(t),max(1,int(seconds*35)))
        b=np.searchsorted(t,t[a]+seconds)
        a=a[b<len(t)];b=b[:len(a)]
        if not len(a):continue
        raw=r[a].swapaxes(1,2)@r[b]
        diff=raw.swapaxes(1,2)@(attitude[a].swapaxes(1,2)@attitude[b])
        sn=np.linalg.norm(diff-diff.swapaxes(1,2),axis=(1,2))/np.sqrt(8.)
        cs=.5*(np.trace(diff,axis1=1,axis2=2)-1.)
        abs_angle=np.degrees(np.arctan2(sn,cs))
        yaw=np.abs(np.degrees(np.arctan2(-diff[:,0,1],diff[:,0,0])))
        def stats(x):return {k:float(y)for k,y in zip(('median','p90','p99','peak'),np.quantile(x,[.5,.9,.99,1.]))}
        table[str(seconds)]=dict(total=len(a),angle=stats(abs_angle),yaw=stats(yaw))
    return dict(scene=scene,total=len(t),usable=int(valid.sum()),compared=True,
                unknown_diagonal=int(np.all(d[:,8:]==0.,axis=1).sum()),sensors=table)

if __name__=='__main__':
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('scene',choices=['library','field','office'])
    ap.add_argument('db3',type=Path)
    a=ap.parse_args()
    print(json.dumps(report(a.db3,a.scene),indent=1,allow_nan=False))
