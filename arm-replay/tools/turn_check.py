"""Independent relative-angle check for a public LibraryF ROS 2 recording.
Each interval boundary uses the next gyroscope stamp within 15 milliseconds.
No absolute orientation or surveyed position is assumed."""
import argparse,json,sqlite3,struct,hashlib
from pathlib import Path
import numpy as np
def exp_map(x):
    theta=np.linalg.norm(x,axis=1)
    hat=np.zeros((len(x),3,3))
    hat[:,0,1]=-x[:,2];hat[:,0,2]=x[:,1]
    hat[:,1,0]=x[:,2];hat[:,1,2]=-x[:,0]
    hat[:,2,0]=-x[:,1];hat[:,2,1]=x[:,0]
    a=np.sinc(theta/np.pi)[:,None,None]
    b=.5*np.sinc(theta/(2*np.pi))[:,None,None]**2
    return np.eye(3)+a*hat+b*(hat@hat)
def rotations(q):
    q=np.asarray(q,dtype=float)
    length=np.linalg.norm(q,axis=1)
    if np.any(abs(length-1.)>1.e-6)or not np.isfinite(q).all():raise ValueError('Invalid quaternion')
    u=q/length[:,None]
    u[u[:,3]<0]*=-1.
    a=np.linalg.norm(u[:,:3],axis=1)
    scale=np.divide(2*np.arctan2(a,u[:,3]),a,out=np.full(len(a),2.),where=a>0.)
    return exp_map(u[:,:3]*scale[:,None])
def digest(f):
    s=hashlib.sha256()
    with f.open('rb')as fd:
        for q in iter(lambda:fd.read(4<<20),b''):s.update(q)
    return s.hexdigest()
def load_gyro(f):
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import Imu
    data=json.loads((Path(__file__).resolve().parent.parent/'inputs.json').read_bytes())['library']
    if digest(f)!=data['sha256']:raise ValueError('Expected original LibraryF DB3')
    db=sqlite3.connect(f.resolve().as_uri()+'?mode=ro&immutable=1',uri=True)
    try:
        db.execute('pragma query_only=on')
        db.execute('pragma trusted_schema=off')
        k,=db.execute("SELECT id FROM topics WHERE name='/IMU' AND type='sensor_msgs/msg/Imu'").fetchone()
        values=[]
        for (blob,)in db.execute('SELECT data FROM messages WHERE topic_id=? ORDER BY timestamp,id',(k,)):
            m=deserialize_message(blob,Imu);w=m.angular_velocity
            values.append((m.header.stamp.sec+m.header.stamp.nanosec*1.e-9,w.x,w.y,w.z))
    finally:db.close()
    a=np.asarray(values)
    t=a[:,0]
    if len(a)!=data['counts']['/IMU']or np.min(np.diff(t))<=0. or not np.isfinite(a).all():raise ValueError('IMU metadata')
    w=.5*(a[1:,1:]+a[:-1,1:])-np.median(a[:300,1:],axis=0)
    # Midpoint rule in the local sensor frame. Only short relative rotations are compared.
    inc=exp_map(w*np.diff(t)[:,None])
    r=np.eye(3);rot=[r]
    for m in inc:r=r@m;rot.append(r)
    return t,np.stack(rot)
def read_poses(p):
    with (p/'maps/places.bin').open('rb')as fd:
        magic,ver,order,n=struct.unpack('<8sIII',fd.read(20));fd.read(8)
        if (magic,ver,order)!=(b'LLMPLACE',1,0x01020304)or not 0<n<=8192:raise ValueError('places.bin header')
        quaternions=[]
        for i in range(n):
            qs=struct.unpack('<7d',fd.read(56))[3:]
            quaternions.append(qs)
            if len(fd.read(4800))!=4800:raise ValueError('short descriptor')
        if fd.read(1):raise ValueError('extra bytes')
    import re
    stamps={}
    for line in (p/'slam.log').open(errors='replace'):
        item=re.search(r'(?:LIO: create kf|Snapshot: last aligned scan) (\d+), .*?, lio pose:\s*.*?, time: ([\d.]+)',line)
        if item:
            if int(item[1])in stamps:raise ValueError('duplicate')
            stamps[int(item[1])]=float(item[2])
    if len(stamps)!=n:raise ValueError('missing time samples')
    times=np.array([stamps[i]for i in range(n)])
    if np.min(np.diff(times))<=0.:raise ValueError('non-monotone')
    return times,rotations(quaternions)
def compare(track,gyro):
    keys,rot=track
    clock,imu=gyro
    t=keys-keys[0]
    # Use the first recorded IMU at or after a keyframe, within 15 ms.
    ix=np.searchsorted(clock,keys).clip(1,len(clock)-1)
    i=np.arange(len(keys));j=np.searchsorted(keys,keys+4.)
    valid=j<len(keys)
    i,j=i[valid],j[valid]
    ok=(keys[j]-keys[i]<6.)&(abs(clock[ix[i]]-keys[i])<.015)&(abs(clock[ix[j]]-keys[j])<.015)
    i,j=i[ok],j[ok]
    a=imu[ix[i]].swapaxes(1,2)@imu[ix[j]]
    b=rot[i].swapaxes(1,2)@rot[j]
    delta=a.swapaxes(1,2)@b
    sn=np.linalg.norm(delta-delta.swapaxes(1,2),axis=(1,2))/np.sqrt(8.)
    cs=.5*(np.trace(delta,axis1=1,axis2=2)-1.)
    err=np.degrees(np.arctan2(sn,cs))
    def stats(v):
        if len(v)==0:return dict(n=0)
        return dict(n=len(v),p90_deg=float(np.quantile(v,.90)),max_deg=float(v.max()))
    return dict(all=stats(err),late=stats(err[(t[i]>1030.)&(t[i]<1080.)]))
if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('db3',type=Path)
    parser.add_argument('runs',type=Path,nargs='+')
    args=parser.parse_args()
    gyro=load_gyro(args.db3)
    for f in args.runs:print(f.name,json.dumps(compare(read_poses(f),gyro)))
