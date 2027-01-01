"""Compare saved samples to the same mapper with every recorded message.
Requires Python 3.10 or newer. Never rewrites a trajectory or a map."""
from pathlib import Path
import argparse,struct,math,json,re,hashlib,bisect

def read(folder):
    index=(folder/'maps/places.bin').read_bytes()
    magic,version,endian,count=struct.unpack_from('<8sIII',index)
    if magic!=b'LLMPLACE' or version!=1 or endian!=0x01020304 or count<2 or len(index)!=28+4856*count:
        raise ValueError('Invalid pose index')
    times={}
    totals=[];received=[]
    for line in (folder/'slam.log').open(encoding='utf8',errors='replace'):
        t=re.search(r'(?:LIO: create kf|Snapshot: last aligned scan) (\d+), .*?, lio pose:\s*.*?, time: ([\d.]+)',line)
        if t:
            if int(t[1])in times:raise ValueError('Keyframe repeated')
            times[int(t[1])]=float(t[2])
        a=re.search(r'replay total (\d+) (\d+) omitted (\d+) (\d+)',line)
        if a:totals.append([int(t)for t in a.groups()])
        b=re.search(r'SLAM input: lidar=(\d+), imu=(\d+)',line)
        if b:received.append([int(t)for t in b.groups()])
    if len(totals)!=1 or len(received)!=1:raise ValueError('Incomplete logs')
    total=totals[0][:2];omitted=totals[0][2:]
    if [a-b for a,b in zip(total,omitted)]!=received[0]:raise ValueError('Unexpected number of received observations')
    if set(times)!=set(range(count)):raise ValueError('Missing time stamps')
    t=[times[i]for i in range(count)]
    x=[struct.unpack_from('<3d',index,28+i*4856)for i in range(count)]
    if any(a>=b for a,b in zip(t,t[1:]))or not all(math.isfinite(u)for p in x for u in p):
        raise ValueError('Invalid data')
    return (t,x),dict(total=total,omitted=omitted,seen=received[0],index=hashlib.sha256(index).hexdigest())

def at(track,s):
    t,p=track
    j=max(1,min(len(t)-1,bisect.bisect_right(t,s)))
    f=(s-t[j-1])/(t[j]-t[j-1])
    return tuple(a+(b-a)*f for a,b in zip(p[j-1],p[j])),t[j]-t[j-1]

def summary(a):
    if not a:return dict(n=0)
    d=sorted(a);w=.9*(len(d)-1);i=int(w)
    return dict(n=len(d),p90=d[i]+(w-i)*(d[min(i+1,len(d)-1)]-d[i]),peak=d[-1])

def measure(original,variant):
    full,info=read(original)
    masked,result=read(variant)
    if any(info['omitted'])or info['total']!=result['total']:raise ValueError('Invalid reference')
    start=max(full[0][0],masked[0][0]);end=min(full[0][-1],masked[0][-1])
    if not end-start>4.:raise ValueError('Insufficient time overlap')
    diffs=[];bounded=[]
    for i in range(math.ceil(end-start)):
        t=start+i
        a,da=at(full,t);b,db=at(masked,t)
        delta=math.dist(a,b)
        diffs.append(delta)
        if max(da,db)<=3.:bounded.append(delta)
    result.update(all=summary(diffs),bounded=summary(bounded),
        matched_end=math.dist(at(full,end)[0],at(masked,end)[0]),
        start_to_end=math.dist(masked[1][0],masked[1][-1]))
    return result

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('original',type=Path);p.add_argument('variant',type=Path)
    q=p.parse_args()
    print(json.dumps(measure(q.original,q.variant),indent=2,allow_nan=False))
