"""Paired offline ROS 2 mapping and localization only.

Run separately in the sourced environment of each checkout. Reports and
raw artifacts go under the chosen new workspace. No firmware or live topics.
"""
from pathlib import Path
import argparse, hashlib, json, math, os, re, resource, statistics, struct, subprocess, time
from datetime import datetime, timezone
HERE=Path(__file__).resolve().parent
ROOT=HERE.parent
LABELS={'library':('LibraryAX','LibraryKX'),'office':('OfficeA','OfficeKX'),'building3':('MidA','MidKX')}
def digest(p):
    h=hashlib.sha256()
    with Path(p).open('rb')as f:
        for chunk in iter(lambda:f.read(1024**2),b''):h.update(chunk)
    return h.hexdigest()
def verify(bag,folder):
    item=json.loads((ROOT/'inputs.json').read_text())[bag]
    raw=folder/item['input']
    if not (folder/'metadata.yaml').is_file() or raw.stat().st_size!=item['bytes'] or digest(raw)!=item['sha256']:
        raise ValueError('Use the specified public bag with its metadata.yaml')
    if len(list(folder.glob('*.db3')))!=1:raise ValueError('Keep exactly one recording per bag directory')
    return item
def collect(folder):
    return {str(k.relative_to(folder)):digest(k) for k in sorted(folder.rglob('*')) if k.is_file()}
def execute(cmd,dest,file,db,observer=False):
    env=dict(os.environ,OMP_NUM_THREADS='1',OPENBLAS_NUM_THREADS='1',OMP_THREAD_LIMIT='1',ROS_LOCALHOST_ONLY='1',ROS_DOMAIN_ID='218')
    if observer:env['LIGHTNING_WRITE_AUDIT']='1'
    else:env.pop('LIGHTNING_WRITE_AUDIT',None)
    start=time.monotonic()
    with (dest/file).open('xb')as out:
        with subprocess.Popen(cmd,env=env,cwd=dest,stdout=out,stderr=subprocess.STDOUT,stdin=subprocess.DEVNULL)as task:
            while task.poll()is None:
                try:task.wait(timeout=6)
                except subprocess.TimeoutExpired:
                    if time.monotonic()-start>7200:
                        task.terminate()
                        try:task.wait(timeout=10)
                        except subprocess.TimeoutExpired:task.kill()
                        raise
                    if hasattr(os,'posix_fadvise')and db.stat().st_size>2_000_000_000:
                        with db.open('rb')as f:os.posix_fadvise(f.fileno(),0,0,os.POSIX_FADV_DONTNEED)
        if task.returncode:raise RuntimeError('Inspect '+str(dest/file))
    return round(time.monotonic()-start,4)
def recorded(maps,log,topic,imu):
    track={};loops=[];seen={};outliers=[];other=0;structural=[]
    with log.open(errors='ignore')as f:
        for line in f:
            m=re.search(r'LIO: create kf (\d+), .*?, lio pose:\s*(.*?), time: ([\d.]+)',line)
            if m:
                k=int(m[1]);pos=list(map(float,m[2].split()))
                assert k not in track and len(pos)==3
                track[k]=[float(m[3]),*pos]
            m=re.search(r'SLAM input: lidar=(\d+), imu=(\d+)',line)
            if m:seen={topic:int(m[1]),imu:int(m[2])}
            m=re.search(r'optimize finished, loops: (\d+)',line)
            if m:loops.append(int(m[1]))
            m=re.search(r'loop outliers: (\d+)/(\d+)',line)
            if m:outliers.append([int(m[1]),int(m[2])])
            m=re.search(r'structural adjustment: applied ([01])',line)
            if m:structural.append(int(m[1]))
            if re.search(r'(^[EF]\d{4} |failed to|bad alloc|nan state|invalid state|imu loop back)',line,re.I):other+=1
    p=(maps/'places.bin').read_bytes()
    magic,vers,endian,n=struct.unpack_from('<8s3I',p)
    assert (magic,vers,endian)==(b'LLMPLACE',1,0x01020304)
    assert len(p)==28+n*(56+1200*4) and n>0
    assert set(range(n))==set(track)
    traj=[]
    for i in range(n):
        xyz=list(struct.unpack_from('<3d',p,28+i*(56+1200*4)))
        row=track[i]+xyz
        assert all(math.isfinite(z)for z in row)
        traj.append(row)
    assert all(a[0]<b[0]for a,b in zip(traj,traj[1:]))
    stats=dict(input_seen=seen,keyframes=n,diagnostic_lines=other,structure=structural,
               loops_at_last=loops[-1]if loops else None,outliers_at_last=outliers[-1]if outliers else None,
               path_length_m=sum(math.dist(a[4:],b[4:])for a,b in zip(traj,traj[1:])),
               height_span_m=max(r[-1]for r in traj)-min(r[-1]for r in traj))
    return stats,traj
def inspect_loc(trajectory,log):
    report=None;confidence=[];stamps=[]
    with log.open(errors='ignore')as f:
        for line in f:
            m=re.search(r'Localization complete: matches=(\d+), valid=(\d+), lidar=(\d+), imu=(\d+)',line)
            if m:report=list(map(int,m.groups()))
            m=re.search(r'Localization match: valid=(\d), confidence=([0-9.eE+-]+)',line)
            if m and int(m[1]):confidence.append(float(m[2]))
    with trajectory.open()as f:
        for line in f:
            r=list(map(float,line.split()))
            assert len(r)==8 and all(math.isfinite(x)for x in r)
            assert abs(math.sqrt(sum(x*x for x in r[4:]))-1.)<1.e-4
            stamps.append(r[0])
    assert report and len(stamps)>1
    a,b,l,i=report;gaps=[y-x for x,y in zip(stamps,stamps[1:])]
    return dict(attempted=a,valid=b,coverage=b/a if a else 0,sensor_messages=[l,i],
                finite_unit_poses=len(stamps),negative_deltas=sum(x<0 for x in gaps),max_gap_s=max(gaps),
                median_confidence=statistics.median(confidence)if confidence else None)
def main(a):
    if not __debug__:raise RuntimeError('Do not disable validation with -O')
    kind=a.bag;revision=int(a.build=='candidate')
    label=LABELS[kind][revision]
    folder=a.recording.resolve()
    item=verify(kind,folder)
    cfgid=('mid360'if kind=='building3'else('m20-optimized'if revision else'm20-default'))+'.yaml'
    cfg=ROOT/'config'/cfgid
    dest=(a.out/'measured'/label).resolve()
    dest.mkdir(parents=True,exist_ok=False)
    poses=dest/'poses.csv';track=dest/'track.tum';maps=dest/'maps';db=folder/item['input']
    (dest/'run.yaml').write_bytes(cfg.read_bytes())
    topic,imu=('/livox/lidar','/livox/imu')if kind=='building3'else('/LIDAR/POINTS','/IMU')
    shared=['--console=verbose','--config='+str(cfg),'--input_bag='+str(folder),'--map_path='+str(maps)]
    def cmd(mode):
        exe='run_'+mode+'_offline'
        return [str((a.bin/exe).resolve())]if a.bin else ['ros2','run','lightning',exe]
    start=datetime.now(timezone.utc).isoformat(timespec='seconds')
    elapsed=execute(cmd('slam')+shared+['--log_dir='+str(dest/'slam-detail')],dest,'run.log',db,True)
    before=collect(maps)
    m,traj=recorded(maps,dest/'run.log',topic,imu)
    m.update(label=label,cfg=cfgid,bag=kind,bag_sha256=item['sha256'],cfg_sha256=digest(cfg),expected=item['counts'],
             source=a.build,started_utc=start,synthetic=False,elapsed_wall_s=elapsed,returncode=0,
             all_sensor_messages=all(m['input_seen'].get(k)==item['counts'][k]for k in [topic,imu]))
    assert m['all_sensor_messages']
    with poses.open('x')as f:
        print('id,time,lio_x,lio_y,lio_z,opt_x,opt_y,opt_z',file=f)
        for i,row in enumerate(traj):print(i,*row,sep=',',file=f)
    for name in ('global.pcd','places.bin'):
        m[name]=dict(bytes=(maps/name).stat().st_size,sha256=before[name])
    if 'views.xyzbin'in before:
        # Expose one read-only view of the exported observations to the scoring tools.
        os.link(maps/'views.xyzbin',dest/'views.xyzbin')
        m['views_sha256']=before['views.xyzbin']
    elif kind=='library':raise RuntimeError('Build both measured variants with viewsOnly.patch for the bend metrics')
    xyz=dest/'points.xyz'
    with xyz.open('xb')as out:
        subprocess.run([str(a.extractor.resolve()),str(maps/'global.pcd')],stdout=out,check=True)
    assert xyz.stat().st_size>0 and xyz.stat().st_size%12==0
    m.update(points=xyz.stat().st_size//12,points_sha256=digest(xyz))
    (dest/'measured.json').write_text(json.dumps(m,indent=2,allow_nan=False))
    print('mapped',label,m['points'],m['path_length_m'],m['structure'],flush=True)
    t=execute(cmd('loc')+shared+['--trajectory='+str(track),'--log_dir='+str(dest/'loc-detail')],dest,'loc.log',db)
    result=inspect_loc(track,dest/'loc.log')
    result.update(unchanged_map=before==collect(maps),elapsed_wall_s=t,source=a.build,returncode=0,
                  full_input=result['sensor_messages']==[item['counts'][topic],item['counts'][imu]])
    passed=(result['unchanged_map']and result['full_input']and result['valid']==result['finite_unit_poses']and
       result['coverage']>=.99 and result['negative_deltas']==0 and result['max_gap_s']<=1.)
    result['tracking_gate']=passed
    (dest/'locReplay.json').write_text(json.dumps(result,indent=2,allow_nan=False))
    print('replay',label,result,flush=True)
    if not passed:raise RuntimeError('Localization check failed')
if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--bag',required=True,choices=LABELS)
    p.add_argument('--build',required=True,choices=['original','candidate'])
    p.add_argument('--recording',type=Path,required=True)
    p.add_argument('--out',type=Path,required=True)
    p.add_argument('--extractor',type=Path,required=True)
    p.add_argument('--bin',type=Path,help='Optional directory holding both offline executables, otherwise use ros2 run.')
    main(p.parse_args())
