"""Offline validation of an unmodified ROS 2 SQLite recording and the saved map.
Use the same tested build for both programs. No hardware or external ROS domain.
An optional instrumentation patch exports per-keyframe returns for offline analysis.
"""
from pathlib import Path as P
import datetime,math,os,json,hashlib,time,subprocess,sys,re,struct,statistics,sqlite3,argparse
import signal,resource
def sha(p):
    h=hashlib.sha256()
    with p.open('rb')as f:
        while True:
            b=f.read(4*1024**2)
            if not b:break
            h.update(b)
            if hasattr(os,'posix_fadvise')and f.tell()%(128*1024**2)==0:
                os.posix_fadvise(f.fileno(),0,f.tell(),os.POSIX_FADV_DONTNEED)
    return h.hexdigest()
def write(p,d):
    with p.open('x',encoding='utf8')as f:json.dump(d,f,indent=1,allow_nan=False)
def verify(p):
    s=p.read_bytes()
    magic,version,endian,n,_=struct.unpack_from('<8sIIIQ',s)
    assert magic==b'LLMPLACE' and version==1 and endian==0x01020304 and 0<n<=1000000
    assert len(s)==28+4856*n
    t=[struct.unpack_from('<7d',s,28+4856*j) for j in range(n)]
    assert all(all(math.isfinite(k)for k in e) and abs(sum(v*v for v in e[3:])-1.)<.0002 for e in t)
    return t
def run(args):
    item=json.loads(args.manifest.read_bytes())[args.scene]
    src=args.bags.resolve()/args.scene/item['input']
    assert re.fullmatch(r'[\w.\-]+\.db3',item['input'])
    assert src.stat().st_size==item['bytes'] and sha(src)==item['sha256']
    with sqlite3.connect(src.as_uri()+'?mode=ro&immutable=1',uri=True)as db:
        db.execute('pragma query_only=on')
        db.execute('pragma trusted_schema=off')
        names=dict(db.execute('select id,name from topics'))
        m={names[u]:n for u,n in db.execute('select topic_id,count(*) from messages group by topic_id')}
        assert m==item['counts']
    original=args.preset.read_text(encoding='utf8')
    for flag in ['with_ui','with_2dui','with_g2p5','pub_tf']:
        original,num=re.subn('^  '+flag+r':\s*(true|false)\b','  '+flag+': false',original,flags=re.M)
        assert num==1
    original,num=re.subn('^  skip_lidar_num: *[0-9]+','  skip_lidar_num: '+str(args.skip),original,flags=re.M)
    assert num==1
    m20='/LIDAR/POINTS'in m
    lidar,imu=('/LIDAR/POINTS','/IMU')if m20 else('/livox/lidar','/livox/imu')
    assert all(key in original and key in m for key in (lidar,imu))
    expected=[m[lidar],m[imu]]
    path=args.out.resolve()
    path.mkdir(exist_ok=False,parents=True)
    cfg=path/'run.yaml';cfg.write_text(original,encoding='utf8')
    maps=path/'maps'
    env=dict(os.environ)
    env.update(ROS_LOCALHOST_ONLY='1',OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1',OMP_THREAD_LIMIT='1')
    if args.observe:env['LIGHTNING_WRITE_AUDIT']='1'
    else:env.pop('LIGHTNING_WRITE_AUDIT',None)
    stats=dict(scene=args.scene,input_sha256=item['sha256'],params_sha256=sha(cfg),database_bytes=item['bytes'],skip=args.skip,
            audit=args.observe,started_utc=datetime.datetime.now(datetime.timezone.utc).isoformat(timespec='seconds'),
            cpu_affinity=sorted(os.sched_getaffinity(0)),expected=expected)
    if args.library:stats['library_sha256']=sha(args.library)
    def snapshot():return {f.relative_to(maps).as_posix():sha(f)for f in sorted(maps.rglob('*'))if f.is_file()}
    def single(track):
        mode='loc' if track else 'slam'
        exe=args.bin.resolve()/('run_'+mode+'_offline')
        assert exe.is_file()
        lib=subprocess.check_output(['ldd',str(exe)],env=env,text=True)
        assert 'not found'not in lib
        if args.library:assert 'liblightning.libs.so => '+str(args.library.resolve())+' 'in lib
        log=path/(mode+'.log');trajectory=path/'loc.tum'
        cmd=[str(exe),'--console=verbose','--log_dir='+str(path/(mode+'-detail')),'--config='+str(cfg),
             '--input_bag='+str(src),'--map_path='+str(maps)]
        if track:cmd+=['--trajectory='+str(trajectory)]
        start=time.monotonic()
        with log.open('xb')as f,src.open('rb')as read,log.open(errors='replace')as lines:
            proc=subprocess.Popen(cmd,cwd=path,stdin=subprocess.DEVNULL,stdout=f,stderr=subprocess.STDOUT,env=env)
            try:
                while proc.poll()is None:
                    try:proc.wait(timeout=5.)
                    except subprocess.TimeoutExpired:pass
                    if time.monotonic()-start>max(600.,item['duration_ns']*3.e-9):raise TimeoutError(mode+' replay')
                    if hasattr(os,'posix_fadvise'):os.posix_fadvise(read.fileno(),0,0,os.POSIX_FADV_DONTNEED)
                    if not track:
                        for line in lines:
                            hit=re.search(r'LIO: create kf \d+, state:\s*(.*?), kf opt pose:',line)
                            if hit and not all(math.isfinite(float(q))and abs(float(q))<5000. for q in hit[1].split()):
                                raise ArithmeticError('Unbounded coordinate in an offline test')
            finally:
                if proc.poll()is None:
                    proc.terminate()
                    try:proc.wait(timeout=10)
                    except subprocess.TimeoutExpired:proc.kill();proc.wait()
            assert proc.returncode==0,(mode,proc.returncode)
        record=dict(exe_sha256=sha(exe),elapsed_s=round(time.monotonic()-start,4))
        with log.open(errors='replace')as f:
            saw=[];gap=0;zero=0;stale=0;corrected=0;alerts=0;shifts=[];tail=[]
            for line in f:
                k=re.search(r'SLAM input: lidar=(\d+), imu=(\d+)',line)
                if k and not track:saw=[int(k[1]),int(k[2])]
                k=re.search(r'Localization complete: matches=(\d+), valid=(\d+), lidar=(\d+), imu=(\d+)',line)
                if k and track:
                    attempt,valid,l,i=map(int,k.groups())
                    record.update(attempted=attempt,valid=valid)
                    saw=[l,i]
                if 'get abnormal dt:'in line:gap+=1
                if 'lidar loop back'in line.lower()or 'out-of-order LiDAR'in line:stale+=1
                if 'sensor input queue overflow' in line:alerts+=1
                if '[ mapping ]'in line:
                    corrected+=1;zero+=int(bool(re.search(r'effect num : 0\b',line)))
                k=re.search(r'(revisit slope applied|multi-view solve applied) ([01])',line)
                if k:shifts.append([k[1],int(k[2])])
                k=re.search(r'Snapshot: last aligned scan (\d+), relative translation: (\S+),',line)
                if k:tail.append([int(k[1]),float(k[2])])
        record.update(seen=saw,all_inputs=saw==expected,imu_interruptions=gap,stale=stale,queue_alerts=alerts)
        if not track:
            poses=verify(maps/'places.bin')
            record.update(keyframes=len(poses),height_span_m=max(p[2]for p in poses)-min(p[2]for p in poses),
                          length_m=sum(math.dist(x[:3],y[:3])for x,y in zip(poses,poses[1:])),
                          endpoint_gap_m=math.dist(poses[0][:3],poses[-1][:3]),dz_m=poses[-1][2]-poses[0][2],
                          corrections=corrected,no_matches=zero,refinements=shifts,extra_final_scan=tail)
        else:
            a=[]
            with trajectory.open()as f:
                for row in f:
                    if not row.strip()or row.startswith('#'):continue
                    pose=list(map(float,row.split()))
                    assert len(pose)==8 and all(map(math.isfinite,pose)) and abs(sum(v*v for v in pose[4:])-1)<.001
                    a.append(pose[0])
            gaps=[b-a0 for a0,b in zip(a,a[1:])]
            record.update(loc_rows=len(a),max_gap_s=max(gaps,default=None),backwards=sum(g<0 for g in gaps),
                          valid_fraction=record.get('valid',0)/max(1,record.get('attempted',0)))
            record['consistent']=bool(len(a)>1 and len(a)==record.get('valid')and not record['backwards'])
        stats[mode]=record
        print(path.name,mode,record,flush=True)
        write(path/(mode+'.json'),record)
        assert record['all_inputs'],(saw,expected)
    single(False)
    docs=snapshot()
    assert docs.get('places.bin')and docs.get('global.pcd')
    stats.update(map_count=len(docs),places_sha256=docs['places.bin'],cloud_sha256=docs['global.pcd'])
    if args.observe:assert docs.get('views.xyzbin')
    if args.localize:
        single(True)
        stats['same_recording']=True;stats['map_unchanged']=snapshot()==docs
        assert stats['map_unchanged']
    if args.points:
        with (path/'points.xyz').open('xb')as f:subprocess.run([str(args.points.resolve()),str(maps/'global.pcd')],stdout=f,check=True,env=env)
    assert sha(src)==item['sha256']
    write(path/'test.json',stats)
    print(path.name,'verified',stats['cloud_sha256'],flush=True)
if __name__=='__main__':
    if not __debug__:raise SystemExit('Checks must remain enabled')
    a=argparse.ArgumentParser(description=__doc__)
    a.add_argument('--scene',required=True);a.add_argument('--skip',choices=(0,2),type=int,default=2)
    for k in ['bin','preset','out','manifest','bags']:a.add_argument('--'+k,required=True,type=P)
    for k in ['library','points']:a.add_argument('--'+k,type=P)
    for k in ['observe','localize']:a.add_argument('--'+k,action='store_true')
    run(a.parse_args())
