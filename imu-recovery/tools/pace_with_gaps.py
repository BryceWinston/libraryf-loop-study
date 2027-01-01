"""Feed recorded LiDAR and IMU messages to unmodified online ROS entry points.
This runner is restricted to a private, loopback-only network namespace.
The source recording is opened read-only. All outputs are new local files.
"""
import os,socket,sys,argparse,math,statistics as stats,hashlib,json,sqlite3,signal,subprocess,time,re,struct
from pathlib import Path as P
def isolated():
    if {name for _,name in socket.if_nameindex()}!={'lo'} or os.environ.get('ROS_LOCALHOST_ONLY')!='1':
        raise RuntimeError('Requires an isolated local ROS test environment with loopback only')
def digest(path):
    h=hashlib.sha256()
    with path.open('rb')as f:
        for chunk in iter(lambda:f.read(1<<20),b''):
            h.update(chunk)
            if hasattr(os,'posix_fadvise')and f.tell()%(64<<20)==0:
                os.posix_fadvise(f.fileno(),0,f.tell(),os.POSIX_FADV_DONTNEED)
        if hasattr(os,'posix_fadvise'):os.posix_fadvise(f.fileno(),0,0,os.POSIX_FADV_DONTNEED)
    return h.hexdigest()
def fingerprint(root):
    return {q.relative_to(root).as_posix():digest(q)for q in sorted(root.rglob('*'))if q.is_file()}
def last_status(log):
    lines=log.read_text(errors='ignore')
    def extract(pattern):
        result=re.findall(pattern,lines)
        if result:return list(map(int,result[-1]))
        return []
    return dict(received=extract(r'received +(\d+)/(\d+)'),mapping=extract(r'LIO updates +(\d+) +\| keyframes +(\d+)'),
                tracking=extract(r'LIO updates +(\d+) +\| matches +(\d+)/(\d+)'))
def validate_track(path):
    times=[]
    with path.open(encoding='utf8')as f:
        for line in f:
            x=list(map(float,line.split()));assert len(x)==8 and all(math.isfinite(v)for v in x)
            assert abs(sum(z*z for z in x[4:])-1)<.0002
            times.append(x[0])
    assert len(times)>1
    gaps=[t-s for s,t in zip(times,times[1:])]
    return dict(poses=len(times),interval=times[-1]-times[0],negative=sum(x<0 for x in gaps),max_gap=max(gaps))
def input_stream(path,topic1,topic2):
    """Bound storage latency in the player. Order, bytes, timestamps, rate and estimator stay unchanged."""
    from collections import deque
    from threading import Thread,Condition
    items=deque()
    sync=Condition()
    budget=160*1024**2
    nbytes=0;done=False;stop=False;errors=[]
    def reader():
        nonlocal nbytes,done
        try:
            for item in input_stream_raw(path,topic1,topic2):
                size=len(item[-1])+128
                if size>budget:raise ValueError("single message exceeds player buffer")
                with sync:
                    sync.wait_for(lambda:stop or (nbytes+size<=budget and len(items)<16000))
                    if stop:break
                    nbytes+=size;items.append((size,item));sync.notify_all()
        except BaseException as e:errors.append(e)
        finally:
            with sync:
                done=True;sync.notify_all()
    task=Thread(target=reader,name='bounded recording reader',daemon=True)
    task.start()
    try:
        with sync:
            if not sync.wait_for(lambda:done or nbytes>=budget//2 or len(items)>=8000,timeout=45.):raise TimeoutError('recording prefetch')
            print('player buffered',len(items),'messages',nbytes,'bytes before first publication',flush=True)
        while True:
            with sync:
                if not sync.wait_for(lambda:done or len(items)>0,timeout=25.):raise TimeoutError('recording read')
                if errors:raise errors[0]
                if not items:break
                size,item=items.popleft();nbytes-=size;sync.notify_all()
            yield item
    finally:
        with sync:stop=True;sync.notify_all()
        task.join(timeout=5.)
        if task.is_alive():raise TimeoutError('recording reader did not stop')


def input_stream_raw(path,topic1,topic2):
    conn=sqlite3.connect(path.as_uri()+'?mode=ro&immutable=1',uri=True)
    conn.execute('pragma query_only=on');conn.execute('pragma cache_size=-32768')
    topics={t:(i,d,r)for i,t,d,r in conn.execute('SELECT id,name,type,serialization_format FROM topics')}
    a,b=topics[topic1],topics[topic2]
    assert a[2]==b[2]=='cdr'
    assert a[1]=='sensor_msgs/msg/PointCloud2'and b[1]=='sensor_msgs/msg/Imu'
    with path.open('rb')as raw:
        q=conn.execute('SELECT topic_id,timestamp,data FROM messages WHERE topic_id IN (?,?) ORDER BY timestamp,id',(a[0],b[0]))
        for index,(topic,t,payload) in enumerate(q):
            if index%750==0 and hasattr(os,'posix_fadvise'):
                os.posix_fadvise(raw.fileno(),0,0,os.POSIX_FADV_DONTNEED)
            yield 0 if topic==a[0]else 1,t,payload
        if hasattr(os,'posix_fadvise'):os.posix_fadvise(raw.fileno(),0,0,os.POSIX_FADV_DONTNEED)
    conn.close()
def run(mode,exe,params,bag,out,expect,rate):
    isolated()
    import rclpy
    from sensor_msgs.msg import Imu,PointCloud2
    from lightning.srv import SaveMap
    from rclpy.qos import QoSProfile,HistoryPolicy,ReliabilityPolicy
    cwd=out/mode;cwd.mkdir()
    terminal=cwd/'console.log';folder=out/'slam'/'data'/'capture'
    track=cwd/'locations.tum'
    cmd=[str(exe),'--config='+str(params),'--console=plain','--log_dir='+str(cwd/'run')]
    if mode=='slam':cmd+=['--map_name=capture']
    else:cmd+=['--map_path='+str(folder),'--trajectory='+str(track)]
    node=rclpy.create_node('recording_player_'+mode)
    names=publish_names
    seen=[0,0];delay=[];resp=None;save_time=None
    for name in names:
        if node.count_publishers(name)>0:raise RuntimeError('An input publisher already exists in the test namespace')
    streams=[node.create_publisher(kind,key,QoSProfile(history=HistoryPolicy.KEEP_LAST,depth=depth,
                reliability=ReliabilityPolicy.RELIABLE))
            for key,kind,depth in zip(names,(PointCloud2,Imu),(16,1000))]
    receiver=node.create_client(SaveMap,'/lightning/save_map')if mode=='slam'else None
    with terminal.open('xb')as file:
        task=subprocess.Popen(["taskset","-c",application_cpus]+cmd,stdout=file,stderr=subprocess.STDOUT,cwd=cwd)
        try:
            deadline=time.monotonic()+42.
            while True:
                if task.poll()is not None:raise RuntimeError('Application stopped before discovery: '+str(task.returncode))
                if time.monotonic()>deadline:raise TimeoutError('ROS endpoint discovery failed')
                if all(s.get_subscription_count()==1 for s in streams)and (not receiver or receiver.service_is_ready()):break
                rclpy.spin_once(node,timeout_sec=.07)
            print(mode,'ready',round(time.monotonic(),3),flush=True)
            first=None;start=0.;dt=0.
            for channel,stamp,data in input_stream(bag,'/LIDAR/POINTS','/IMU'):
                if first is None:
                    first=stamp;start=time.monotonic()
                dt=(stamp-first)*1.e-9
                target=start+dt/rate;rest=target-time.monotonic()
                if rest>0:time.sleep(rest)
                if task.poll()is not None:raise RuntimeError('Application exited during replay')
                delay.append(time.monotonic()-target)
                streams[channel].publish(data)
                seen[channel]+=1
                if not channel and seen[channel]%500==0:print(mode,seen,'seconds',round(dt,2),flush=True)
            played=time.monotonic()-start
            assert seen==expect
            print(mode,'sent',seen,round(played,3),flush=True)
            # Allow the private subscriber's queue to drain. The SaveMap
            # service also waits for both mapping worker queues internally.
            deadline=time.monotonic()+96.;mark=None;stable=None
            while time.monotonic()<deadline:
                if task.poll()is not None:raise RuntimeError('Exited before end of input')
                rclpy.spin_once(node,timeout_sec=.4)
                state=last_status(terminal)
                if not state['received']:continue
                if mark!=state:
                    mark=state;stable=time.monotonic();continue
                idle=time.monotonic()-stable
                if idle>3. and (state['received']==expect or idle>9.):break
            print(mode,'drained',last_status(terminal),flush=True)
            if receiver:
                dest=SaveMap.Request();dest.map_id='capture'
                before=time.monotonic()
                future=receiver.call_async(dest)
                rclpy.spin_until_future_complete(node,future,timeout_sec=420.)
                if not future.done():raise RuntimeError('SaveMap did not complete')
                resp=int(future.result().response);save_time=time.monotonic()-before
                print(mode,'SaveMap',resp,round(save_time,3),flush=True)
                if resp!=0:raise RuntimeError('SaveMap returned '+str(resp))
        finally:
            if task.poll()is None:
                task.send_signal(signal.SIGINT)
                try:task.wait(timeout=75)
                except subprocess.TimeoutExpired:
                    task.terminate()
                    try:task.wait(timeout=15)
                    except subprocess.TimeoutExpired:task.kill();task.wait()
            node.destroy_node()
    status=last_status(terminal)
    result=dict(application=mode,returncode=task.returncode,sent=seen,received=status['received'],
          full_reception=seen==status['received'],mapped=status['mapping'],localization=status['tracking'],
          recorded_s=dt,wall_s=played,speed_factor=rate,delay_99_s=stats.quantiles(delay,n=100,method='inclusive')[98],
          max_delay_s=max(delay),save_result=resp,save_s=save_time,app_sha256=digest(exe))
    if mode=='loc':result.update(validate_track(track))
    else:
        result.update(files=len(fingerprint(folder)),pcd_size=(folder/'global.pcd').stat().st_size)
        with (folder/'places.bin').open('rb')as f:
            magic,version,endian,n=struct.unpack('<8s3I',f.read(20))
            assert magic==b'LLMPLACE'and n>0
            result['keyframes']=n
    (cwd/'measure.json').write_text(json.dumps(result,indent=2,allow_nan=False))
    print(mode,'exit',task.returncode,status,flush=True)
    if task.returncode:raise RuntimeError('Unexpected application exit')
    return result
def report(folder,table):
    log,=[p for p in (folder/'run').glob('*/details.*')if p.is_file()]
    worker=[];overflow=[];bad=0;zero=0;updates=0;loop=0;summary=[];late=0;end=0.;delayed=[]
    windows={}
    def seconds(line):
        p=re.match(r'^[IWEF]\d+ (\d+):(\d+):([0-9.]+)\s+\d+ [^]]+\] (.*)',line)
        if not p:return None,''
        h,m,s,text=p.groups()
        return int(h)*3600+int(m)*60+float(s),text
    start=None;previous=0.;day=0.
    with log.open(encoding='utf8',errors='replace')as f:
        for line in f:
            stamp,msg=seconds(line)
            if stamp is None:continue
            if stamp<previous-43200:day+=86400
            previous=stamp
            if start is None:start=stamp
            clock=max(0.,stamp+day-start)
            row=windows.setdefault(int(clock//10),[0]*6)
            if msg.startswith('[ mapping ]'):
                updates+=1;row[0]+=1
                if re.search(r'effect num : 0\b',msg):zero+=1;row[1]+=1
                if end>0:delayed.append(clock-end)
                end=clock
            m=re.search(r'sensor input queue overflow: dropped (\d+)',msg)
            if m:overflow.append(int(m[1]));row[2]+=int(m[1])
            if msg.startswith('aligning '):loop+=1;row[3]+=1
            if 'get abnormal dt:'in msg:bad+=1;row[4]+=1
            if 'lidar loop back'in msg.lower()or 'out-of-order LiDAR'in msg:late+=1;row[5]+=1
            m=re.search(r'SLAM input: lidar=(\d+), imu=(\d+)',msg)
            if m:worker=list(map(int,m.groups()))
            if re.search(r'multi-view solve|revisit slope applied|structural adjustment: applied|surface correction applied|held out',msg):
                summary.append(msg[:240])
    with (folder/'per10s.csv').open('x')as out:
        print('start_s,corrections,no_matches,queue_evictions,registrations,imu_gaps,stale_sweeps',file=out)
        for k,values in sorted(windows.items()):print(10*k,*values,sep=',',file=out)
    t=table['slam'];rx=t['received'];sent=t['sent']
    maps=folder/'data/capture'
    buf=(maps/'places.bin').read_bytes()
    magic,v,bo,n,_=struct.unpack_from('<8sIIIQ',buf)
    assert magic==b'LLMPLACE'and v==1 and bo==0x01020304 and n>0 and len(buf)==28+4856*n
    xyz=[struct.unpack_from('<3d',buf,28+4856*j) for j in range(n)]
    assert all(math.isfinite(x)for a in xyz for x in a)
    t.update(worker=worker,queued_loss=sum(overflow),queue_events=len(overflow),zero=zero,updates=updates,
        lidar_backsteps=late,imu_gaps=bad,registration_attempts=loop,per10s_sha=digest(folder/'per10s.csv'),
        complete_processing=(sent==rx==worker and not overflow),end_gap_m=math.dist(xyz[0],xyz[-1]),
        path_length_m=sum(math.dist(a,b)for a,b in zip(xyz,xyz[1:])),height_span_m=max(p[2]for p in xyz)-min(p[2]for p in xyz),
        signed_height_m=xyz[-1][2]-xyz[0][2],largest_update_interval_s=max(delayed,default=None),
        shift_review=summary,places_sha=digest(maps/'places.bin'),pcd_sha=digest(maps/'global.pcd'))
    (folder/'map-hashes.json').write_text(json.dumps(fingerprint(maps),indent=1))
    with (folder/'points.xyz').open('xb')as out:
        subprocess.run([converter,str(maps/'global.pcd')],stdout=out,check=True)
    assert (folder/'points.xyz').stat().st_size%12==0
    t['output_xyz_sha256']=digest(folder/'points.xyz')
    print('worker',worker,'full',t['complete_processing'],'zero',zero,'evicted',sum(overflow),'gap',round(t['end_gap_m'],4),flush=True)
def main():
    global publish_names,application_cpus
    isolated()
    import rclpy
    parser=argparse.ArgumentParser(description="Validate a paced M20 replay in an isolated loopback network namespace.")
    for flag in ("manifest","bags","preset","bin","library","out","points"):
        parser.add_argument("--"+flag,type=P,required=True)
    parser.add_argument("--release",required=True)
    parser.add_argument("--tag",required=True)
    parser.add_argument("--scene",choices=("library","office","field","drop2","drop6"),required=True)
    parser.add_argument("--cpus",required=True)
    parser.add_argument("--player",type=int,required=True)
    parser.add_argument("--skip",type=int,choices=(0,2),default=2)
    parser.add_argument("--mode",choices=("slam","loc","both"),default="both")
    args=parser.parse_args()
    release,label,bag,stride,application_cpus,kind=args.release,args.tag,args.scene,args.skip,args.cpus,args.mode
    global converter
    converter=str(args.points.resolve())
    assert __debug__ and P(converter).is_file()
    profile=P(os.environ['FASTRTPS_DEFAULT_PROFILES_FILE'])
    assert digest(profile)=='55221550507086a0b21b07686439944634ff0f54410c6f45034b0b22718a1100'
    assert re.fullmatch(r'[a-zA-Z0-9]{1,18}',release) and label.isalnum()
    assert re.fullmatch('[0-9]+(,[0-9]+)*',application_cpus)
    assert kind in ('slam','both','loc')and stride in (0,2)and bag in ('field','library','office','drop2','drop6')
    assert os.environ['ROS_DOMAIN_ID']=='87' and os.environ['RMW_IMPLEMENTATION']=='rmw_fastrtps_cpp'
    player_id=args.player;assert player_id in os.sched_getaffinity(0) and str(player_id)not in application_cpus.split(',')
    assert all(int(q)in os.sched_getaffinity(0)for q in application_cpus.split(','))
    os.sched_setaffinity(0,{player_id})
    out=args.out.resolve()/label
    if kind!='loc':out.mkdir()
    else:assert (out/'slam/measure.json').is_file()and not(out/'loc').exists()
    source=args.bags.resolve()/bag
    data=json.loads(args.manifest.read_bytes())[bag]
    raw=source/data['input']
    assert raw.stat().st_size==data['bytes']and digest(raw)==data['sha256']
    cfg=args.preset.resolve()
    settings=cfg.read_text()
    for name in ['pub_tf','with_ui','with_2dui','with_g2p5']:
        settings,num=re.subn('^  '+name+r':\s*(true|false)\b','  '+name+': false',settings,flags=re.M)
        assert num==1
    settings,num=re.subn(r'^  skip_lidar_num:\s*\d+\b','  skip_lidar_num: '+str(stride),settings,flags=re.M);assert num==1
    prefix='/field_replay_31_'+label
    publish_names=(prefix+'/points',prefix+'/imu')
    settings=settings.replace('/LIDAR/POINTS',publish_names[0]).replace('/IMU',publish_names[1]).replace('/livox/lidar',prefix+'/unused')
    assert 'sensor_qos: best_effort' in settings and all(n in settings for n in publish_names)
    params=out/'settings.yaml'
    if kind!='loc':params.write_text(settings)
    assert params.read_text()==settings
    exe_dir=args.bin.resolve();lib=args.library.resolve()
    for exe in ['run_slam_online','run_loc_online']:
        dep=subprocess.check_output(['ldd',str(exe_dir/exe)],text=True)
        assert 'not found'not in dep and 'liblightning.libs.so => '+str(lib)+' 'in dep
    expected=[data['counts'][k]for k in ('/LIDAR/POINTS','/IMU')]
    print('ROS2',label,release,bag,stride,application_cpus,'qos=best_effort',expected,flush=True)
    result=dict(bag=bag,release=release,tag=label,cores=application_cpus,source=data['sha256'],config=digest(params),library=digest(lib),
                stride=stride,profile='loopback and private SHM, reliable publisher and vendor best_effort subscriber',player_cpu=player_id,recording_read_ahead_mib=160)
    rclpy.init(args=[])
    try:
        if kind!='loc':
            result['slam']=run('slam',exe_dir/'run_slam_online',params,raw,out,expected,1.)
            report(out/'slam',result)
            (out/'online-map.json').write_text(json.dumps(result,indent=2,allow_nan=False))
        if kind!='slam':
            recorded=json.loads((out/'online-map.json').read_bytes())
            assert result['library']==recorded['library']and result['config']==recorded['config']and result['source']==recorded['source']
            result=recorded
            before=fingerprint(out/'slam/data/capture')
            assert before==json.loads((out/'slam/map-hashes.json').read_bytes())
            result['loc']=run('loc',exe_dir/'run_loc_online',params,raw,out,expected,1.)
            result['unchanged']=before==fingerprint(out/'slam/data/capture')
            assert result['unchanged']
            (out/'online-loc.json').write_text(json.dumps(result,indent=2,allow_nan=False))
    finally:rclpy.shutdown()
    assert raw.stat().st_size==data['bytes'] and digest(raw)==data['sha256']
    print('complete',label,kind,flush=True)
if __name__=='__main__':
    if not __debug__:raise SystemExit("Checks must remain enabled")
    assert __debug__
    main()
