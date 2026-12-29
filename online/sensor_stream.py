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
    conn=sqlite3.connect(path.as_uri()+'?mode=ro&immutable=1',uri=True)
    conn.execute('pragma query_only=on');conn.execute('pragma cache_size=-32768')
    topics={t:(i,d,r)for i,t,d,r in conn.execute('SELECT id,name,type,serialization_format FROM topics')}
    a,b=topics[topic1],topics[topic2]
    assert a[2]==b[2]=='cdr'
    lidar_type='livox_ros_driver2/msg/CustomMsg'if topic1=='/livox/lidar'else'sensor_msgs/msg/PointCloud2'
    assert a[1]==lidar_type and b[1]=='sensor_msgs/msg/Imu'
    with path.open('rb')as raw:
        q=conn.execute('SELECT topic_id,timestamp,data FROM messages WHERE topic_id IN (?,?) ORDER BY timestamp,id',(a[0],b[0]))
        for index,(topic,t,payload) in enumerate(q):
            if index%750==0 and hasattr(os,'posix_fadvise'):
                os.posix_fadvise(raw.fileno(),0,0,os.POSIX_FADV_DONTNEED)
            yield 0 if topic==a[0]else 1,t,payload
        if hasattr(os,'posix_fadvise'):os.posix_fadvise(raw.fileno(),0,0,os.POSIX_FADV_DONTNEED)
    conn.close()
def run(mode,exe,params,bag,out,expect,rate,names):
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
    lidar_class=PointCloud2
    if names[0]=='/livox/lidar':
        from livox_ros_driver2.msg import CustomMsg
        lidar_class=CustomMsg
    seen=[0,0];delay=[];resp=None;save_time=None
    for name in names:
        if node.count_publishers(name)>0:raise RuntimeError('An input publisher already exists in the test namespace')
    streams=[node.create_publisher(kind,key,QoSProfile(history=HistoryPolicy.KEEP_LAST,depth=depth,
                reliability=ReliabilityPolicy.RELIABLE))
            for key,kind,depth in zip(names,(lidar_class,Imu),(16,1000))]
    receiver=node.create_client(SaveMap,'/lightning/save_map')if mode=='slam'else None
    with terminal.open('xb')as file:
        task=subprocess.Popen(cmd,stdout=file,stderr=subprocess.STDOUT,cwd=cwd)
        try:
            deadline=time.monotonic()+42.
            while True:
                if task.poll()is not None:raise RuntimeError('Application stopped before discovery: '+str(task.returncode))
                if time.monotonic()>deadline:raise TimeoutError('ROS endpoint discovery failed')
                if all(s.get_subscription_count()==1 for s in streams)and (not receiver or receiver.service_is_ready()):break
                rclpy.spin_once(node,timeout_sec=.07)
            print(mode,'ready',round(time.monotonic(),3),flush=True)
            first=None;start=0.;dt=0.
            for channel,stamp,data in input_stream(bag,*names):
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
            deadline=time.monotonic()+48.;mark=None;stable=None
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
                rclpy.spin_until_future_complete(node,future,timeout_sec=210.)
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
def main():
    isolated()
    import rclpy
    parser=argparse.ArgumentParser()
    for tag in ('kit','inputs','out','bin','library'):parser.add_argument('--'+tag,required=True,type=P)
    parser.add_argument('--bag',choices=('library','office','building1','building2','building3','grass2'),required=True)
    parser.add_argument('--variant',choices=('candidate','reference'),required=True)
    parser.add_argument('--rate',type=float,default=1.)
    args=parser.parse_args()
    assert .2<=args.rate<=2.
    out=args.out.resolve();out.mkdir()
    kit=args.kit.resolve()
    item=json.loads((kit/'inputs.json').read_bytes())[args.bag]
    source=args.inputs.resolve()/args.bag/item['input']
    assert source.stat().st_size==item['bytes'] and digest(source)==item['sha256']
    params=kit/'config'/('m20-default.yaml'if args.variant=='reference'else'm20-optimized.yaml')
    names=('/LIDAR/POINTS','/IMU')
    if args.bag not in ('library','office'):
        params=kit/'config'/'mid360.yaml'
        names=('/livox/lidar','/livox/imu')
    expected=[item['counts'][key]for key in names]
    library=args.library.resolve()
    for name in ('run_slam_online','run_loc_online'):
        exe=args.bin.resolve()/name
        deps=subprocess.check_output(['ldd',str(exe)],text=True)
        assert 'not found'not in deps and 'liblightning.libs.so => '+str(library)+' 'in deps
    result=dict(bag=args.bag,variant=args.variant,bag_sha256=item['sha256'],cfg=digest(params),lib=digest(library))
    rclpy.init()
    try:
        for mode in ('slam','loc'):
            result[mode]=run(mode,args.bin.resolve()/('run_'+mode+'_online'),params,source,out,expected,args.rate,names)
            maps=fingerprint(out/'slam'/'data'/'capture')
            if mode=='slam':before=maps
            else:result['unchanged']=before==maps
    finally:rclpy.shutdown()
    (out/'online.json').write_text(json.dumps(result,indent=2,allow_nan=False))
    assert source.stat().st_size==item['bytes']and digest(source)==item['sha256']
    print('completed',args.bag,args.variant,'unchanged',result['unchanged'])
if __name__=='__main__':
    if not __debug__:raise RuntimeError('Leave assertions enabled')
    main()
