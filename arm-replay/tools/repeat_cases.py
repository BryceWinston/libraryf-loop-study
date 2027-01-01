"""Feed the clean and time-filtered M20 recordings into the same library.
Run in a scratch directory with the desired ROS 2 install space already sourced.
The extra evaluator reads the public DB3 directly. It does not publish to ROS.
"""
import argparse,json,os,sys,subprocess as sp,hashlib,re,sqlite3,shutil
from pathlib import Path as P
from score_windows import measure
kit=P(__file__).resolve().parent
def digest(p):
    h=hashlib.sha256()
    with p.open('rb')as stream:
        for b in iter(lambda:stream.read(4<<20),b''):h.update(b)
    return h.hexdigest()
def validate(src,scene):
    info=json.loads((kit.parent/'inputs.json').read_bytes())[scene]
    if src.stat().st_size!=info['bytes']or digest(src)!=info['sha256']:raise ValueError('Unrecognized DB3')
    db=sqlite3.connect(src.resolve().as_uri()+'?mode=ro&immutable=1',uri=True)
    try:
        db.execute('pragma query_only=on');db.execute('pragma trusted_schema=off')
        channels=['/LIDAR/POINTS','/IMU']
        ids={k:channels.index(v)for k,v in db.execute('SELECT id,name FROM topics')if v in channels}
        stamps=[(ids[k],t)for k,t in db.execute('SELECT topic_id,timestamp FROM messages ORDER BY timestamp,id')if k in ids]
        for k,n in enumerate(channels):
            if sum(a==k for a,t in stamps)!=info['counts'][n]:raise ValueError('Topic count')
        return [(k,(t-stamps[0][1])*1.e-9)for k,t in stamps]
    finally:
        db.close()
def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('scene',choices=['field','office'])
    parser.add_argument('db3',type=P)
    parser.add_argument('prefix',type=P,help='Installed lightning/lib directory')
    parser.add_argument('preset',type=P)
    parser.add_argument('out',type=P)
    parser.add_argument('cases',nargs='*',help='Selected schedule names. The default is all.')
    a=parser.parse_args()
    stages=json.loads((kit/'scenarios.json').read_bytes())[a.scene]
    if not set(a.cases)<=set(stages):raise ValueError('Unknown case')
    if a.out.exists():raise ValueError('Use an empty, new output path')
    out=a.out.resolve()
    db=a.db3.resolve()
    prefix=a.prefix.resolve()
    exe=prefix/'lightning/window_replay';lib=prefix/'liblightning.libs.so'
    if not exe.is_file()or not lib.is_file():raise ValueError('Build and install the evaluation executable')
    env=dict(os.environ,OMP_NUM_THREADS='1',OMP_THREAD_LIMIT='1',OPENBLAS_NUM_THREADS='1')
    env.pop('LIGHTNING_WRITE_AUDIT',None)
    env['LD_LIBRARY_PATH']=str(prefix)+':'+env.get('LD_LIBRARY_PATH','')
    dependencies=sp.check_output(['ldd',str(exe)],text=True,env=env)
    if 'not found'in dependencies or 'liblightning.libs.so => '+str(lib)+' ' not in dependencies:
        raise ValueError('Missing or incorrect runtime')
    cfg=a.preset.read_text(encoding='utf8')
    for name in ['with_ui','with_2dui','with_g2p5','pub_tf']:
        cfg,n=re.subn('^  '+name+r':\s*(true|false)\b','  '+name+': false',cfg,flags=re.M)
        if n!=1:raise ValueError('Preset: '+name)
    cfg,n=re.subn(r'^  skip_lidar_num:\s*\d+\b','  skip_lidar_num: 2',cfg,flags=re.M)
    if n!=1:raise ValueError('Unexpected stride')
    times=validate(db,a.scene)
    out.mkdir(parents=True)
    source=out/'run.yaml'
    with source.open('x',encoding='utf8',newline='\n')as s:s.write(cfg)
    rows={}
    for case,events in stages.items():
        if case!='Clean'and a.cases and case not in a.cases:continue
        if not case.isalnum():raise ValueError('Name')
        dest=out/case;dest.mkdir()
        cuts=dest/'schedule.txt'
        with cuts.open('x')as s:
            for c,t0,t1 in events:
                if not (c in [0,1]and 0<=t0<t1<7200):raise ValueError('Event')
                print(c,t0,t1,file=s)
        removed=[0,0]
        for k,t in times:
            if any(k==c and lo<=t<hi for c,lo,hi in events):removed[k]+=1
        cmd=[str(exe),'--config='+str(source),'--input_bag='+str(db),'--map_path='+str(dest/'maps'),
             '--windows='+str(cuts),'--console=verbose','--log_dir='+str(dest/'details')]
        with (dest/'slam.log').open('xb')as f:
            sp.run(cmd,env=env,cwd=dest,check=True,stdin=sp.DEVNULL,stdout=f,stderr=sp.STDOUT)
        record=measure(out/'Clean',dest)
        if record['omitted']!=removed:raise ValueError('Different input filter')
        record.update(points_sha256=digest(dest/'maps/global.pcd'),library_sha256=digest(lib),preset_sha256=digest(source))
        rows[case]=record
        print(case,record['seen'],'P90',round(record['all']['p90'],4),'last',round(record['matched_end'],4),'start-end',round(record['start_to_end'],4),flush=True)
    with (out/'summary.json').open('x')as f:json.dump(rows,f,indent=1,allow_nan=False)
if __name__=='__main__':main()
