"""Make local evaluation input from the untouched outputs of test_bag.py --observe.
All large intermediates stay in the caller's private work directory."""
from pathlib import Path as P
import re,sys,json,hashlib,struct,math,shutil
from test_bag import sha,write,verify
def export(folder,destination):
    d=json.loads((folder/'test.json').read_bytes())
    assert d['audit']and d['slam']['all_inputs']
    src=folder/'maps'
    assert sha(src/'places.bin')==d['places_sha256']and sha(src/'global.pcd')==d['cloud_sha256']
    assert d['params_sha256']==sha(folder/'run.yaml')
    views=src/'views.xyzbin'
    points=folder/'points.xyz'
    assert views.is_file()and points.is_file()and points.stat().st_size%12==0
    poses=verify(src/'places.bin')
    track={}
    with (folder/'slam.log').open(errors='replace')as f:
        for s in f:
            a=re.search(r'(?:LIO: create kf|Snapshot: last aligned scan) (\d+), .*?, lio pose:\s*(.*?), time: ([\d.]+)',s)
            if a:
                index=int(a[1]);assert index not in track
                # The log stream can use zero field padding. A negative value
                # then appears with fill zeros immediately before the minus sign.
                q=[float(re.sub(r'^0+-','-',v))for v in a[2].split()]
                assert len(q)==3 and all(map(math.isfinite,q))
                track[index]=[float(a[3])]+q
    assert set(track)==set(range(len(poses)))
    assert not destination.exists()
    destination.mkdir(parents=True)
    with views.open('rb')as f,(destination/'poses.csv').open('x')as out:
        assert f.read(8)==b'LIOVIEW1'and struct.unpack('<I',f.read(4))[0]==len(poses)
        print('id,time,lio_x,lio_y,lio_z,opt_x,opt_y,opt_z',file=out)
        for i,pose in enumerate(poses):
            k,n,t,*q=struct.unpack('<II8d',f.read(72))
            assert i==k and abs(t-track[i][0])<.002 and math.dist(q[:3],pose[:3])<1.e-8
            print(i,*track[i],*pose[:3],sep=',',file=out)
            f.seek(12*n,1)
        assert f.tell()==views.stat().st_size
    for x in [views,points]:
        # The destination contains only a measurement view. Keep the native files in place.
        (destination/x.name).symlink_to(x.resolve())
    fields=dict(bag=d['scene'],all_sensor_messages=True,bag_sha256=d['input_sha256'],keyframes=len(poses),
                cfg_sha256=d['params_sha256'],views_sha256=sha(views),points_sha256=sha(points),points=points.stat().st_size//12)
    fields['global.pcd']=dict(sha256=d['cloud_sha256'],bytes=(src/'global.pcd').stat().st_size)
    fields['places.bin']=dict(sha256=d['places_sha256'],bytes=(src/'places.bin').stat().st_size)
    write(destination/'measured.json',fields)
    print(destination.name,fields['keyframes'],fields['points'],fields['points_sha256'])
if __name__=='__main__':
    if not __debug__:raise SystemExit('Checks must remain enabled')
    export(P(sys.argv[1]).resolve(),P(sys.argv[2]).resolve())
