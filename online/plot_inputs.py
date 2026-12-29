"""Collect the original XYZ and bend observations for local technical plots.
The local output is data, not part of the public evidence package.
"""
from pathlib import Path as P
import numpy as np
import struct,os,sys,json,subprocess
def collect(kit,extractor,session,out):
    kit,extractor,session,out=(P(p).resolve() for p in (kit,extractor,session,out))
    sys.path.insert(0,str(kit/'tools'))
    import visit_metrics as vm
    from views_read import Views,digest,matrix
    out.mkdir(exist_ok=False,parents=True)
    cfgp=kit/'library-compare.json';cfg=json.loads(cfgp.read_bytes())
    metrics=json.loads((session/'slam/measure.json').read_bytes())
    assert metrics['full_reception'] and metrics['save_result']==0 and metrics['received']==[11098,213167]
    result=json.loads((session/'outline.json').read_bytes())
    assert digest(cfgp)==result['config_sha256']
    path=session/'slam/data/capture'
    pcd=path/'global.pcd';poses=(path/'places.bin').read_bytes()
    assert digest(pcd)==result['global_sha256']
    with (out/'points.xyz').open('xb')as w:
        subprocess.run([str(extractor),str(pcd)],stdout=w,check=True)
    assert digest(out/'points.xyz')==result['points_sha256']
    class Series(Views):
        def __init__(self):
            self.src=path/'views.xyzbin';self.records=[]
            with self.src.open('rb') as f:
                assert f.read(8)==b'LIOVIEW1'
                count,=struct.unpack('<I',f.read(4))
                assert count==metrics['keyframes'] and 4856*count+28==len(poses)
                for i in range(count):
                    index,N,t,*p=struct.unpack('<II8d',f.read(72))
                    assert index==i and 0<N<=10000000
                    assert tuple(p)==struct.unpack_from('<7d',poses,28+4856*i)
                    self.records.append((t,np.array(p[:3]),matrix(p[3:]),N,f.tell()))
                    f.seek(12*N,1)
                assert f.tell()==self.src.stat().st_size
            self.t=np.asarray([r[0]for r in self.records])
            self.pos=np.asarray([r[1]for r in self.records])
            assert np.all(np.diff(self.t)>0)
    track=Series()
    os.chdir(kit)
    stamp=vm.base_stamp(cfg['bag'])
    viewdata={'source_sha256':digest(track.src),'label':session.name,'events':[]}
    for i,w in enumerate(cfg['windows_s']):
        xyz,idx,seen,used=vm.extract(track,w,cfg['roi_xy'],*cfg['range'],stamp,cfg['sensor_delta_z_m'])
        target=out/f'pass{i}.npz'
        with target.open('xb')as f:np.savez_compressed(f,points=xyz,keyframe=idx)
        viewdata['events'].append(dict(count=len(idx),possible=seen,used=used,hash=digest(target)))
    for name,item in [('passes',viewdata),('outline',result)]:
        with (out/(name+'.json')).open('x')as f:json.dump(item,f,indent=2,allow_nan=False)
    print(session.name,result['points'],[q['count']for q in viewdata['events']])
if __name__=='__main__':collect(*sys.argv[1:])
