"""Read-only geometry checks for live ROS replay. Requires the optional
post-save audit export. Neither map is aligned to the other in this script.
"""
from pathlib import Path as P
import sys,os,struct,json,re,hashlib
import numpy as np
CONFIG='799caa80ff5d550e288e07a2591ad9878412268174b3eaf0c5e35956f0fd58de'
def main(kit,report,*sources):
    kit=P(kit).resolve()
    sys.path.insert(0,str(kit/'tools'))
    import visit_metrics as vm
    from views_read import Views,digest,matrix
    class LiveViews(Views):
        def __init__(self,root):
            self.path=P(root).resolve()
            recorded=json.loads((self.path/'online.json').read_text())
            m=recorded['slam']
            assert m['received']==m['sent']==[11098,213167]
            assert m['returncode']==0 and m['full_reception'] and m['save_result']==0
            assert recorded['unchanged'] and recorded['loc']['full_reception']
            assert m['speed_factor']==1 and recorded['bag']=='library'
            out=self.path/'slam/data/capture'
            self.src=out/'views.xyzbin'
            parsed=(out/'places.bin').read_bytes()
            count=m['keyframes']
            assert struct.unpack_from('<I',parsed,16)[0]==count and len(parsed)==28+4856*count
            details=list((self.path/'slam/run').glob('*/details.*'))
            assert len(details)==1
            stamps=[float(x)for x in re.findall(r'LIO: create kf \d+.*?, time: ([0-9.]+)',details[0].read_text())]
            self.data={'bag':recorded['bag'],'bag_sha256':recorded['bag_sha256'],
                       'all_sensor_messages':m['full_reception'],'views_sha256':digest(self.src)}
            assert len(stamps)==count
            self.records=[]
            with self.src.open('rb')as f:
                assert f.read(8)==b'LIOVIEW1'and struct.unpack('<I',f.read(4))[0]==count
                for i in range(count):
                    a,n,t,*pose=struct.unpack('<II8d',f.read(72))
                    assert i==a and 0<n<=10000000 and abs(t-stamps[i])<.002
                    # Verify all seven pose components against the finished
                    # index used by the localization application.
                    assert list(struct.unpack_from('<7d',parsed,28+i*4856))==pose
                    self.records.append((t,np.asarray(pose[:3]),matrix(pose[3:]),n,f.tell()))
                    f.seek(12*n,1)
                assert f.tell()==self.src.stat().st_size
            self.t=np.array([r[0]for r in self.records]);assert np.all(np.diff(self.t)>0)
            self.pos=np.array([r[1]for r in self.records])
    config=kit/'library-compare.json'
    assert digest(config)==CONFIG and len(sources)>=2
    paths={P(s).resolve().name:P(s).resolve() for s in sources}
    assert len(paths)==len(sources)
    def source(where):
        name=P(where).name
        path=paths[name]
        if (path/'online.json').exists():return LiveViews(path)
        return Views(path)
    vm.Views=source
    target=P(report).resolve()
    os.chdir(kit)
    result=vm.compare(config,tuple(paths))
    with target.open('x')as w:json.dump(result,w,indent=2,allow_nan=False)
    for k,rec in result['results'].items():
        print(k,rec['support_keyframes'],rec['points'])
        for scale,measure in rec['scales'].items():
            q=measure['same_cells']['low_height_abs_m']
            print(scale,q['count'],round(q.get('p90',-1),5),measure['reportable'])
if __name__=='__main__':main(*sys.argv[1:])
