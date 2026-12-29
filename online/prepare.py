"""Prepare a private test kit. Does not modify robot or vendor settings."""
from pathlib import Path
import shutil,sys,hashlib,json
HERE=Path(__file__).resolve().parent
ROOT=HERE.parent
def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()
def prepare(dest,reliable=True):
    if not __debug__:raise RuntimeError('Keep assertions enabled')
    dest=dest.resolve()
    if dest.exists():raise FileExistsError('Select a new output directory')
    sys.path.insert(0,str(ROOT/'surface'))
    import assemble
    assemble.prepare(dest)
    shutil.copyfile(HERE/'mapping.patch',dest/'mapping.patch')
    for file in ('sensor_stream.py','online_outline.py','live_visits.py','report_online.py','compare_index.py','plot_inputs.py','plot_comparison.py'):
        shutil.copyfile(HERE/file,dest/'tools'/file)
    if reliable:
        for name in ('m20-default','m20-optimized','mid360'):
            p=dest/'config'/(name+'.yaml')
            data=p.read_bytes()
            flag=b'sensor_qos: best_effort'
            assert data.count(flag)==1
            p.write_bytes(data.replace(flag,b'sensor_qos: reliable'))
    cfg=dest/'library-compare.json'
    assert sha(cfg)=='799caa80ff5d550e288e07a2591ad9878412268174b3eaf0c5e35956f0fd58de'
    files=sorted(p for p in dest.rglob('*')if p.is_file()and p.name!='SHA256SUMS')
    (dest/'SHA256SUMS').write_text(''.join(sha(p)+'  '+p.relative_to(dest).as_posix()+'\n'for p in files),
        encoding='utf8',newline='\n')
    print('Files',len(files),'reliable ROS replay',reliable,'patch',sha(dest/'mapping.patch'))
if __name__=='__main__':
    import argparse
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('out',type=Path)
    p.add_argument('--vendor-qos',action='store_true',help='Keep best effort for both subscribers')
    args=p.parse_args()
    prepare(args.out,not args.vendor_qos)
