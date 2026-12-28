"""Regenerate both geometry scores and fixed-view figures from the audit artifacts."""
import os, sys, re, json, shutil,csv
from pathlib import Path
os.environ['OPENBLAS_NUM_THREADS']='1'
os.environ['OMP_NUM_THREADS']='1'
from views_read import digest
import footprint,visit_metrics
HERE=Path(__file__).resolve().parent
ROOT=HERE.parent
def main(path):
    if not __debug__:raise RuntimeError('Validation requires assertions')
    path=Path(path).resolve()
    if not (path/'measured').is_dir():raise ValueError('Missing measured/ directory')
    os.chdir(path)
    cfg=ROOT/'library-compare.json'
    assert digest(cfg)=='799caa80ff5d550e288e07a2591ad9878412268174b3eaf0c5e35956f0fd58de'
    input_meta=ROOT/'public-metadata.yaml'
    local=path/'public-metadata.yaml'
    source_stamp=r'nanoseconds_since_epoch:\s*(\d+)'
    if local.exists():
        assert re.search(source_stamp,local.read_text())[1]==re.search(source_stamp,input_meta.read_text())[1]
    else:shutil.copyfile(input_meta,local)
    dest=path/'report'
    dest.mkdir(exist_ok=False)
    labels=['LibraryAX','LibraryKX']
    for name in labels:
        root=path/'measured'/name
        meta=json.loads((root/'measured.json').read_text())
        conf=ROOT/'config'/('m20-default.yaml' if name=='LibraryAX'else'm20-optimized.yaml')
        assert digest(root/'run.yaml')==meta['cfg_sha256']==digest(conf)
        assert meta['bag_sha256']==json.loads((ROOT/'inputs.json').read_text())['library']['sha256']
        assert meta['all_sensor_messages']and meta['input_seen']=={'/IMU':213167,'/LIDAR/POINTS':11098}
        r=footprint.analyze(cfg,name);footprint.show(r)
        assert all(s['valid']for s in r['bands'])
        file='outline-'+name+'.json'
        (dest/file).write_text(json.dumps(r,indent=2,allow_nan=False))
        tmp=path/file
        if not tmp.exists():shutil.copyfile(dest/file,tmp)
        else:assert json.loads(tmp.read_text())==r
    report=visit_metrics.compare(cfg,labels)
    out=dest/'revisits.json'
    out.write_text(json.dumps(report,indent=2,allow_nan=False))
    for k in labels:
        for size,row in report['results'][k]['scales'].items():
            z=row['same_cells']['low_height_abs_m']
            print(k,size,'shared',z['count'],'P90',round(z.get('p90',-1),5),'eligible',row['reportable'])
            assert row['reportable']
    import evidence_panels
    evidence_panels.setup(cfg,out,labels,dest,144)
if __name__=='__main__':main(sys.argv[1])
