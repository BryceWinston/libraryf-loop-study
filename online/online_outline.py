"""Repeat the existing fixed-scale building fit on the actual saved online PCD."""
from pathlib import Path as P
import sys,json,hashlib,subprocess
def main(kit,session,extractor):
    sys.path.insert(0,str(kit/'tools'))
    from footprint import region
    from views_read import digest
    import numpy as np
    cfg=kit/'library-compare.json'
    assert digest(cfg)=='799caa80ff5d550e288e07a2591ad9878412268174b3eaf0c5e35956f0fd58de'
    params=json.loads(cfg.read_bytes())['building']
    metrics=json.loads((session/'slam/measure.json').read_bytes())
    assert metrics['full_reception']and metrics['received']==[11098,213167]and metrics['save_result']==0
    pcd=session/'slam/data/capture/global.pcd'
    raw=subprocess.check_output([str(extractor.resolve()),str(pcd)])
    q=np.frombuffer(raw,dtype='<f4').reshape(-1,3)
    assert np.isfinite(q).all()and len(q)>100000
    results=[region(q,params,b)for b in params['height_bands_m']]
    fields=dict(label=session.name,points=len(q),global_sha256=digest(pcd),
                 points_sha256=hashlib.sha256(raw).hexdigest(),config_sha256=digest(cfg),bands=results)
    with (session/'outline.json').open('x')as out:json.dump(fields,out,indent=2,allow_nan=False)
    print(session.name,len(q),fields['points_sha256'])
    for r in results:
        print(r['z_m'],r['valid'],*[round(r.get(z,-1),5)for z in ('largest_angle_error','length_ratio','p90_mean')])
if __name__=='__main__':main(*map(P,sys.argv[1:]))
