"""Summarize aggregate online replay results without raw sensor information."""
from pathlib import Path as P
import argparse,hashlib,json,struct,math,csv,re
def sha(path):
    h=hashlib.sha256()
    with P(path).open('rb')as stream:
        for buf in iter(lambda:stream.read(1<<20),b''):h.update(buf)
    return h.hexdigest()
def metrics(kit,where):
    record=json.loads((where/'online.json').read_bytes())
    assert re.fullmatch('[a-zA-Z0-9_-]+',where.name)
    data=json.loads((kit/'inputs.json').read_bytes())[record['bag']]
    assert record['bag_sha256']==data['sha256']
    sensors=('/LIDAR/POINTS','/IMU')if record['bag'] in ('library','office')else('/livox/lidar','/livox/imu')
    expected=[data['counts'][key]for key in sensors]
    slam=record['slam'];loc=record['loc']
    for k,s in [('slam',slam),('loc',loc)]:
        assert s==json.loads((where/k/'measure.json').read_bytes())
        assert s['application']==k and s['returncode']==0
        assert s['sent']==expected and s['full_reception']==(s['received']==expected)
        for field in ('wall_s','recorded_s','delay_99_s','max_delay_s','speed_factor'):
            assert math.isfinite(s[field])and s[field]>=0
    assert slam['save_result']==0 and record['unchanged']
    folder=where/'slam'/'data'/'capture';pcd=folder/'global.pcd'
    assert pcd.stat().st_size==slam['pcd_size']
    index=folder/'places.bin'
    with index.open('rb')as f:
        magic,version,endian,count=struct.unpack('<8s3I',f.read(20))
    assert magic==b'LLMPLACE'and count==slam['keyframes']
    attempt,valid,total=loc['localization']
    assert 0<valid<=total and attempt>=valid and loc['poses']>0
    row=dict(tag=where.name,scene=record['bag'],method=record['variant'],
        rate=slam['speed_factor'],sent_cloud=expected[0],sent_imu=expected[1],
        map_cloud=slam['received'][0],map_imu=slam['received'][1],
        loc_cloud=loc['received'][0],loc_imu=loc['received'][1],
        keyframes=count,loc_updates=attempt,matches=valid,attempts=total,
        poses=loc['poses'],gaps_back=loc['negative'],max_gap_s=round(loc['max_gap'],7),
        recording_s=round(slam['recorded_s'],4),map_send_s=round(slam['wall_s'],4),
        loc_send_s=round(loc['wall_s'],4),save_s=round(slam['save_s'],4),
        delay_p99_ms=round(1000*max(slam['delay_99_s'],loc['delay_99_s']),3),
        delay_max_ms=round(1000*max(slam['max_delay_s'],loc['max_delay_s']),3),
        unchanged=record['unchanged'],config_sha256=record['cfg'],lib_sha256=record['lib'],
        pcd_sha256=sha(pcd),places_sha256=sha(index))
    report=where/'outline.json'
    if report.exists():
        q=json.loads(report.read_bytes())
        assert q['config_sha256']==sha(kit/'library-compare.json')
        assert q['global_sha256']==row['pcd_sha256']
        a=q['bands'][0]
        assert a['z_m']==[2,14]and a['valid']
        row.update(points=q['points'],xyz_sha256=q['points_sha256'],
                 max_angle_deg=round(a['largest_angle_error'],6),
                 side_ratio=round(a['length_ratio'],6),p90_mean_m=round(a['p90_mean'],6))
    else:row.update(points='',xyz_sha256='',max_angle_deg='',side_ratio='',p90_mean_m='')
    return row
def main():
    if not __debug__:raise RuntimeError('Assertions must be enabled')
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('kit',type=P);p.add_argument('output',type=P);p.add_argument('runs',nargs='+',type=P)
    args=p.parse_args()
    data=[metrics(args.kit,t)for t in args.runs]
    assert len({t['tag']for t in data})==len(data)
    with args.output.open('x',newline='',encoding='utf8')as f:
        w=csv.DictWriter(f,list(data[0]),lineterminator='\n')
        w.writeheader();w.writerows(data)
    for r in data:
        print(r['tag'],str(r['matches'])+'/'+str(r['attempts']),r['keyframes'],r['max_gap_s'],r['max_angle_deg'],r['side_ratio'])
if __name__=='__main__':main()
