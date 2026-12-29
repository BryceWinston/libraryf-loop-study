"""Local aggregate consistency checks. This does not drive ROS or a device."""
from pathlib import Path as P
import sys,json,hashlib,csv,math
D=P(__file__).resolve().parent
R=D.parent
def sha(f):
    return hashlib.sha256(f.read_bytes()).hexdigest()
def load(x):
    return json.loads((D/'evidence'/x).read_bytes())
def check():
    if not __debug__:raise RuntimeError('Keep assertions enabled')
    paths=set()
    for line in (D/'SHA256SUMS').read_text().splitlines():
        digest,raw=line.split('  ',1)
        f=(D/raw).resolve()
        assert f.is_relative_to(D)and f not in paths and f.is_file()
        assert digest==sha(f),raw
        paths.add(f)
    rows=list(csv.DictReader((D/'evidence'/'streams.csv').open(encoding='utf8')))
    data={v['tag']:v for v in rows}
    assert len(data)==len(rows)
    preset=json.loads((R/'inputs.json').read_bytes())
    preset.update(json.loads((R/'surface'/'extra-inputs.json').read_bytes()))
    for r in rows:
        src=preset[r['scene']]['counts']
        assert r['method']in ('reference','candidate')and r['unchanged']=='True'and float(r['rate'])==1.
        a,b=('/LIDAR/POINTS','/IMU')if r['scene']in ('library','office')else('/livox/lidar','/livox/imu')
        assert int(r['sent_cloud'])==src[a] and int(r['sent_imu'])==src[b]
        if r['tag']not in ('onlineOfficeBase19','onlineOffice19B'):
            for key in ('cloud','imu'):
                assert r['map_'+key]==r['loc_'+key]==r['sent_'+key]
            assert r['matches']==r['attempts'] and int(r['matches'])>0
            assert int(r['gaps_back'])==0 and 0<float(r['max_gap_s'])<1.
        for key,val in r.items():
            if key.endswith('_sha256')and val:assert len(val)==64 and int(val,16)>=0
        if r['scene']=='library':
            geom=load(r['tag']+'.json')
            assert geom['global_sha256']==r['pcd_sha256'] and geom['points_sha256']==r['xyz_sha256']
            assert geom['config_sha256']==sha(R/'library-compare.json')
            assert geom['points']==int(r['points']) and geom['bands'][0]['z_m']==[2,14]
            for src,key in [('largest_angle_error','max_angle_deg'),('length_ratio','side_ratio'),('p90_mean','p90_mean_m')]:
                assert abs(geom['bands'][0][src]-float(r[key]))<.000001
    for item in ('predictOfficeA.json','verifyOrderedA.json','secondOrderedB.json'):
        comp=load(item)
        assert comp['places_identical'] and comp['map_identical'] and comp['equal_features']
        assert comp['pose_components_different']==0 and comp['shift_m']['maximum']==0
    candidate=data['orderedMainA']
    copies=load('matchOrderedA.json')
    second=data['orderedPlainB']
    assert all(second[k]==candidate[k]for k in ('pcd_sha256','places_sha256','xyz_sha256','config_sha256'))
    assert second['lib_sha256']!=candidate['lib_sha256']
    mid=load('mid360.json')
    assert set(mid)=={'building2','building3','grass2','building1'}
    shapes=load('shapes.json')
    assert set(shapes)==set(mid)
    for scene,row in mid.items():
        assert row['bag']==scene and row['input_sha256']==preset[scene]['sha256']
        scene_rows=[r for r in rows if r['scene']==scene]
        assert sorted(r['method']for r in scene_rows)==['candidate','reference']
        for r in scene_rows:
            test=row[r['method']]
            assert row['online_config']==r['config_sha256']
            assert test['online']['global.pcd']==r['pcd_sha256']
            assert test['online']['places.bin']==r['places_sha256']
            for filename,term in [('global.pcd','map_identical'),('places.bin','places_identical')]:
                assert (test['online'][filename]==test['offline'][filename])==test['comparison'][term]
            assert test['comparison']['records']==int(r['keyframes'])==row['between_online']['records']
            assert test['comparison']['equal_features'] and row['between_online']['equal_features']
        shape=shapes[scene]
        assert shape['records']==row['between_online']['records']
        assert all(shape[v+'_index_sha256']==row[v]['online']['places.bin']for v in ('candidate','reference'))
        for k in ('median','p95','maximum'):
            assert abs(shape['raw_m'][k]-row['between_online']['shift_m'][k])<1.e-8
        assert all(q>0 for q in shape['path_length_m'])
        for category in ('each_in_first_frame_m','rigid_least_squares_m'):
            q=shape[category]
            assert 0<=q['median']<=q['p95']<=q['maximum'] and math.isfinite(q['maximum'])
        matched=row['candidate']['comparison']
        assert matched['map_identical'] and matched['places_identical'] and matched['pose_components_different']==0
    assert {r['tag']for r in rows if r['scene']=='library'}=={
        'onlineMainReference19','onlineMain19','onlineMain20','orderedReferenceA','orderedMainA','orderedPlainB'}
    assert sum(int(r['matches'])for r in rows if r['method']=='candidate' and r['scene']in ('building2','building3','grass2'))==2130
    for role in ('reference','candidate'):
        six=[r for r in rows if r['method']==role and
             (r['tag'].startswith(('trialOffice','live')) or r['tag']in ('orderedReferenceA','orderedMainA'))]
        assert len(six)==len({r['scene']for r in six})==6
        for k,expected in [('sent_cloud',25100),('sent_imu',492458),('matches',11944),('attempts',11944),('poses',11944)]:
            assert sum(int(r[k])for r in six)==expected
        assert max(float(r['max_gap_s'])for r in six)<.4084
    for k in ('pcd_sha256','places_sha256'):
        assert data['trialOfficeStable'][k]==data['onlineStrict21'][k]
    for key,row in copies.items():
        assert row['online']==row['offline'] and row['identical']
    assert candidate['pcd_sha256']==copies['global.pcd']['online']
    assert candidate['places_sha256']==copies['places.bin']['online']
    report=load('visits.json')
    assert report['config_sha256']==sha(R/'library-compare.json')
    assert report['input_sha256']==preset['library']['sha256']
    assert report['results']['orderedMainA']['views_sha256']==copies['views.xyzbin']['online']
    print('Data rows',len(rows),'verified files',len(paths))
    for name,line in report['results'].items():
        print(name,'maximum angle',data[name]['max_angle_deg'],'side ratio',data[name]['side_ratio'])
        for s,a in line['scales'].items():
            stat=a['same_cells']['low_height_abs_m']
            assert a['reportable'] and math.isfinite(stat['p90'])
            print('grid',s,'cells',stat['count'],'P90 m',round(stat['p90'],6))
if __name__=='__main__':check()
