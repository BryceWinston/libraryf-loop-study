"""Derive compact, shareable checks from the full replay outputs.
Run in the assembled kit, keeping raw sensor arrays outside the repository.
"""
import sys,csv,json,math,statistics as st
from pathlib import Path
def read(p):
    return json.loads(p.read_bytes())
def slope_test(file,out):
    with file.open(encoding='utf8',newline='')as f:
        rows=[{k:float(v)for k,v in r.items()}for r in csv.DictReader(f)]
    assert rows and len(rows)%16==0
    assert [int(q['id'])for q in rows]==list(range(len(rows)))
    assert all(q['kind']==q['id']%16 and q['used'] in (0,1)and all(math.isfinite(v)for v in q.values())for q in rows)
    with out.open('x',encoding='utf8',newline='')as f:
        w=csv.writer(f,lineterminator='\n')
        cols=['absolute_before','absolute_after','pair_before','pair_after','tilt0','tilt1',
           'cloud0','cloud1','pair_cloud0','pair_cloud1']
        w.writerow(['kind','cases','accepted','increased_cloud_error']+cols)
        for group in range(16):
            part=[r for r in rows if r['kind']==group]
            averages=[st.mean(q[k]for q in part)for k in cols]
            w.writerow([group,len(part),int(sum(r['used']for r in part)),sum(r['cloud1']>r['cloud0']+.0001 for r in part)]+[format(r,'.9g')for r in averages])
    print('Synthetic cases',len(rows),'accepted',int(sum(r['used']for r in rows)))
def replay(base,inputs,out):
    rows=[]
    with out.open('x',encoding='utf8',newline='')as f:
        w=csv.writer(f,lineterminator='\n')
        fields=['label','bag','keyframes','points','path_length_m','height_span_m','elapsed_wall_s','diagnostic_lines']
        loc_fields=['attempted','valid','coverage','max_gap_s','negative_deltas','median_confidence','unchanged_map','tracking_gate']
        w.writerow(fields+loc_fields)
        for path in sorted((base/'measured').glob('*/measured.json')):
            meta=read(path);loc=read(path.parent/'locReplay.json')
            assert path.parent.name==meta['label']
            item=inputs[meta['bag']]
            assert meta['bag_sha256']==item['sha256'] and meta['expected']==item['counts']
            assert meta['all_sensor_messages']and meta['returncode']==0
            assert loc['returncode']==0 and loc['valid']==loc['finite_unit_poses']
            assert loc.get('full_input') and loc['unchanged_map']
            assert loc['attempted']>0 and 0<loc['valid']<=loc['attempted']
            assert math.isclose(loc['coverage'],loc['valid']/loc['attempted'])
            assert all(math.isfinite(v)for v in (meta['path_length_m'],meta['height_span_m'],loc['max_gap_s']))
            w.writerow([meta[k]for k in fields]+[loc[k]for k in loc_fields])
            rows.append((meta['label'],loc['tracking_gate']))
    for label,success in rows:print(label,'valid'if success else 'needs inspection')
if __name__=='__main__':
    if not __debug__:raise RuntimeError('Use plain Python with assertions')
    which,source,dest=sys.argv[1:]
    if which=='surface':slope_test(Path(source),Path(dest))
    elif which=='replay':replay(Path(source),read(Path(__file__).resolve().parents[1]/'inputs.json'),Path(dest))
    else:raise ValueError(which)
