"""Compare matching Mid360 keyframes across versions and replay methods.
Use this file next to compare_index.py. No raw poses are written to the report.
"""
from pathlib import Path
import argparse, json, hashlib
from compare_index import compare
def sha(path):
    with path.open('rb')as f:
        h=hashlib.sha256()
        for block in iter(lambda:f.read(1<<20),b''):h.update(block)
        return h.hexdigest()
def evaluate(o1,o2,a1,a2):
    tags=('reference','candidate')
    online=[json.loads((p/'online.json').read_bytes())for p in (o1,o2)]
    offline=[json.loads((p/'measured.json').read_bytes())for p in (a1,a2)]
    key=online[0]['bag']
    assert key in ('building3','building2','grass2','building1')
    assert all(r['bag']==key and r['bag_sha256']==online[0]['bag_sha256']for r in online+offline)
    assert online[0]['cfg']==online[1]['cfg'] and offline[0]['cfg_sha256']==offline[1]['cfg_sha256']
    assert all(row['variant']==role and row['unchanged']for role,row in zip(tags,online))
    result=dict(bag=key,input_sha256=online[0]['bag_sha256'],online_config=online[0]['cfg'],
                offline_config=offline[0]['cfg_sha256'])
    folders=[p/'slam/data/capture' for p in (o1,o2)]+[p/'maps'for p in (a1,a2)]
    for j,role in enumerate(tags):
        before={f:sha(folders[2+j]/f)for f in ('global.pcd','places.bin')}
        assert all(offline[j][f]['sha256']==before[f]for f in before)
        after={f:sha(folders[j]/f)for f in before}
        result[role]=dict(offline=before,online=after,comparison=compare(folders[2+j],folders[j]))
    result['between_online']=compare(*folders[:2])
    return result
def main():
    if not __debug__:raise RuntimeError('Keep assertions enabled')
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('out',type=Path)
    p.add_argument('--pair',nargs=4,type=Path,action='append',required=True,
                   metavar=('ONLINE_REF','ONLINE_NEW','OFFLINE_REF','OFFLINE_NEW'))
    args=p.parse_args()
    rows={}
    for inputs in args.pair:
        row=evaluate(*inputs)
        assert row['bag']not in rows
        rows[row['bag']]=row
        print(row['bag'],row['between_online']['records'],row['candidate']['comparison']['map_identical'],
              row['between_online']['shift_m'])
    with args.out.open('x')as f:json.dump(rows,f,indent=2,allow_nan=False)
if __name__=='__main__':main()
