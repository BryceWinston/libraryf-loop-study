"""One offline diagnostic on an already downloaded Field recording.
Circularly shift each channel's burst pattern by equal fractions of the central
part of the recording. No SLAM code sees the masks. No data is published."""
import hashlib,os,json,sys,sqlite3,bisect,math
from pathlib import Path as P
from collections import Counter
from itertools import groupby
from operator import itemgetter
from hashlib import sha256
import argparse
def parameters():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('recording',type=P,help='Unchanged field_0.db3 file')
    ap.add_argument('masks',type=P,help='Directory containing 2.txt and 6.txt from the official kit')
    ap.add_argument('out',type=P,help='A new directory for times and count summaries')
    ap.add_argument('--suite',choices=['shift','offset'],default='shift')
    return ap.parse_args()
expected='c055ac9532bcfda4afc98306590d3d73b5f53c6c048ef8cf5fd7bdd3bdc2cd99'
manifest={
 '2':'55ff6b02cfbe8aef75eec1d203b1580445c7f9a3cde026e7e658c900e5d4ad1f',
 '6':'a73f88af1f1a77a7a7c86527a9e08a93af78c15d0c73c56dd5b3824655133f3a'}
def digest(p):
    h=sha256()
    with p.open('rb')as f:
        for part in iter(lambda:f.read(4194304),b''):h.update(part)
    return h.hexdigest()
def write(root,name,record):
    data=json.dumps(record,allow_nan=False,indent=1).encode()
    p=root/name
    if p.exists():assert p.read_bytes()==data
    else:
        with p.open('xb')as f:f.write(data)
def windows(channel,indices,times):
    group=[]
    for delta,sub in groupby(enumerate(sorted(indices)),key=lambda item:item[1]-item[0]):
        g=[v for k,v in sub];first=g[0];last=g[-1]
        assert first>0 and last+1<len(times)
        start=(times[first-1]+times[first])*.5
        end=(times[last]+times[last+1])*.5
        assert times[first-1]<start<times[first]and times[last]<end<times[last+1]
        group.append([channel,start,end])
    assert len(group)<2048
    return group
def main():
    if not __debug__:raise RuntimeError('Run with checks enabled')
    args=parameters()
    database=args.recording.resolve()
    root=args.out.resolve()
    assert database.is_file() and digest(database)==expected
    if root.exists():raise ValueError('Use an empty new output path')
    root.mkdir(parents=True)
    db=sqlite3.connect(database.as_uri()+'?mode=ro&immutable=1',uri=True)
    db.execute('PRAGMA query_only=1')
    db.execute('PRAGMA trusted_schema=OFF')
    assert dict(db.execute('SELECT id,name FROM topics'))=={1:'/LIDAR/POINTS',2:'/IMU'}
    rows=list(db.execute('SELECT id,topic_id,timestamp FROM messages ORDER BY timestamp,id'))
    db.close()
    length=(rows[-1][2]-rows[0][2])*1e-9
    assert abs(length-357.466404283)<1.e-5
    series=[[((t-rows[0][2])*1e-9,int(i))for i,which,t in rows if which==axis+1]for axis in (0,1)]
    assert [len(s)for s in series]==[3575,71464]
    # Shift 0 is unaltered. The second set uses odd twelfths only.
    # Initial alignment and final poses stay intact in every case.
    count,letter=(10,'P') if args.suite=='shift' else (12,'B')
    phases=count
    trials=range(phases)if letter=='P'else range(1,phases,2)
    motions={'Clean':[]}
    summary={'source':expected,'masks':manifest,'fixed_prefix_s':10,'fixed_tail_s':6,'n_phases':phases,'cases':{}}
    for key,sha in manifest.items():
        q=args.masks/(key+'.txt')
        assert digest(q)==sha
        drops=[tuple(map(int,s.split()))for s in q.read_text().splitlines()]
        assert len(set(drops))==len(drops)
        for roll in trials:
            name=letter+key+'r'+str(roll)
            spans=[];count=[];chosen=[]
            for channel,s in enumerate(series):
                stamps=[a for a,_ in s]
                lookup={b:i for i,(_,b)in enumerate(s)}
                low=bisect.bisect_left(stamps,10.)
                high=bisect.bisect_left(stamps,length-6.)
                width=high-low
                offset=round(width*roll/phases)
                original={lookup[i]for i,k in drops if k==channel+1}
                assert min(original)>=low and max(original)<high,(key,channel,stamps[min(original)],stamps[max(original)])
                ids={low+(j-low+offset)%width for j in original}
                chosen.extend((s[j][1],channel+1)for j in ids)
                assert len(ids)==len(original)
                ranges=windows(channel,ids,stamps)
                rebuilt=set()
                for _,a,b in ranges:
                    rebuilt.update(range(bisect.bisect_left(stamps,a),bisect.bisect_left(stamps,b)))
                assert rebuilt==ids
                spans.extend(ranges);count.append(len(ids))
            if not roll:assert set(chosen)==set(drops)
            assert count=={'2':[361,7034],'6':[1183,23963]}[key]
            digest_records=sha256(''.join('%d %d\n'%z for z in sorted(chosen)).encode()).hexdigest()
            motions[name]=spans
            summary['cases'][name]=dict(omitted=count,spans=len(spans),fraction=roll/phases,selected=digest_records)
            print(name,count,len(spans),digest_records[:10],flush=True)
    assert len({r['selected']for r in summary['cases'].values()})==len(trials)*2
    write(root,'schedules.json',motions)
    summary['schedule']=digest(root/'schedules.json')
    write(root,'design.json',summary)
    known={'shift':'1305b1ebde4ce4669b9dbf924f270e8042b76681a1d43ccb4ca98099437913c1',
           'offset':'a0421b7971f0d00f956786e95e888052c4995f9a3ce34edde5f614a095684196'}
    assert summary['schedule']==known[args.suite]
    print('Verified',args.suite,summary['schedule'])
if __name__=='__main__':main()
