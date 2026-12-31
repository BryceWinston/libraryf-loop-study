"""Generate a separate SQLite bag from an official Field interruption list.
Read-only input, no synthetic observations or filled timestamps. Run once per case.
"""
from pathlib import Path
import os,hashlib,json,argparse,sqlite3,contextlib,shutil
from test_bag import sha
base='c055ac9532bcfda4afc98306590d3d73b5f53c6c048ef8cf5fd7bdd3bdc2cd99'
masks={'2':'55ff6b02cfbe8aef75eec1d203b1580445c7f9a3cde026e7e658c900e5d4ad1f','6':'a73f88af1f1a77a7a7c86527a9e08a93af78c15d0c73c56dd5b3824655133f3a'}
def materialize(src,kit,name,root):
    assert sha(src)==base
    m=kit/'masks'/(name[-1]+'.txt')
    assert sha(m)==masks[name[-1]]
    active={'drop':(1,2),'imu':(2,),'lidar':(1,)}[name[:-1]]
    excluded=[tuple(map(int,l.split()))for l in m.read_text().splitlines()]
    excluded=[(i,k)for i,k in excluded if k in active]
    directory=root/name;directory.mkdir(parents=True)
    assert shutil.disk_usage(directory).free>8_000_000_000
    target=directory/'masked.db3';target.touch(exist_ok=False)
    with contextlib.closing(sqlite3.connect(target.as_uri(),uri=True)) as db:
        db.execute('PRAGMA journal_mode=OFF')
        db.execute('PRAGMA synchronous=OFF')
        db.execute('PRAGMA cache_size=-64000')
        db.execute('PRAGMA trusted_schema=OFF')
        db.execute('ATTACH DATABASE ? AS src',(src.as_uri()+'?mode=ro&immutable=1',))
        for table in ['topics','messages']:
            ddl=db.execute("SELECT sql FROM src.sqlite_master WHERE type='table' and name=?",(table,)).fetchone()[0]
            assert ddl.upper().startswith('CREATE TABLE ')and ';'not in ddl and 'TRIGGER'not in ddl.upper()
            db.execute(ddl)
        db.execute('CREATE TEMP TABLE omit (id INTEGER PRIMARY KEY, topic_id INTEGER NOT NULL)')
        db.executemany('INSERT INTO omit VALUES (?,?)',excluded)
        assert db.execute('SELECT count(*) FROM omit a INNER JOIN src.messages b ON a.id=b.id AND a.topic_id=b.topic_id').fetchone()[0]==len(excluded)
        db.execute('INSERT INTO main.topics SELECT * FROM src.topics')
        db.execute('INSERT INTO main.messages SELECT * FROM src.messages WHERE id NOT IN (SELECT id FROM omit)')
        db.execute('CREATE INDEX timestamp_idx ON messages(timestamp ASC)')
        db.commit()
        counts={1:3575,2:71464}
        for _,k in excluded:counts[k]-=1
        assert dict(db.execute('SELECT topic_id,count(*) FROM messages GROUP BY topic_id'))==counts
        names=dict(db.execute('SELECT id,name FROM topics'))
        assert names=={1:'/LIDAR/POINTS',2:'/IMU'}
        start,end=db.execute('SELECT min(timestamp),max(timestamp) FROM messages').fetchone()
        assert db.execute('pragma quick_check').fetchall()==[('ok',)]
    entry=dict(input=target.name,bytes=target.stat().st_size,sha256=sha(target),
               counts={names[k]:v for k,v in counts.items()},duration_ns=end-start)
    with (directory/'input.json').open('x')as f:json.dump({name:entry},f,indent=2)
    print(name,entry)
if __name__=='__main__':
    if not __debug__:raise SystemExit('Checks must remain enabled')
    a=argparse.ArgumentParser(description=__doc__)
    a.add_argument('case',choices=['drop2','drop6','imu2','imu6','lidar2','lidar6'])
    a.add_argument('original',type=Path);a.add_argument('kit',type=Path);a.add_argument('out',type=Path)
    args=a.parse_args()
    materialize(args.original.resolve(),args.kit.resolve(),args.case,args.out.resolve())
