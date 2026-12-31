"""Extract monotonic application snapshots from a completed desktop streaming test.
Use the console's steady_clock rather than the calendar timestamps of diagnostics.
Only elapsed seconds and integer counters are retained, never positions or user info.
"""
import argparse,json,re,statistics
from pathlib import Path

def sequence(path):
    pattern=re.compile(r'\|\s+(\d+) s \| Hz \(wall\): .*?received (\d+)/(\d+) \| LIO updates (\d+)')
    rows=[]
    with Path(path).open(encoding='utf8',errors='replace')as f:
        for line in f:
            m=pattern.search(line)
            if m:rows.append(list(map(int,m.groups())))
    return rows

def describe(data):
    if len(data)<5 or data[0]!=[0,0,0,0]:raise ValueError('Need a complete mapping run')
    edges=[]
    for a,b in zip(data,data[1:]):
        delta=[t-s for s,t in zip(a,b)]
        if min(delta)<0:raise ValueError('decreasing mapping counters')
        edges.append(delta)
    if any(edges[-1][1:]):raise ValueError('expected final idle snapshot')
    # Include every interior sample, including a pause if the sender or estimator stalled.
    counts=[s[-1]for s in edges[1:-2]]
    intervals=[s[0]for s in edges[1:-2]]
    if not counts or min(intervals)<=0:raise ValueError('invalid sample intervals')
    return dict(n=len(counts),interval_min_s=min(intervals),interval_max_s=max(intervals),
                min_updates=min(counts),median_updates=statistics.median(counts),max_updates=max(counts))

def extract(directory):
    directory=Path(directory)
    metadata=json.loads((directory/'online-map.json').read_bytes())
    data=sequence(directory/'slam'/'console.log')
    t=metadata['slam']
    if data[-1][1:]!=[*t['received'],t['updates']]:
        raise ValueError('console and mapping summary disagree')
    return dict(columns=['elapsed_s','received_lidar','received_imu','updates'],counts=data,
                interior=describe(data),recorded_s=t['recorded_s'],sent_duration_s=t['wall_s'])

if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('run',type=Path,help='Result folder containing online-map.json and slam/console.log')
    print(json.dumps(extract(parser.parse_args().run),indent=1,allow_nan=False))
