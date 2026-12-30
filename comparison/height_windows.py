"""Same physical strip and common-cell distributions for both LibraryF visits.
Inputs are the existing kit, pairReg31A.json, and four unchanged sensor
recordings exported by replay.py. Deterministic selection by common cells
only, without comparing height differences, angles, treatment or winners.
No raw points are exported. No filling of missing cells,
signal smoothing, selection of a favorable slice or local realignment.
"""
from pathlib import Path as P
import json,math,itertools,os,sys
import numpy as np
def strip(cells):
    result=[]
    for axis in [0,1]:
        for index in sorted({p[1-axis]for p in cells}):
            a=sorted(p[axis]for p in cells if p[1-axis]==index)
            for _,group in itertools.groupby(enumerate(a),key=lambda u:u[0]-u[1]):
                seq=[q[1]for q in group]
                result.append((-len(seq),axis,index,seq[0],seq[-1]))
    # Longest run. Break ties by x direction first, then lower fixed
    # coordinate and lower starting coordinate.
    return min(result)
def estimate(kit,obs,dest):
    if not __debug__:raise RuntimeError("Do not disable checks")
    kit,obs,dest=map(lambda q:P(q).resolve(),(kit,obs,dest))
    assert not dest.exists()
    os.chdir(obs)
    sys.path.insert(0,str(kit/'tools'))
    from score_four import Aligned
    from views_read import Views,digest
    import visit_metrics as vm
    cfg=kit/'library-compare.json';par=json.loads(cfg.read_bytes())
    stat=obs/'pairReg31A.json'
    ref=json.loads(stat.read_bytes())
    assert ref['config_digest']==digest(cfg)
    aligned,=[q for q in ref['diagnostics']if q['axes']==3]
    keys=['LibraryAX','LibraryGradeX','LibraryPeerX10','LibraryPair31']
    assert set(keys)==set(aligned['records'])
    run=vm.base_stamp('library');spans={};common=None
    g=.75;assert g in par['cell_m']
    support={}
    for key in keys:
        source=Views(obs/'measured'/key);report=aligned['records'][key]
        assert source.data['bag_sha256']==ref['input_digest']
        assert report['poses_sha256']==digest(obs/'measured'/key/'poses.csv')
        view=Aligned(source,np.array(report['R']),np.array(report['shift']))
        rows=[vm.extract(view,s,par['roi_xy'],*par['range'],run,par['sensor_delta_z_m'])for s in par['windows_s']]
        x,y=[vm.cells(v,g,par['min_points'])for v in rows]
        valid={p for p in set(x).intersection(y)if max(x[p][2],y[p][2])<=par['spread_max_m']}
        spans[key]=x,y;support[key]=len(valid)
        common=valid if common is None else common&valid
    assert len(common)>=par['min_shared_cells']
    neg,axis,b,low,high=strip(common)
    path=[(u,b)if axis==0 else(b,u)for u in range(low,high+1)]
    assert len(path)==-neg and all(p in common for p in path)
    result=dict(axis='xy'[axis],other='yx'[axis],fixed_range_m=[b*g,(b+1)*g],
        edges_m=[u*g for u in range(low,high+2)],width_m=g,
        cells=len(common),individual_counts=support,windows_s=par['windows_s'],
        source=digest(stat),entries={})
    for key in keys:
        a,b=spans[key];metric=vm.metric(a,b,common)
        published=aligned['records'][key]['scale'][str(g)]['common']
        for k,rec in metric.items():
            for label,v in rec.items():assert math.isclose(v,published[k][label],abs_tol=1.e-9)
        lowdiff=sorted(abs(a[p][0]-b[p][0])for p in common)
        gap=[abs(a[p][0]-b[p][0])for p in path]
        stats=dict(low_m=[[v[p][0]for p in path]for v in (a,b)],median_m=[[v[p][1]for p in path]for v in (a,b)],
            observations=[[int(v[p][3])for p in path]for v in (a,b)],slice_p90_m=float(np.quantile(gap,.9)),
            sorted_delta_m=lowdiff,p90_m=float(np.quantile(lowdiff,.9)),p50_m=float(np.median(lowdiff)),
            p99_m=float(np.quantile(lowdiff,.99)),below_5_cm=int(np.sum(np.array(lowdiff)<=.05)))
        result['entries'][key]=stats
        print(key,support[key],len(common),stats['below_5_cm'],
              *(round(stats[s]*100,2)for s in ['p50_m','p90_m','p99_m','slice_p90_m']),flush=True)
    print('Strip',result['axis'],result['fixed_range_m'],len(path),result['edges_m'][0],result['edges_m'][-1])
    with dest.open('x',encoding='utf8')as f:json.dump(result,f,indent=2,allow_nan=False)
if __name__=='__main__':estimate(*sys.argv[1:])
