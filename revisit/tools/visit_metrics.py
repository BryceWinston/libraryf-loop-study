"""Read-only vertical separation by time window from original keyframe clouds.
The same configuration is used for every method. Z values remain in sensor
map coordinates. This program never aligns, flattens or writes map points.
"""
from views_read import *
import argparse,re,math
def base_stamp(name):
    src=Path('public-metadata.yaml') if name=='library' else Path('office/metadata.yaml') if name=='office' else Path('building3-meta.yaml')
    return int(re.search(r'nanoseconds_since_epoch:\s*(\d+)',src.read_text(encoding='utf8'))[1])*1e-9
def extract(v,period,roi,near,far,stamp,relative=None):
    lo,hi=period
    indices=np.flatnonzero((v.t-stamp>=lo)&(v.t-stamp<hi))
    pieces=[];anchors=[]
    left,right,bottom,top=roi
    for i,q in v.frames(indices=indices,near=near,far=far):
        good=(q[:,0]>=left)&(q[:,0]<right)&(q[:,1]>=bottom)&(q[:,1]<top)
        if relative is not None:
            z=q[:,2]-v.pos[i,2]
            good&=(z>=relative[0])&(z<=relative[1])
        if not good.any():continue
        points=q[good].astype(np.float32)
        pieces.append(points);anchors.append(np.full(len(points),i,dtype=np.int32))
    return (np.concatenate(pieces),np.concatenate(anchors),len(indices),len(pieces))if pieces else (np.empty((0,3),np.float32),np.zeros(0,np.int32),len(indices),0)
def cells(data,scale,minimum):
    points,group=data[:2]
    if not len(points):return {}
    xy=np.floor(points[:,:2].astype(np.float64)/scale).astype(np.int64)
    code=(xy[:,0]<<32)|(xy[:,1]&0xffffffff)
    order=np.argsort(code,kind='stable')
    key=code[order];height=points[order,2];anchor=group[order]
    edges=np.r_[0,np.flatnonzero(np.diff(key))+1,len(key)]
    out={}
    for a,b in zip(edges,edges[1:]):
        if b-a<minimum or anchor[a]==anchor[b-1]:continue
        z=np.sort(height[a:b]);n=b-a
        def quant(p):
            ii=(n-1)*p
            li=int(ii)
            return float(z[li])+(ii-li)*(float(z[min(li+1,n-1)])-float(z[li]))
        k=tuple(map(int,xy[order[a]]))
        out[k]=(quant(.15),quant(.50),quant(.85)-quant(.15),n)
    return out
def stats(values):
    if not values:return {'count':0}
    a=np.array(values)
    return dict(count=len(a),mean=float(np.mean(a)),p50=float(np.quantile(a,.50)),p90=float(np.quantile(a,.90)),p95=float(np.quantile(a,.95)),above_25cm=float((a>.25).mean()),above_50cm=float((a>.50).mean()))
def metric(a,b,subset=None):
    allkeys=set(a)&set(b)
    if subset is not None:allkeys&=set(subset)
    keys=sorted(allkeys)
    return dict(low_height_abs_m=stats([abs(a[k][0]-b[k][0])for k in keys]),
                median_height_abs_m=stats([abs(a[k][1]-b[k][1])for k in keys]))
def compare(config,labels):
    cfg=json.loads(Path(config).read_text(encoding='utf8'))
    periods=cfg['windows_s']
    assert len(periods)==2 and periods[0][1]<=periods[1][0]
    bag=cfg['bag'];stamp=base_stamp(bag)
    res={'setup':cfg,'config_sha256':digest(config),'input_sha256':None,'results':{}}
    common={};pairs={}
    for tag in labels:
        view=Views(Path('measured')/tag)
        p=view.data
        if res['input_sha256']is None:res['input_sha256']=p['bag_sha256']
        assert p['bag']==bag and res['input_sha256']==p['bag_sha256']and p['all_sensor_messages']
        q=[]
        for w in periods:q.append(extract(view,w,cfg['roi_xy'],cfg['range'][0],cfg['range'][1],stamp,cfg.get('sensor_delta_z_m')))
        out={'label':tag,'window_keyframes':[a[2]for a in q],'support_keyframes':[a[3]for a in q],
             'points':[len(a[0])for a in q],'views_sha256':p['views_sha256'],'scales':{}}
        for scale in cfg['cell_m']:
            a,b=[cells(n,scale,cfg['min_points']) for n in q]
            overlap=set(a)&set(b)
            low={k for k in overlap if max(a[k][2],b[k][2])<=cfg['spread_max_m']}
            common[scale]=low if scale not in common else low&common[scale]
            pairs[(tag,scale)]=(a,b)
            out['scales'][str(scale)]={'populated':[len(a),len(b)],'unfiltered':metric(a,b),'thin':metric(a,b,low)}
        res['results'][tag]=out
    for tag in labels:
        for scale in cfg['cell_m']:
            result=res['results'][tag]['scales'][str(scale)]
            result['same_cells']=metric(*pairs[(tag,scale)],common[scale])
            result['reportable']=result['same_cells']['low_height_abs_m']['count']>=cfg['min_shared_cells']
    return res
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('config');p.add_argument('output');p.add_argument('labels',nargs='+')
    arg=p.parse_args()
    doc=compare(arg.config,arg.labels)
    with Path(arg.output).open('x')as f:json.dump(doc,f,indent=2,allow_nan=False)
    for tag,q in doc['results'].items():
        print(tag,q['support_keyframes'],q['points'])
        for size,obj in q['scales'].items():
            print(size,[(label,obj[label]['low_height_abs_m']['count'],round(obj[label]['low_height_abs_m'].get('p90',-1),4))for label in ('unfiltered','thin','same_cells')],obj['reportable'])
