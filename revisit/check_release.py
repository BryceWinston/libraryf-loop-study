"""Verify the released artifacts and recompute the reported aggregates without loading a map.
Python 3.10+, standard library only. Does not access any account or service."""
from pathlib import Path as P
import hashlib,math,json,sys
home=P(__file__).resolve().parent
def digest(p):
    h=hashlib.sha256()
    with p.open('rb')as f:
        for q in iter(lambda:f.read(1048576),b''):h.update(q)
    return h.hexdigest()
def read(name):return json.loads((home/name).read_bytes())
def check(value,note):
    if not value:raise ValueError(note)
def close(a,b,tol=1.e-7):return math.isclose(float(a),float(b),rel_tol=tol,abs_tol=tol)
def coordinates(x):
    if not x['valid']:return
    a=x['angles'];side=x['length']
    check(len(a)==len(side)==4 and min(side)>0,'four independent sides')
    check(close(sum(a),360.,1.e-6),'angles sum')
    check(close(max(side)/min(side),x['ratio']),'side length ratio')
    check(close(max(abs(t-90.) for t in a),x['worst']),'largest angular deviation')
    check(close(math.sqrt(sum((t-90.)**2 for t in a)/4.),x['rms']),'RMS angular deviation')
def files():
    verified=set()
    for line in (home/'SHA256SUMS').read_text(encoding='utf8').splitlines():
        token,rel=line.split('  ',1)
        p=home/rel
        check(p.resolve().is_relative_to(home)and not p.is_symlink()and p.is_file()and rel not in verified,rel)
        check(token==digest(p),rel)
        verified.add(rel)
    for rel in ['mapping.patch','our-layer.patch','files.sha256','LICENSE.txt','README.md','REPRODUCE.md',
                'figures/5Hz/Map.png','figures/10Hz/Section.png','figures/Field.png','data/geometry.json',
                'data/online.json','data/outdoor.json','data/scenes.json','transfer/our-layer.patch']:
        check(rel in verified,rel)
    a=read('provenance.json')
    check(a['license']=='BSD-3-Clause','program license')
    check(a['map_sha']==digest(home/'mapping.patch')and a['layer_sha']==digest(home/'our-layer.patch'),'primary patch')
    check(a['verified_source']==digest(home/'files.sha256'),'source list')
    b=read('transfer/provenance.json')
    check(b['layer_sha']==digest(home/'transfer/our-layer.patch')and b['verified_source']==digest(home/'transfer/files.sha256'),'transfer')
    print('Artifact digests checked:',len(verified))
def geometry():
    inp=read('inputs.json');data=read('data/geometry.json')
    for name,m in data.items():
        check(m['bag_sha256']==inp['library']['sha256'],name)
        check(m['input_seen']=={'/LIDAR/POINTS':11098,'/IMU':213167},name)
        for v in [m['registered'],m['native'],m['wider'],m['narrow'],*m['extra']]:coordinates(v)
        for t in m['revisits'].values():
            check(t['valid']==(t['n']>=30) and t['valid']==(t['p90_m']is not None),name)
    for hz in ['5','10']:
        q=read('figures/'+hz+'Hz/zones.json')
        rows=read('figures/'+hz+'Hz/section.json')['results']
        check(len(rows)==3 and len(q['bend'])==3,hz)
        for a,b in zip(q['bend'],rows):
            check(a['common']==b['total']and a['key']==b['key'],'grid support')
            if b['total']is not None:
                check(close(a['common_p90_cm'],b['p90_cm'])and a['within5_cm']==b['within5'],'height delta')
        print('LibraryF',hz,'Hz, corner RMS (native)',round(data['candidate'+hz]['native']['rms'],5),
              'shared bend cells',rows[-1]['total'],'P90 cm',round(rows[-1]['p90_cm'],5))
def recordings():
    masks=read('data/outdoor.json')
    q=read('figures/field-check.json')
    for i,key in enumerate(['peer','candidate']):
        check([v['case'] for v in q[i]]==['Full','drop2','drop6','imu6','lidar6'],key+' Field cases')
        for a in q[i]:
            trial='field'if a['case']=='Full'else a['case']
            rec=masks[key][trial]
            check(rec['source']==a['input_sha'] and rec['source']==masks['peer'][trial]['source'],'field bag match')
            check(close(rec['motion']['gap'],a['metrics']['endpoint']),'field endpoints')
            check(close(rec['comparison']['all']['p90'],a['metrics']['all']['p90']),'field timing')
    print('Field endpoint gaps (m):',*[round(rec['motion']['gap'],5)for rec in masks['candidate'].values()])
    seen={}
    for name,rec in read('data/scenes.json').items():
        x=rec['slam'];check(x['seen']==rec['expected'],name)
        if 'loc'in rec:
            z=rec['loc']
            check(z['seen']==rec['expected']and rec['map_unchanged'] and z['loc_rows']==z['valid'],name)
            check(z['valid']<=z['attempted']and z['attempted']>0,name)
            check(close(z['valid_fraction'],z['valid']/z['attempted']),name)
            print(name,'valid matches',z['valid'],'/',z['attempted'])
    cadence=read('data/cadence.json')
    online=read('data/online.json')
    check(set(cadence)==set(online),'timing records')
    for name,rec in online.items():
        m=rec['slam']
        window=cadence[name];rows=window['counts']
        check(rows[-1][1:]==[*m['received'],m['updates']],name+' snapshot totals')
        check(rows[0]==[0,0,0,0]and rows[-2][1:]==rows[-1][1:],name+' boundary conditions')
        for a,b in zip(rows,rows[1:]):
            check(len(b)==4 and all(isinstance(k,int)and k>=j for k,j in zip(b,a)),name+' monotone counters')
        sample=rows[1:-2]
        counts=[b[3]-a[3]for a,b in zip(sample,rows[2:-2])]
        lengths=[b[0]-a[0]for a,b in zip(sample,rows[2:-2])]
        import statistics
        check(dict(n=len(counts),interval_min_s=min(lengths),interval_max_s=max(lengths),
                   min_updates=min(counts),median_updates=statistics.median(counts),max_updates=max(counts))==window['interior'],name+' intervals')
        check(m['complete_processing']==(m['sent']==m['worker']==m['received'] and m['queued_loss']==0),name)
        check(m['save_result']==0,name)
        if 'pair'in rec:coordinates(rec['pair']['native'])
        if 'loc'in rec:check(rec['unchanged'],name)
        print(name,'sent / processed',m['sent'],m['worker'],'queued evictions',m['queued_loss'])
def supplementary():
    extra=read('data/channel-pressure.json')
    ref=read('data/online.json')['Field217A']
    raw=read('data/outdoor.json')['candidate']
    lo=ref['slam']
    check(set(extra['buffered'])=={'2','4'},'playback speeds')
    for speed,x in extra['buffered'].items():
        check(x['sent']==lo['sent'] and x['speed_factor']==int(speed),'replay input')
        check(x['received']==x['sent'] and sum(x['received'])-sum(x['worker'])==x['queued_loss'],speed+' received and processed')
        check(x['complete_processing']==(x['worker']==x['sent']==x['received']and x['queued_loss']==0),speed)
        check(x['same_points']==(x['output_xyz_sha256']==lo['output_xyz_sha256']),speed)
        check(x['same_index']==(x['places_sha']==lo['places_sha']),speed)
        check(x['save_result']==0 and x['child_cpu_sys_s']>=0 and x['child_cpu_user_s']>0,speed)
        print('Accelerated replay',speed,'processed',x['worker'],'gap (m)',round(x['end_gap_m'],4))
    total=raw['field']['seen'];both=raw['drop2']['seen']
    for mask,topic in [('imu2','/IMU'),('lidar2','/LIDAR/POINTS')]:
        item=extra['channels'][mask];s=item['metrics']
        check(item['seen']==dict(total,**{topic:both[topic]}) and item['library']==ref['library'],mask)
        check(s['all']['n']>=s['within_three_seconds']['n']>0 and s['endpoint']>=0.,mask)
        print('Single channel subset',mask,'gap (m)',round(s['endpoint'],4))
    for trial,item in read('data/extra-stress.json').items():
        check(item['case']==trial and item['library']==ref['library']and item['source']==ref['source'],trial)
        check(item['holdout']==digest(home/'tools/unseen-times.json'),trial)
        check([a+b for a,b in zip(item['expected'],item['loss_by_design'])]==lo['sent'],trial)
        check(item['complete'] and item['overflow']==0 and item['expected']==item['processed'],trial)
if __name__=='__main__':
    files();geometry();recordings();supplementary()
    print('Checks complete. This validates the report, not hardware performance.')
