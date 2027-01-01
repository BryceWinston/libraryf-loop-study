"""Verify the M244 review bundle and recalculate its headline aggregates.
Python 3.10+, no network access or third-party modules. Full replays still need ROS."""
from pathlib import Path
import csv,hashlib,json,math,re,collections
here=Path(__file__).resolve().parent
def read(name):return json.loads((here/name).read_bytes())
def check(ok,reason):
    if not ok:raise ValueError(reason)
def close(a,b):return math.isclose(a,b,rel_tol=1.e-7,abs_tol=1.e-8)
def digest(p):
    v=hashlib.sha256()
    with p.open('rb')as f:
        for data in iter(lambda:f.read(2**20),b''):v.update(data)
    return v.hexdigest()
def files():
    seen=set()
    for row in (here/'SHA256SUMS').read_text(encoding='utf8').splitlines():
        h,p=row.split('  ',1)
        f=here/p
        check(p not in seen and f.resolve().is_relative_to(here)and not f.is_symlink()and f.is_file(),p)
        check(digest(f)==h,p+' checksum')
        seen.add(p)
    for k in ['mapping.patch','from-M217.patch','our-layer.patch','viewsOnly.patch','LICENSE.txt',
              'inputs.json','files.sha256','README.md','REPRODUCE.md','tools/window_replay.cc','tools/turn_check.py',
              'tools/score_windows.py','tools/scenarios.json','verify.py','data/geometry.json','data/arm.json',
              'data/desktop.json','data/field.json','data/gaps.json','tests/summary.json']:
        check(k in seen,k)
    info=read('provenance.json')
    check(info['program']=='M244' and info['license']=='BSD-3-Clause','version')
    for p,k in [('mapping.patch','map_sha'),('from-M217.patch','delta'),('our-layer.patch','layer_sha'),('files.sha256','verified_source')]:
        check(digest(here/p)==info[k],p+' provenance')
    changed=re.findall(r'^diff --git a/(\S+) b/',(here/'from-M217.patch').read_text(encoding='utf8'),re.M)
    check(sorted(changed)==sorted(info['changes'])and len(changed)==2,'two changed files')
    print('Checksums',len(seen),'files checked')
def geometry():
    g=read('data/geometry.json')
    m=read('inputs.json')['library']
    arch=read('data/arm.json')
    for platform in ['arm','desktop']:
        support=read('figures/'+platform+'/zones.json')['bend']
        plotted=read('figures/'+platform+'/section.json')['results']
        check(len(plotted)==len(support)==3,'three controls')
        for ix,key in enumerate(['upstream','M217','M244']):
            d=g[platform][key];q=d['rating']['native']
            check(m['sha256']==d['sensor_hash'],platform+' input')
            if q['valid']:
                a=q['angles'];n=q['length']
                check(len(n)==4 and min(n)>0 and len(a)==4 and close(sum(a),360.),'four walls')
                rms=math.sqrt(sum((v-90.)**2 for v in a)/4)
                check(close(rms,q['rms']) and close(max(n)/min(n),q['ratio']),'corner and side summary')
            if platform=='arm':
                t=arch['library'][key]
                check(t['input']==m['sha256']and t['seen']==t['expected']==[11098,213167],'ARM inputs')
                check(t['map_points_file']==d['global_map'] and t['index']==d['index'] and
                    t['points_xyz']==d['points_xyz']and t['observations_sha256']==d['observations_sha256'],'ARM mapping proof')
                check(t['hardware']is False and t['same_outputs'],'ARM method')
            if key!='upstream':
                bend=d['common']['bend']
                check(bend['n']==plotted[ix]['total']==support[ix]['common']and
                      close(bend['p90_cm'],plotted[ix]['p90_cm'])and close(plotted[ix]['p90_cm'],support[ix]['common_p90_cm']),'shared cells')
                check(plotted[ix]['within5']==support[ix]['within5_cm'],'counts')
                heights=bend['paired_heights_m']
                check(len(heights)==bend['n']and min(heights)>=0. and all(math.isfinite(w)for w in heights),'height samples')
                check(close(100*percentile(heights),bend['p90_cm']) and
                    sum(v<=.05 for v in heights)==plotted[ix]['within5'],'height quantile and support')
                print(platform,key,'angle RMS %.4f deg'%q['rms'],'bend %d cells, %.4f cm'%(bend['n'],bend['p90_cm']))
            else:check(plotted[ix]['total']is None and plotted[ix]['p90_cm']is None,'unmatched control')
        check(g[platform]['M217']['common']['bend']['n']==g[platform]['M244']['common']['bend']['n'],'same support')
    check(set(arch['field'])=={'full','drop2','drop6','South'},'ARM Field coverage')
    for scenario,methods in arch['field'].items():
        check(methods['M217']['input']==methods['M244']['input'],scenario+' common input')
        for name,v in methods.items():
            check(v['expected']==v['seen']and v['binary']==arch['library'][name]['binary'],scenario+' AArch64 build')
            if 'localization'in v:check(v['localization']['map_unchanged'] and v['localization']['received']==v['seen'],scenario+' reloaded')
            if scenario!='South':
                control=read('data/field.json')['field' if scenario=='full'else scenario][int(name=='M244')]
                check(v['input']==control['input']and v['seen']==control['received'] and v['preset']==control['params'],scenario+' compared across platforms')
            if scenario!='full':check(close(v['motion']['endpoint'],v['endpoint']),scenario+' ARM endpoints')
    with (here/'figures/comparison.csv').open(encoding='utf8')as f:
        turns=list(csv.DictReader(f))
    for method in ['M217','M244']:
        q=[float(t['rotation_difference_deg'])for t in turns if t['build'].startswith(method)and 1030.<float(t['start_s'])<1080.]
        h=g['arm'][method]['gyro']['late']
        check(len(q)==h['n']and abs(max(q)-h['worst_deg'])<2.e-6,'gyro curve')
def interruptions():
    profiles=read('tools/scenarios.json')
    data=read('data/gaps.json')
    trials=0
    for scene,group in data.items():
        check(set(group)==set(profiles[scene]),'all specified windows included')
        for key,r in group.items():
            check([v['version']for v in r]==['M217','M244'],'paired'+key)
            check(r[0]['source']==r[1]['source']==read('inputs.json')[scene]['sha256'],'recording')
            check(r[0]['config']==r[1]['config']and r[0]['excluded']==r[1]['excluded'],'same settings and omissions')
            for x in r:
                check([n-m for n,m in zip(x['total'],x['excluded'])]==x['expected']==x['seen'],key+' counts')
                check(x['frames']==x['motion']['frames']and x['motion']['all']['n']>=x['motion']['within_three_seconds']['n'],key)
                check(x['earlier_stop']==(key in ('Stop','Partial')),'open vs closed')
                if key=='Clean':check(close(x['motion']['all']['p90'],0.),'self agreement')
                else:check(any(x['excluded']),'nonempty window')
            if key!='Clean':trials+=1
    print('Paired synthetic omission profiles',trials)
    field=read('data/field.json')
    check(set(field)=={'field','drop2','drop6','imu2','lidar2','imu6','lidar6','stressburst'},'full field list')
    for k,q in field.items():
        check(q[0]['input']==q[1]['input']and q[0]['params']==q[1]['params']and q[0]['received']==q[1]['received'],k)
        check(q[0]['name']=='M217'and q[1]['name']=='M244',k+' pair')
    for key,tag in [('field','Clean'),('stressburst','Burst')]:
        for x,y in zip(field[key],data['field'][tag]):
            check(x['points']==y['map_points_file']and x['index']==y['index'],'direct DB and callback cut equivalent')
    print('Field, seven recorded-input checks',*[round(v[1]['motion']['endpoint'],4)for k,v in field.items()if k!='stressburst'])
def percentile(values):
    values=sorted(values)
    p=.9*(len(values)-1);k=math.floor(p)
    return values[k]+(p-k)*(values[min(k+1,len(values)-1)]-values[k])
def components():
    totals=read('tests/summary.json')
    for name,methods in totals.items():
        for method,metrics in methods.items():
            groups=collections.defaultdict(list)
            with (here/'tests'/(method+'-'+name+'.csv')).open(encoding='utf8')as f:
                for r in csv.DictReader(f):groups[r['case'if name=='turn_experiment'else'kind']].append(r)
            check(groups.keys()==metrics.keys(),name+' groups')
            for k,rows in groups.items():
                r=metrics[k]
                check(len(rows)==r['samples']and sum(int(t['accepted'])for t in rows)==r['activated'],k+' selections')
                check(close(percentile([float(t['after_m'])for t in rows]),r['p90_m']),'translation')
                values=[float(t['after_deg'])if'after_deg'in t else math.degrees(float(t['after_rad']))for t in rows]
                check(close(percentile(values),r['heading_p90_deg']),'angle')
                check(sum(float(t['after_m'])>float(t['before_m'])+.01 for t in rows)==r['worse_by_1cm'],'regressions')
    print('Synthetic motion cases recalculated')
def desktop():
    data=read('data/desktop.json')
    check(data['rebuild']['source']==read('provenance.json')['reconstructed_source'],'checked source')
    builds=data['rebuild']['builds']
    check(set(builds)=={'M244','M244clean'},'two builds')
    clean=builds['M244clean']['library']
    info=read('inputs.json')
    off=data['offline']
    check(set(off)=={'library','office','field','road1','grass2','building1','building2','building3'},'recordings')
    total=valid=0
    for label,v in off.items():
        check(v['library_sha256']==clean and not v['audit'],label+' clean release')
        check(v['input_sha256']==info[label]['sha256'] and v['map_unchanged'],label+' clean recording')
        check(v['slam']['seen']==v['expected']==v['loc']['seen'],label+' offline input counts')
        check(v['loc']['consistent']and v['loc']['valid']==v['loc']['loc_rows']<=v['loc']['attempted'],label+' track')
        total+=v['loc']['attempted'];valid+=v['loc']['valid']
        if label!='library':
            result=data['incremental_vs_clean'][label]
            check(result['digests']['library_sha256']==builds['M244']['library'],label+' earlier build')
            for code in ['places_sha256','cloud_sha256']:
                check(result['checked'][code]==(result['digests'][code]==v[code]),label+' map agreement')
        else:
            g=read('data/geometry.json')['desktop']['M244']
            check(v['places_sha256']==g['index']and v['cloud_sha256']==g['global_map'],'desktop observer')
    print('Rebuilt release',len(off),'offline replays, reload localization',valid,'of',total)
def live():
    data=read('data/desktop.json')
    runs=data['online']
    field_keys=('FinalFieldLive','FieldSecondLive','FieldThirdLive')
    check(len({(runs[t]['cores'],runs[t]['player_cpu'],runs[t]['config_without_tag_sha'],runs[t]['source'],runs[t]['library']) for t in field_keys})==1,'three matched Field runs')
    for name,test in runs.items():
        q=test['slam']
        check(q['complete_processing']==(q['sent']==q['worker']==q['received'] and q['queued_loss']==0),name+' reception')
        check(q['save_result']==0,name+' save')
        if name in field_keys or name=='FinalSingle':
            base=data['offline'][test['bag']]
            check(base['library_sha256']==test['library'] and base['input_sha256']==test['source'],name+' release')
            check(base['expected']==q['sent'] and q['speed_factor']==1.,name+' paced messages')
            check(test['same_offline_pcd']==(base['cloud_sha256']==q['pcd_sha']) and
                test['same_offline_index']==(base['places_sha256']==q['places_sha']),name+' map identity')
        cadence=data['cadence'][name]
        rows=cadence['counts']
        check(rows[0]==[0]*4 and rows[-1][1:]==[*q['received'],q['updates']],name+' counters')
        counts=[v[3]-u[3]for u,v in zip(rows[1:-3],rows[2:-2])]
        times=[v[0]-u[0]for u,v in zip(rows[1:-3],rows[2:-2])]
        summary=cadence['interior']
        check((len(counts),min(counts),max(counts),min(times),max(times))==tuple(summary[k]for k in
            ['n','min_updates','max_updates','interval_min_s','interval_max_s']),name+' intervals')
        if 'loc'in test:
            counts=test['loc']['localization']
            check(test['unchanged']and counts[2]<=counts[1],name+' localization')
        print(name,'sent',q['sent'],'processed',q['worker'],'evicted',q['queued_loss'])
if __name__=='__main__':
    files();geometry();interruptions();components();desktop();live()
    print('Verified the supplied reports. Hardware acceptance requires separate testing.')
