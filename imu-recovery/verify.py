"""Recalculate the published summary statistics. Python 3.10+, no network.
A successful check validates the listed artifacts, not real robot performance."""
from pathlib import Path
from hashlib import sha256
from statistics import median
import math,json,re
root=Path(__file__).resolve().parent
def digest(p):
    h=sha256()
    with p.open('rb')as f:
        for b in iter(lambda:f.read(1048576),b''):h.update(b)
    return h.hexdigest()
def data(name):return json.loads((root/name).read_bytes())
def verify(condition,why):
    if not condition:raise ValueError(why)
def close(a,b):return math.isclose(a,b,rel_tol=1.e-8,abs_tol=1.e-8)
def q90(v):
    y=sorted(v);r=.9*(len(y)-1);j=math.floor(r)
    return y[j]+(r-j)*(y[min(len(y)-1,j+1)]-y[j])
def files():
    seen=set()
    for row in (root/'SHA256SUMS').read_text(encoding='utf8').splitlines():
        h,key=row.split('  ',1);f=root/key
        verify(re.fullmatch('[0-9a-f]{64}',h)and key not in seen and not f.is_symlink(),'file list')
        verify(f.resolve().is_relative_to(root)and f.is_file()and digest(f)==h,key)
        seen.add(key)
    must=('mapping.patch our-layer.patch from-M244.patch files.sha256 provenance.json LICENSE.txt README.md '
          'REPRODUCE.md verify.py data/timing.json data/arm-field.json data/selection.json data/signals.json '
          'data/arm-native.json data/native.json data/build.json data/live.json data/library.json data/no-orientation.json '
          'data/shift-design.json data/offset-design.json inputs.json tests/intervals.cc tests/results.json '
          'tests/relative_attitude.inc tools/repeat_cases.py tools/window_replay.cc tools/legacy_window_replay.cc '
          'tools/make_intervals.py tools/compare_times.py figures/timing.png figures/timing.pdf')
    verify(set(must.split())<=seen,'missing material')
    info=data('provenance.json')
    for name,key in [('mapping.patch','map_sha'),('our-layer.patch','layer_sha'),('from-M244.patch','delta'),('files.sha256','verified_source')]:
        verify(digest(root/name)==info[key],name+' origin')
    patch=(root/'from-M244.patch').read_text(encoding='utf8')
    changes=sorted(re.findall(r'^diff --git a/(\S+) b/',patch,re.M))
    verify(len(changes)==6 and changes==info['changed']and info['license']=='BSD-3-Clause','source scope')
    verify(info['program']=='M260' and info['predecessor']=='M244' and info['verified_count']==199,'versions')
    build=data('data/build.json');selected=data('data/selection.json')
    verify(selected['patch']==build['verified_patch']==info['map_sha'],'trial identity')
    verify(selected['tested_library']==build['desktop_initial'],'initial build')
    verify(build['files']==204 and build['arm_translation_units']==12,'build inputs')
    print('Verified files',len(seen),'changed C++ files',len(changes))
def timed():
    tables=data('data/timing.json')
    actual=data('inputs.json')['field']
    selected=data('data/selection.json')
    control=tables['shift']['records']['Clean']
    for suite,key,count,phases in [('shift','P',18,range(10)),('offset','B',12,range(1,12,2))]:
        group=tables[suite]
        design=data('data/'+suite+'-design.json')
        all_cases=group['records']
        expected={key+s+'r'+str(k)for s in ['2','6']for k in phases}
        verify(set(all_cases)==expected|{'Clean'} and set(design['cases'])==expected,'timing cases')
        verify(design['source']==actual['sha256'],'recording')
        if suite=='offset':verify(selected['schedule']==design['schedule'] and selected['n']==count,'additional cases')
        for case,pair in all_cases.items():
            dropped=[0,0]if case=='Clean'else design['cases'][case]['omitted']
            if case!='Clean':verify(dropped==([361,7034]if case[1]=='2'else[1183,23963]),case+' omissions')
            for name,r in pair.items():
                verify(name in ('M244','M260')and r['source']==actual['sha256'],case+' source')
                verify(r['shown']==[3575-dropped[0],71464-dropped[1]],case+' counts')
                verify(r['library']==control[name]['library'],case+' binary')
                verify(r['frames']>1 and r['gap']>=abs(r['dz'])-1.e-8,case+' geometry')
                for part in ('common','bounded'):
                    y=r[part]
                    verify(0<=y['median']<=y['p90']<=y['peak'] and math.isfinite(y['peak']),case+' consistency')
                verify(r['common']['n']>=r['bounded']['n']>0,case+' coverage')
                if case=='Clean':
                    verify(r['map']==control[name]['map']and r['index']==control[name]['index']and close(r['common']['p90'],0.),'full input')
            verify(pair['M260']['library']==selected['tested_library'],'tested code')
        cases={k:r for k,r in all_cases.items()if k not in ('Clean','P2r0','P6r0')}
        verify(len(cases)==count,suite+' sample size')
        for version in ('M244','M260'):
            values=[r[version]['common']['p90']for r in cases.values()]
            gaps=[r[version]['gap']for r in cases.values()]
            s=group['summary'][version]
            verify(s['n']==count and close(median(values),s['median_p90'])and close(max(values),s['worst_p90']),suite+' P90')
            verify(close(max(values),cases[s['worst_case']][version]['common']['p90']),suite+' worst example')
            verify(close(max(gaps),s['max_gap'])and close(median(gaps),s['median_gap']),suite+' endpoints')
            verify(sum(g>5. for g in gaps)==s['gap_over_five'],suite+' endpoint cases')
            print(suite,version,'cases',count,'median P90 %.4f m'%median(values),'max P90 %.4f m'%max(values))
        changes=[row['M260']['common']['p90']-row['M244']['common']['p90']for row in cases.values()]
        verify(sum(t<-.01 for t in changes)==group['summary']['lower_p90'],suite+' decreased')
        verify(sum(t>.01 for t in changes)==group['summary']['higher_p90'],suite+' increased')
def signals():
    d=data('data/signals.json')
    for name,r in d.items():
        verify(r['total']==r['usable']==data('inputs.json')[name]['counts']['/IMU'],'sensor samples')
        verify(r['unknown_diagonal']==r['total']and r['compared'],'sensor uncertainty')
        stats=r['sensors']['1.0']
        verify(stats['total']>0 and 0<=stats['yaw']['p90']<=stats['yaw']['peak'],'angular change')
        print(name,'one-second yaw discrepancy %.4f deg'%stats['yaw']['p90'])
    v=data('tests/results.json')
    verify(v['discontinuities_accepted']==0 and v['discontinuities_rejected']==72,'discontinuity checks')
    verify(v['restart']==15 and v['rates']==223 and v['intact']==5376 and v['good_increment']==144 and v['fallback']==528,'component tests')
def mapping():
    build=data('data/build.json')
    native=data('data/native.json')
    arm=data('data/arm-native.json')
    geometry=data('data/library.json')
    source=data('inputs.json')
    for platform in ('desktop','arm'):
        g=geometry[platform];angles=g['corners']['angles'];lengths=g['corners']['length']
        verify(len(angles)==len(lengths)==4 and min(lengths)>0. and close(sum(angles),360.),platform+' four walls')
        rms=math.sqrt(sum((a-90.)**2 for a in angles)/4)
        verify(close(rms,g['corners']['rms'])and close(max(lengths)/min(lengths),g['corners']['ratio']),platform+' fit')
        road=g['bend_vs_M217'];v=road['paired_heights_m']
        verify(len(v)==road['n']and min(v)>=0. and close(q90(v)*100,road['p90_cm']),platform+' bend')
        if platform=='arm':
            q=arm['library'];record=q['input'];point=q['map_points_file']
            verify(q['M244_digests']['index']==q['index']and q['M244_digests']['map_points_file']==point,'earlier ARM outputs')
        else:q=native['library'];record=q['source'];point=q['map']
        verify(all(q['matches_M244'].values())and g['index']==q['index']and g['global_map']==point,'inherited measurements')
        verify(record==g['sensor_hash']==source['library']['sha256'],'LibraryF source')
        print(platform,'M244 identical map','RMS %.4f deg'%rms,'P90 %.4f cm'%road['p90_cm'],'cells',len(v))
    for name,v in arm.items():
        verify(v['hardware']is False and v['cross_built']and v['binary']==build['arm_library'],'emulated')
        verify(v['input']==source[name]['sha256'] and v['seen']==v['expected']==v['localization']['seen'],'ARM input')
        verify(v['localization']['map_unchanged']and v['localization']['valid']<=v['localization']['attempts'],'ARM localization')
    checks=0
    for name,v in native.items():
        verify(v['binary']==build['desktop_clean'],name+' build')
        if name in source:
            verify(v['source']==source[name]['sha256'],name+' input')
        if 'localization'in v:
            t=v['localization']
            verify(v['map_unchanged']and t['valid']==t['loc_rows']<=t['attempted']and t['seen']==v['received'],name+' matching')
            checks+=1
    verify(checks==8,'offline recordings')
def field():
    cases=data('data/timing.json')['shift']['records']
    y=data('data/no-orientation.json')
    verify(set(y)=={'Clean','P2r0','P6r0','P6r2','P6r3','P2r5'},'fallback cases')
    for name,v in y.items():
        check=cases[name]['M260']
        verify(v['shown']==check['shown']and check['library']==v['library']and v['assisted']==0,name+' no optional input')
    arm=data('data/arm-field.json')
    verify(set(arm)=={'Clean','P2r0','P6r0','P6r2','P6r3','P6r6'},'arm timing')
    for key,v in arm.items():
        verify(v['M260']['library']==data('data/build.json')['arm_library'],key+' ARM build')
        for r in v.values():verify(r['shown']==cases[key]['M260']['shown']and r['source']==cases[key]['M260']['source'],key+' timing')
    app=data('data/native.json')
    for name,trial in [('field','Clean'),('drop2','P2r0'),('drop6','P6r0')]:
        native=app[name]
        ref=cases[trial]['M260']
        verify(native['received']==ref['shown'],trial+' physical counts')
        for what in ('map','index'):
            verify(native['compared_to_window'][what]==(ref[what]==native[what]),trial+' physical output')
def live():
    runs=data('data/live.json')
    verify({'JanLibraryLive','JanFieldLive','JanDrop2','JanDrop6'}<=set(runs),'online test set')
    for label,d in runs.items():
        native=data('data/native.json')[d['bag']]
        c=d['cadence'];r=d['slam']
        verify(d['source']==native['source']and d['library']==native['binary']and r['sent']==native['received'],label+' input')
        verify(r['complete_processing']==(r['sent']==r['received']==r['worker'] and r['queued_loss']==0),label+' counts')
        verify(c['counts'][-1][1:]==[*r['received'],r['updates']]and r['save_result']==0 and r['speed_factor']==1.,label+' completion')
        verify(d['to_offline']['same_map']==(native['map']==r['pcd_sha'])and d['to_offline']['same_index']==(native['index']==r['places_sha']),label+' output')
        if 'loc'in d:verify(d['unchanged']and d['loc']['sent']==r['sent'],label+' reload')
        print(label,'sent',r['sent'],'processed',r['worker'],'evicted',r['queued_loss'])
if __name__=='__main__':
    files();timed();signals();mapping();field();live()
    print('Summary checks passed. Independent hardware verification is still required.')
