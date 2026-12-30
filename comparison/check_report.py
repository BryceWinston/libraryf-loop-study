"""Check the aggregate dossier without a compiler, network or raw dataset."""
import csv,json,math,hashlib
from pathlib import Path
here=Path(__file__).resolve().parent
def read(name):
    return json.loads((here/'evidence'/name).read_bytes())
def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()
def require(x,msg):
    if not x:raise ValueError(msg)
def main():
    checksum=here/'SHA256SUMS'
    seen=set()
    for line in checksum.read_text(encoding='utf8').splitlines():
        digest,rel=line.split('  ',1);path=here/rel
        require(not path.is_symlink()and path.resolve().is_relative_to(here)and path.is_file(),rel)
        require(sha(path)==digest and rel not in seen,rel)
        seen.add(rel)
    require({'evidence/replay.csv','evidence/pairReg31A.json','evidence/pairRead31A.json','layer.patch','create_kit.py','check_report.py'}<=seen,'manifest incomplete')
    a=read('pairRead31A.json');b=read('pairReg31A.json')
    require(a['config_sha256']==b['config_digest']==sha(here.parent/'library-compare.json'),'measurement parameters')
    require(a['input_sha256']==b['input_digest'],'raw input mismatch')
    data=list(csv.DictReader((here/'evidence'/'replay.csv').open(encoding='utf8')))
    ref={**json.loads((here.parent/'inputs.json').read_bytes()),**json.loads((here.parent/'surface/extra-inputs.json').read_bytes())}
    require(len(data)==6 and {r['scene']for r in data}==set(ref),'missing recording')
    for r in data:
        key=r['scene'];info=ref[key]
        require(r['input_sha256']==info['sha256'],key)
        require(sorted([int(r['lidar']),int(r['imu'])])==sorted(v for k,v in info['counts'].items()if k!='/tf'),key+' counts')
        require(r['map_unchanged']=='True' and int(r['valid'])==int(r['attempted'])>0 and 0<float(r['max_gap_s'])<=1.,key+' continuity')
    print('Verified',len(seen),'checksums and',sum(int(r['valid'])for r in data),'same-recording poses')
    rows=next(t['records']for t in b['diagnostics']if t['axes']==3)
    require(set(rows)=={'LibraryAX','LibraryGradeX','LibraryPeerX10','LibraryPair31'},'wrong labels')
    profile=read('heightSliceB.json')
    require(profile['source']==sha(here/'evidence/pairReg31A.json'),'profile input')
    require(profile['windows_s']==a['setup']['windows_s'] and profile['axis']=='x','profile windows')
    require(profile['fixed_range_m']==[1.5,2.25] and len(profile['edges_m'])==23,'strip selection')
    require(all(abs(v-(-1.5+.75*i))<1.e-10 for i,v in enumerate(profile['edges_m'])),'strip edge')
    def quant(row,p):
        j=p*(len(row)-1)
        l=int(j)
        return row[l]+(j-l)*(row[min(l+1,len(row)-1)]-row[l])
    for name,r in rows.items():
        entry=profile['entries'][name]
        values=entry['sorted_delta_m']
        require(values==sorted(values) and len(values)==profile['cells']==410,name+' empirical cdf')
        require(all(math.isfinite(z) and z>=0 for z in values),name+' elevations')
        require(sum(z<=.05 for z in values)==entry['below_5_cm'],name+' cell count')
        first,second=entry['low_m']
        require(len(first)==len(second)==22 and all(n>=8 for part in entry['observations'] for n in part),name+' strip support')
        strip=sorted(abs(x-y)for x,y in zip(first,second))
        require(all(gap in values for gap in strip),name+' strip membership')
        require(abs(quant(strip,.9)-entry['slice_p90_m'])<1.e-8,name+' strip p90')
        for pos,field in ((.5,'p50_m'),(.90,'p90_m'),(.99,'p99_m')):
            require(abs(quant(values,pos)-entry[field])<1.e-8,name+' '+field)
        p=r['band'][0];v=r['scale']['0.75'];h=v['common']['low_height_abs_m']
        require(abs(h['p90']-entry['p90_m'])<1.e-8,name+' full p90')
        require(p['valid']and p['z_m']==[2,14]and v['valid']and h['count']==410,name+' support')
        require(abs(max(abs(x-90)for x in p['angles_deg'])-p['largest_angle_error'])<1.e-6,name+' angles')
        require(abs(max(p['lengths_m'])/min(p['lengths_m'])-p['length_ratio'])<1.e-6,name+' side ratio')
        require(all(math.isfinite(z)for z in r['shift']),name+' registration')
        print(name,'corner (degrees)',round(p['largest_angle_error'],4),'ratio',round(p['length_ratio'],4),'bend P90 (cm)',round(100*h['p90'],3))
    require(next(r for r in data if r['scene']=='library')['points_sha256']==a['results']['LibraryPair31']['outline']['points_sha256'],'map data mismatch')
if __name__=='__main__':main()
