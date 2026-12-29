"""Recreate the independent replay kit. This uses the earlier public
measurement tools unchanged except for dataset recognition and run names."""
from pathlib import Path
import sys,json,hashlib,shutil
HERE=Path(__file__).resolve().parent
ROOT=HERE.parent
def digest(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def write(target,content):target.write_text(content,encoding='utf8',newline='\n')
def prepare(dst):
    if not __debug__:raise RuntimeError('Keep assertions enabled')
    dst=dst.resolve()
    sys.path.insert(0,str(ROOT/'refinement'))
    import make_kit
    make_kit.prepare(dst)
    shutil.copyfile(HERE/'mapping.patch',dst/'mapping.patch')
    shutil.copyfile(HERE/'slope_synthetic.cpp',dst/'tools/slope_synthetic.cpp')
    shutil.copyfile(HERE/'review.py',dst/'tools/review.py')
    new=json.loads((HERE/'extra-inputs.json').read_bytes())
    original=json.loads((dst/'inputs.json').read_bytes())
    assert not (set(new)&set(original))
    original.update(new)
    write(dst/'inputs.json',json.dumps(original,sort_keys=True,indent=2)+'\n')
    for file in (dst/'tools').glob('*.py'):
        data=file.read_text(encoding='utf8')
        data=data.replace('LibraryN6X','LibraryPriorX').replace('OfficeN6X','OfficePrior').replace('MidNX','MidPrior')
        if file.name=='replay.py':
            choices={k:tuple(r)for k,r in [('grass2',['GrassReference','GrassPrior']),('building2',['BuildingTwoReference','BuildingTwoPrior']),
                ('building1',['BuildingOneReference','BuildingOnePrior']),('road1',['RoadReference','RoadPrior'])]if k in new}
            assert len(choices)==len(new)
            mark='\ndef digest(p):'
            assert data.count(mark)==1 and data.count("kind=='building3'")==2
            data=data.replace(mark,'\nLABELS.update('+repr(choices)+')'+mark)
            data=data.replace("kind=='building3'","kind in "+repr(tuple(sorted(set(new)|{'building3'}))))
        write(file,data)
    checks=sorted(p for p in dst.rglob('*') if p.is_file()and p.name!='SHA256SUMS')
    write(dst/'SHA256SUMS',''.join(digest(p)+'  '+p.relative_to(dst).as_posix()+'\n'for p in checks))
    print(len(checks),'files for',len(original),'datasets')
if __name__=='__main__':prepare(Path(sys.argv[1]))
