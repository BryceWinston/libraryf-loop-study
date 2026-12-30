"""Reproduce a four-way measurement kit alongside a fresh, unedited checkout.
Run this script from the comparison directory in the publication tree.
"""
from pathlib import Path as P
import sys,hashlib,re,json,shutil,subprocess
HERE=P(__file__).resolve().parent
def replace(s,a,b):
    if s.count(a)!=1:raise ValueError(a[:112])
    return s.replace(a,b)
def main(target):
    assert __debug__
    p=P(target).resolve();assert not p.exists()
    parent=HERE.parent
    source=parent/'surface'/'assemble.py'
    assert source.exists()
    subprocess.run([sys.executable,'-B',str(source),str(p)],check=True)
    fn=p/'tools/replay.py';s=fn.read_text(encoding='utf8')
    s=replace(s,"    kind=a.bag;revision=int(a.build=='candidate')","""    kind=a.bag;revision=int(a.build=='candidate')
    paired=a.build in ('peer','paired')""")
    s=replace(s,'    label=LABELS[kind][revision]',"""    label=LABELS[kind][revision]
    if kind=='library'and revision:label='LibraryGradeX'
    if paired:
        label={'library':'Library','office':'Office','grass2':'Grass','building2':'BuildingTwo',
               'building1':'BuildingOne','building3':'Mid'}[kind]+('PeerX10'if a.build=='peer'else 'Pair31')""")
    s=replace(s,"choices=['original','candidate']","choices=['original','candidate','peer','paired']")
    compile(s,'replay.py','exec');fn.write_text(s,encoding='utf8',newline='\n')
    for fn in ('score_four.py','draw_four.py','density_grid.py'):
        f=HERE/fn
        compile(f.read_bytes(),fn,'exec')
        shutil.copy2(f,p/'tools'/fn)
    shutil.copy2(HERE/'layer.patch',p/'layer.patch')
    files=sorted(f for f in p.rglob('*')if f.is_file()and f.name!='SHA256SUMS')
    (p/'SHA256SUMS').write_text(''.join(hashlib.sha256(f.read_bytes()).hexdigest()+'  '+f.relative_to(p).as_posix()+'\n'for f in files),encoding='utf8',newline='\n')
    print('Prepared comparison',len(files),'files')
if __name__=='__main__':main(sys.argv[1])
