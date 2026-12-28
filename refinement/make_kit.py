"""Assemble the second offline measurement kit in a new directory.
The original submission and source checkouts are never edited.
"""
from pathlib import Path
import sys,shutil,hashlib
HERE=Path(__file__).resolve().parent
BASE=HERE.parent
def digest(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def prepare(dst):
    if not __debug__:raise RuntimeError('Assertions must be enabled')
    dst=dst.resolve()
    dst.mkdir(parents=True,exist_ok=False)
    (dst/'tools').mkdir();(dst/'config').mkdir()
    for file in ['library-compare.json','public-metadata.yaml','inputs.json',
                 'viewsOnly.patch','LICENSE.txt','config/m20-default.yaml','config/mid360.yaml']:
        shutil.copyfile(BASE/file,dst/file)
    shutil.copyfile(HERE/'mapping.patch',dst/'mapping.patch')
    shutil.copyfile(HERE/'m20-optimized.yaml',dst/'config/m20-optimized.yaml')
    for filename in ('views_read.py','visit_metrics.py','replay.py','report.py',
                     'evidence_panels.py','pcd_points.cc','footprint.py','structural_test.cpp'):
        data=(BASE/'tools'/filename).read_text(encoding='utf8')
        # The measurement code is identical. Distinguish outputs by run ID.
        data=data.replace('LibraryKX','LibraryN6X').replace('OfficeKX','OfficeN6X').replace('MidKX','MidNX')
        (dst/'tools'/filename).write_text(data,encoding='utf8',newline='\n')
    for file in ('street_hold.py','guard_probe.cpp'):
        shutil.copyfile(HERE/file,dst/'tools'/file)
    checks=sorted(p for p in dst.rglob('*') if p.is_file())
    with (dst/'SHA256SUMS').open('x',encoding='ascii',newline='\n')as f:
        for p in checks:print(digest(p),p.relative_to(dst).as_posix(),sep='  ',file=f)
    print('Wrote',len(checks),'measurement files')
if __name__=='__main__':prepare(Path(sys.argv[1]))
