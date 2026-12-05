"""Verify the frozen SITL archive; optional extraction stays inside this project."""
from pathlib import Path
import argparse,hashlib,json,tarfile,shutil
ROOT=Path(__file__).resolve().parents[1]
BASE=ROOT/'baselines/sitl-2026-12-05'
def sha(path):
 h=hashlib.sha256()
 with path.open('rb') as stream:
  for chunk in iter(lambda:stream.read(1024*1024),b''):h.update(chunk)
 return h.hexdigest()
def main():
 parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--extract',action='store_true');args=parser.parse_args()
 entries=json.loads((BASE/'SHA256SUMS.json').read_text())
 for rel,want in entries.items():
  path=(BASE/rel).resolve()
  assert path.is_relative_to(BASE.resolve()) and sha(path)==want,rel
 print('PASS:',len(entries),'frozen files verified')
 if not args.extract:return
 for filename,dirname in [('tracking-model.tar.gz','model'),('measured-flight.tar.gz','flight')]:
  destination=(ROOT/'.baseline_restore'/dirname).resolve()
  assert destination.is_relative_to(ROOT.resolve())
  with tarfile.open(BASE/filename,'r:gz') as archive:
   for item in archive.getmembers():
    target=(destination/item.name).resolve()
    if not target.is_relative_to(destination) or not item.isfile():raise ValueError('Unsafe archive member: '+item.name)
    source=archive.extractfile(item);assert source
    if target.exists():
     expected=hashlib.sha256(source.read()).hexdigest()
     if sha(target)!=expected:raise ValueError('Existing file differs: '+str(target))
     continue
    target.parent.mkdir(parents=True,exist_ok=True)
    with target.open('xb') as stream:shutil.copyfileobj(source,stream)
  print('Restored:',destination)
if __name__=='__main__':main()
