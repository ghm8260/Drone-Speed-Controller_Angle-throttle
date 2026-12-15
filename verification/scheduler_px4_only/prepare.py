"""Create a fresh run with only scheduler redistribution switched on/off."""
from pathlib import Path
import sys,subprocess,shutil,json,hashlib,argparse
HERE=Path(__file__).resolve().parent;ROOT=HERE.parents[1]
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def apply_to_run(run,mode='off'):
 assert mode in ('on','off')
 run=Path(run).resolve()
 assert run.parent==(ROOT/'sitl/runs').resolve()
 lib=HERE/'build'/mode/'libThrottleSchedulerPX4.so'
 assert lib.is_file(),'Run python3 verification/scheduler_px4_only/build.py first'
 built=json.loads((HERE/'build_manifest.json').read_text())
 assert all(sha(HERE/'src'/n)==h for n,h in built['sources'].items()),'Scheduler source changed: rebuild'
 assert sha(lib)==built['libraries'][mode],'Scheduler binary changed: rebuild'
 report=json.loads((run/'manifest.json').read_text())
 original=(ROOT/'verification/aero_support25/plugins/ThrottleSchedulerPX4.cc').read_text()
 changed=(HERE/'src/ThrottleSchedulerPX4.cc').read_text()
 assert changed.replace('#if !T022_DISABLE_REDISTRIBUTION\n','').replace('#endif\n','')==original
 target=run/'plugins/libThrottleSchedulerPX4.so';shutil.copy2(lib,target)
 report['files'][str(target.relative_to(run))]=sha(target)
 for n in ['ThrottleSchedulerPX4.cc','ThrottleSchedulerPX4.hh','T022Audit.hh','CMakeLists.txt']:
  target=run/'scheduler_px4_only_sources'/n;target.parent.mkdir(exist_ok=True);shutil.copy2(HERE/'src'/n,target)
  report['files'][str(target.relative_to(run))]=sha(target)
 report['scheduler_allocation_test']={'redistribution_enabled':mode=='on','compile_definition':'T022_DISABLE_REDISTRIBUTION='+str(int(mode=='off')),'physical_model_unchanged':True,'controller_unchanged':True,'collective_cap_unchanged':0.85,'retained':['CT(J)','motor response','thrust mapping','slew limit','individual clipping','collective cap'],'source_baseline_sha256':sha(ROOT/'verification/aero_support25/plugins/ThrottleSchedulerPX4.cc')}
 (run/'manifest.json').write_text(json.dumps(report,indent=2))
 subprocess.run(['python3',str(ROOT/'sitl/prepare.py'),'verify'],check=True)
 print('Scheduler redistribution:',mode,'Run:',run)
 return run
def prepare(mode='off'):
 subprocess.run(['python3',str(ROOT/'sitl/prepare.py'),'prepare','--scheduler-redistribution',mode],check=True)
 return Path((ROOT/'sitl/latest_run.txt').read_text().strip())
if __name__=='__main__':
 parser=argparse.ArgumentParser();parser.add_argument('--mode',choices=['on','off'],default='off');args=parser.parse_args();prepare(args.mode)
