#!/usr/bin/env python3
"""Create an isolated half-normal-drag SITL run. Does not launch or arm."""
from pathlib import Path
import sys,json,hashlib,shutil,subprocess
HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[1]
sys.path.insert(0,str(ROOT/'sitl'))
import prepare
from validate_aero_profile import validate
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def main():
    # An active Gazebo instance must not be attached to the new run.
    processes=subprocess.run(['ps','-eo','comm,args'],capture_output=True,text=True,check=True).stdout
    if any(('gz sim' in line or 'gz-sim-server' in line) for line in processes.splitlines()):
        raise RuntimeError('Stop existing Gazebo before preparing the experiment')
    manifest=json.loads((HERE/'source_manifest.json').read_text())
    for name,expected in manifest.items():
        if sha(ROOT/name)!=expected:raise RuntimeError('Baseline changed; regenerate/review experiment: '+name)
    validate(HERE/'t022_half_normal.sdf',HERE/'t022_half_normal.yaml')
    prepare.prepare() # fresh normal snapshot, with existing PX4/process/interface guards
    run=Path((ROOT/'sitl/latest_run.txt').read_text().strip())
    assert run.parent==ROOT/'sitl/runs'
    report=json.loads((run/'manifest.json').read_text())
    # Until both the snapshot and hashes are finalized, run.sh verification rejects it.
    shutil.copy2(HERE/'t022_half_normal.sdf',run/'simulation/t022/model.sdf')
    shutil.copy2(HERE/'t022_half_normal.yaml',run/'controller.yaml')
    validate(run/'simulation/t022/model.sdf',run/'controller.yaml')
    for relative in ['simulation/t022/model.sdf','controller.yaml']:
        report['files'][relative]=sha(run/relative)
    report['experiment']={
      'name':'half_normal_drag','body_cda_xy_m2':.095,'body_cda_z_m2':.0215,
      'rotor_drag_coefficient':.0000403214,'target_collective':.83,
      'controller_coefficients':'matched to modified model',
      'scope':'unidentified sensitivity model; offline preparation only',
      'baseline_source_model':report['source_model']}
    report['source_model']=str(HERE/'t022_half_normal.sdf')
    tmp=run/'manifest.json.tmp';tmp.write_text(json.dumps(report,indent=2));tmp.replace(run/'manifest.json')
    prepare.verify()
    print('EXPERIMENT ready; no processes launched:',run)
if __name__=='__main__':main()
