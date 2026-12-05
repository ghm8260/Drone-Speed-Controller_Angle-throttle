#!/usr/bin/env python3
"""Prepare original T022 SDF with isolated support25 force plugins/controller; no launch."""
from pathlib import Path
import sys,json,hashlib,shutil,subprocess,importlib.util
HERE=Path(__file__).resolve().parent;ROOT=HERE.parents[1]
sys.path.insert(0,str(ROOT/'sitl'))
# Explicit path import: this script is also named prepare.py.
spec=importlib.util.spec_from_file_location('velocity_baseline_prepare',ROOT/'sitl/prepare.py')
base=importlib.util.module_from_spec(spec);spec.loader.exec_module(base)
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def main():
 spec=importlib.util.spec_from_file_location('support25_verify',HERE/'verify.py')
 ver=importlib.util.module_from_spec(spec);spec.loader.exec_module(ver);ver.verify()
 procs=subprocess.run(['ps','-eo','comm,args'],capture_output=True,text=True,check=True).stdout
 if any('gz sim' in l or 'gz-sim-server' in l for l in procs.splitlines()):
  raise RuntimeError('Stop existing Gazebo before preparing a new experiment')
 base.prepare()
 run=Path((ROOT/'sitl/latest_run.txt').read_text().strip())
 assert run.parent==ROOT/'sitl/runs'
 report=json.loads((run/'manifest.json').read_text())
 replacements={
  'controller':HERE/'install/velocity_offboard/lib/velocity_offboard/controller',
  'controller.yaml':HERE/'ros2/velocity_offboard/config/t022.yaml',
  'node.cpp':HERE/'ros2/velocity_offboard/src/node.cpp',
  'aero_thrust_altitude_controller.hpp':HERE/'controller/aero_thrust_altitude_controller.hpp',
  'thrust_altitude_controller.hpp':HERE/'controller/thrust_altitude_controller.hpp',
 }
 for name in ['AnisotropicDrag','T022MulticopterMotorModel']:
  replacements['plugins/lib'+name+'.so']=HERE/'plugin_build'/('lib'+name+'.so')
 # Preserve both original source and exact experiment patch sources for this run.
 for src in (HERE/'plugins').iterdir():
  if src.is_file():replacements['support25_sources/'+src.name]=src
 for relative,source in replacements.items():
  target=run/relative;target.parent.mkdir(parents=True,exist_ok=True)
  shutil.copy2(source,target);report['files'][relative]=sha(target)
 assert sha(run/'simulation/t022/model.sdf')==sha(Path(report['source_model']))
 report['experiment']={
  'name':'support25','perpendicular_force_scale':.25,
  'parallel_air_resistance':'unchanged at the same local air velocity/state',
  'original_t022_sdf_sha256':sha(run/'simulation/t022/model.sdf'),
  'propulsion_scheduler':'original unchanged binary',
  'target_collective':.83,'controller_force_scale':.25,
  'scope':'offline preparation only; no flight, synthetic force sensitivity overlay'}
 tmp=run/'manifest.json.tmp';tmp.write_text(json.dumps(report,indent=2));tmp.replace(run/'manifest.json')
 base.verify()
 print('SUPPORT25 ready: original T022 SDF, 25% perpendicular aerodynamic force, unchanged parallel resistance.')
 print('No processes launched:',run)
if __name__=='__main__':main()
