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
 for name in ['AnisotropicDrag','T022MulticopterMotorModel','ThrottleSchedulerPX4']:
  replacements['plugins/lib'+name+'.so']=HERE/'plugin_build'/('lib'+name+'.so')
 # Preserve both original source and exact experiment patch sources for this run.
 for src in (HERE/'plugins').iterdir():
  if src.is_file():replacements['support25_sources/'+src.name]=src
 for relative,source in replacements.items():
  target=run/relative;target.parent.mkdir(parents=True,exist_ok=True)
  shutil.copy2(source,target);report['files'][relative]=sha(target)
 assert sha(run/'simulation/t022/model.sdf')==sha(Path(report['source_model']))
 # Change only this experiment's fresh PX4 airframe defaults.
 # Keep pitch detection active and its original 0.3 s trigger delay.
 airframe=run/'etc/init.d-posix/airframes/4071_gz_velocity_t022'
 airframe.write_text(airframe.read_text()+'\n# support25 high-speed envelope\nparam set-default FD_FAIL_P 80\nparam set-default FD_FAIL_P_TTRI 0.3\n')
 report['parameters'].update(FD_FAIL_P=80,FD_FAIL_P_TTRI=.3)
 report['files'][str(airframe.relative_to(run))]=sha(airframe)
 report['experiment']={
  'name':'support25','perpendicular_force_scale':.25,
  'parallel_air_resistance':'unchanged at the same local air velocity/state',
  'original_t022_sdf_sha256':sha(run/'simulation/t022/model.sdf'),
  'propulsion_scheduler':'original CT(J)/motor mapping; collective-only cap80 overlay',
  'target_collective':.80,'collective_limit':.80,'capture_height_on_start':True,'speed_priority':True,'height_recovery_m':10,'height_stop_m':20,'controller_force_scale':.25,
  'pitch_detector_limit_deg':80,'pitch_detector_trigger_s':.3,
  'scope':'offline preparation only; no flight, synthetic force sensitivity overlay'}
 tmp=run/'manifest.json.tmp';tmp.write_text(json.dumps(report,indent=2));tmp.replace(run/'manifest.json')
 base.verify()
 print('SUPPORT25 ready: original T022 SDF, 25% perpendicular aerodynamic force, unchanged parallel resistance.')
 print('Stage: collective=0.80, cap=0.80, height=QGC-captured +/-10m recovery +/-20m stop, transition=10s, FD_FAIL_P=80 deg, FD_FAIL_P_TTRI=0.3 s')
 print('No processes launched:',run)
if __name__=='__main__':main()
