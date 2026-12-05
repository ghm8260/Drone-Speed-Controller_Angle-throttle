from pathlib import Path
import hashlib,json,sys,yaml
HERE=Path(__file__).resolve().parent;ROOT=HERE.parents[1]
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def verify():
 for name,expected in json.loads((HERE/'baseline_manifest.json').read_text()).items():
  assert sha(ROOT/name)==expected,'Baseline changed; regenerate experiment: '+name
 sys.path.insert(0,str(ROOT/'sitl'))
 from validate_aero_profile import validate
 validate('/home/ghm8260/tracking/project/simulation/t022/model.sdf',HERE/'ros2/velocity_offboard/config/t022.yaml')
 cfg=yaml.safe_load((HERE/'ros2/velocity_offboard/config/t022.yaml').read_text())['velocity_offboard']['ros__parameters']
 assert cfg['aero_perpendicular_force_scale']==.25 and cfg['target_collective']==.83
 # Scheduler (RPM, CT(J) and physical thrust) source is exactly the original.
 assert sha(HERE/'plugins/ThrottleSchedulerPX4.cc')==sha(ROOT/'sitl/vendor/plugins/ThrottleSchedulerPX4.cc')
 for f in ['AnisotropicDrag','T022MulticopterMotorModel']:
  assert (HERE/'plugin_build'/('lib'+f+'.so')).is_file()
 assert (HERE/'install/velocity_offboard/lib/velocity_offboard/controller').is_file()
 print('Verified: original model/controller/plugin sources preserved; support25 experiment built.')
if __name__=='__main__':verify()
