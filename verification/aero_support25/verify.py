from pathlib import Path
import hashlib,json,sys,yaml
HERE=Path(__file__).resolve().parent;ROOT=HERE.parents[1]
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def verify(config_path=None):
 sys.path.insert(0,str(ROOT/'sitl'))
 from controller_config import load
 config_path,document=load(config_path)
 for name,expected in json.loads((HERE/'baseline_manifest.json').read_text()).items():
  assert sha(ROOT/name)==expected,'Baseline changed; regenerate experiment: '+name
 sys.path.insert(0,str(ROOT/'sitl'))
 from validate_aero_profile import validate
 validate('/home/ghm8260/tracking/project/simulation/t022/model.sdf',config_path)
 cfg=document['velocity_offboard']['ros__parameters']
 metadata=json.loads((ROOT/'../PX4-Autopilot/build/px4_sitl_default/parameters.json').resolve().read_text())
 params={x['name']:x for x in metadata['parameters']}
 assert float(params['FD_FAIL_P']['min'])<=80<=float(params['FD_FAIL_P']['max'])
 assert float(params['FD_FAIL_P_TTRI']['min'])<=.3<=float(params['FD_FAIL_P_TTRI']['max'])
 # Scheduler differs only by the explicit collective cap; physical mapping and CT(J) unchanged.
 original=(ROOT/'sitl/vendor/plugins/ThrottleSchedulerPX4.cc').read_text()
 cap_patch='\n  // CAP80_OVERLAY: preserve original SDF, CT(J), motor mapping and individual motor limit.\n  this->collectiveHeadroomRatio = std::min(this->collectiveHeadroomRatio, 0.80);'
 assert (HERE/'plugins/ThrottleSchedulerPX4.cc').read_text().replace(cap_patch,'')==original
 assert cfg['aero_perpendicular_force_scale']==.25
 for f in ['AnisotropicDrag','T022MulticopterMotorModel','ThrottleSchedulerPX4']:
  assert (HERE/'plugin_build'/('lib'+f+'.so')).is_file()
 assert (HERE/'install/velocity_offboard/lib/velocity_offboard/controller').is_file()
 print('Verified: original model/controller/plugin sources preserved; support25 experiment built.')
if __name__=='__main__':verify()
