#!/usr/bin/env python3
"""Prepare original T022 SDF with isolated support25 force plugins/controller; no launch."""
from pathlib import Path
import sys,json,hashlib,shutil,subprocess,importlib.util,math,re,argparse,yaml
HERE=Path(__file__).resolve().parent;ROOT=HERE.parents[1]
sys.path.insert(0,str(ROOT/'sitl'))
# Explicit path import: this script is also named prepare.py.
spec=importlib.util.spec_from_file_location('velocity_baseline_prepare',ROOT/'sitl/prepare.py')
base=importlib.util.module_from_spec(spec);spec.loader.exec_module(base)
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def main(distance_m=None,config_path=None):
 distance_override=distance_m is not None
 from controller_config import load
 source_config,document=load(config_path,distance_m)
 cfg=document['velocity_offboard']['ros__parameters']
 config_text=yaml.safe_dump(document,sort_keys=False)
 distance_m=cfg['forward_distance_limit_m']
 spec=importlib.util.spec_from_file_location('support25_verify',HERE/'verify.py')
 ver=importlib.util.module_from_spec(spec);spec.loader.exec_module(ver);ver.verify(source_config)
 procs=subprocess.run(['ps','-eo','comm,args'],capture_output=True,text=True,check=True).stdout
 if any('gz sim' in l or 'gz-sim-server' in l for l in procs.splitlines()):
  raise RuntimeError('Stop existing Gazebo before preparing a new experiment')
 dds=base.PX4/'src/modules/uxrce_dds_client/dds_topics.yaml'
 if cfg['braking_coordination_enabled']:
  content=dds.read_text()
  for topic in ['vehicle_angular_velocity','actuator_motors','control_allocator_status']:
   assert '\n  - topic: /fmu/out/'+topic+'\n' in content,'Missing actuator DDS publication: '+topic
 if cfg['capture_hover_collective']:
  assert '\n  - topic: /fmu/out/vehicle_attitude_setpoint\n' in dds.read_text(),'Missing PX4 Hold collective DDS publication; rebuild PX4'
 base.prepare()
 run=Path((ROOT/'sitl/latest_run.txt').read_text().strip())
 assert run.parent==ROOT/'sitl/runs'
 report=json.loads((run/'manifest.json').read_text())
 replacements={
  'controller':HERE/'install/velocity_offboard/lib/velocity_offboard/controller',
  'controller.yaml':source_config,
  'node.cpp':HERE/'ros2/velocity_offboard/src/node.cpp',
  'aero_thrust_altitude_controller.hpp':HERE/'controller/aero_thrust_altitude_controller.hpp',
  'thrust_altitude_controller.hpp':HERE/'controller/thrust_altitude_controller.hpp',
  'hover_capture.hpp':HERE/'controller/hover_capture.hpp',
  **{name:HERE/'controller'/name for name in (
      'aero_forces.hpp','propulsion_lut.hpp','adaptive_force_estimator.hpp','feedback.hpp')},
 }
 for name in ['AnisotropicDrag','T022MulticopterMotorModel','ThrottleSchedulerPX4']:
  replacements['plugins/lib'+name+'.so']=HERE/'plugin_build'/('lib'+name+'.so')
 # Preserve both original source and exact experiment patch sources for this run.
 for src in (HERE/'plugins').iterdir():
  if src.is_file():replacements['support25_sources/'+src.name]=src
 for relative,source in replacements.items():
  target=run/relative;target.parent.mkdir(parents=True,exist_ok=True)
  shutil.copy2(source,target);report['files'][relative]=sha(target)
 (run/'controller.yaml').write_text(config_text)
 report['files']['controller.yaml']=sha(run/'controller.yaml')
 assert sha(run/'simulation/t022/model.sdf')==sha(Path(report['source_model']))
 # Change only this experiment's fresh PX4 airframe defaults.
 # Keep pitch detection active and its original 0.3 s trigger delay.
 airframe=run/'etc/init.d-posix/airframes/4071_gz_velocity_t022'
 airframe.write_text(airframe.read_text()+'\n# support25 high-speed envelope\nparam set-default FD_FAIL_P 80\nparam set-default FD_FAIL_P_TTRI 0.3\n')
 if cfg['rc_switch_entry_enabled']:
  rc_params=dict(COM_RC_IN_MODE=0,RC_MAP_ROLL=1,RC_MAP_PITCH=2,RC_MAP_THROTTLE=3,RC_MAP_YAW=4,
                 RC_MAP_FLTMODE=5,COM_FLTMODE1=4,RC_MAP_OFFB_SW=int(cfg['rc_switch_channel']),RC_OFFB_TH=.75,RC_CHAN_CNT=8)
  for i in range(1,9):rc_params.update({f'RC{i}_MIN':1000,f'RC{i}_MAX':2000,f'RC{i}_TRIM':1500,f'RC{i}_REV':1})
  airframe.write_text(airframe.read_text()+''.join(f'param set {k} {v}\n' for k,v in rc_params.items()))
  mav=run/'etc/init.d-posix/px4-rc.mavlink'
  mav.write_text(mav.read_text()+'\nmavlink start -u 14680 -o 14681 -t 127.0.0.1 -m onboard -r 50000\n')
  report['files'][str(mav.relative_to(run))]=sha(mav)
  report['parameters'].update(rc_params)
 report['parameters'].update(FD_FAIL_P=80,FD_FAIL_P_TTRI=.3)
 report['files'][str(airframe.relative_to(run))]=sha(airframe)
 report['experiment']={
  'transition_stage':2,'thrust_predictor':'AMAX_2D_LUT','adaptive_force_feedback':True,
  'name':'support25','perpendicular_force_scale':.25,
  'parallel_air_resistance':'unchanged at the same local air velocity/state',
  'original_t022_sdf_sha256':sha(run/'simulation/t022/model.sdf'),
  'propulsion_scheduler':'original CT(J)/motor mapping; collective-only cap85 overlay',
  'target_collective':cfg['target_collective'],'collective_limit':cfg['thrust_max'],'scheduler_collective_limit':.85,'capture_height_on_start':cfg['capture_height_on_start'],'speed_priority':cfg['speed_priority_enabled'],'height_recovery_m':cfg['recovery_height_trigger_m'],'height_stop_m':cfg['maximum_height_error_m'],'forward_distance_limit_m':float(distance_m),'distance_origin':'position and heading captured on confirmed RC Offboard entry (service mode: on enable)','efficiency_gate':cfg['speed_efficiency_gate'],'transition_s':cfg['transition_duration_s'],'recovery_deceleration_mps2':cfg['recovery_deceleration_mps2'],'distance_braking_deceleration_mps2':cfg['distance_braking_deceleration_mps2'],'controller_force_scale':.25,
  'pitch_detector_limit_deg':80,'pitch_detector_trigger_s':.3,
  'scope':'offline preparation only; no flight, synthetic force sensitivity overlay'}
 report['experiment']['distance_tracking_guard']=cfg['distance_tracking_guard']
 for key in ['planned_brake_distance_m','recovery_thrust_slew_per_s','recovery_attitude_rate_deg_s','recovery_tracking_time_s','recovery_lead_max',
             'coordinated_transition_enabled','vertical_dob_enabled','coordination_preview_s','coordination_horizon_s',
             'coordination_height_guard_m','coordination_vertical_guard_mps','coordination_attitude_tau_min_s',
             'vertical_dob_tau_s','vertical_dob_motor_tau_s','vertical_integral_leak_tau_s',
             'attitude_rate_deg_s','thrust_slew_per_s',
             'braking_coordination_enabled','braking_thrust_coordination_enabled','braking_thrust_horizon_s','braking_velocity_preview_s','braking_floor_collective','braking_motor_margin','braking_motor_preview_s']:
  report['experiment'][key]=cfg[key]
 if cfg['braking_coordination_enabled']:
  target=run/'dds_topics.yaml';shutil.copy2(dds,target);report['files']['dds_topics.yaml']=sha(target)
 report['controller_config']={'source':str(source_config),'source_sha256':sha(source_config),'distance_cli_override_m':distance_m if distance_override else None}
 tmp=run/'manifest.json.tmp';tmp.write_text(json.dumps(report,indent=2));tmp.replace(run/'manifest.json')
 base.verify()
 print('SUPPORT25 ready: original T022 SDF, 25% perpendicular aerodynamic force, unchanged parallel resistance.')
 print(f"Stage: collective={cfg['target_collective']:.2f}, cap={cfg['thrust_max']:.2f}, height_capture={cfg['capture_height_on_start']}, recovery={cfg['recovery_height_trigger_m']:g}m, stop={cfg['maximum_height_error_m']:g}m, planned_brake={cfg['planned_brake_distance_m']:g}m, forward_limit={distance_m:g}m, transition={cfg['transition_duration_s']:g}s")
 print(f"Braking prediction={cfg['distance_braking_deceleration_mps2']:g}m/s2, tracking_guard={cfg['distance_tracking_guard']}, nominal_tracking_lag={cfg['distance_nominal_tracking_lag_s']:g}s")
 print('Controller YAML:',source_config)
 print('No processes launched:',run)
if __name__=='__main__':
 parser=argparse.ArgumentParser(description=__doc__)
 parser.add_argument('--distance-m',type=float,default=None,
                     help='Optional one-run distance override; normally edit config/controller.yaml')
 parser.add_argument('--config',type=Path,default=None)
 args=parser.parse_args()
 main(args.distance_m,args.config)
