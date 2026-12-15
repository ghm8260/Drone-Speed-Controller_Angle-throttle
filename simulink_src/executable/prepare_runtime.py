#!/usr/bin/env python3
"""Export YAML and the actual ROS adapter's config conversion for Simulink."""
from pathlib import Path
import json, re, hashlib, subprocess, yaml
ROOT=Path(__file__).resolve().parents[2]
D=Path(__file__).resolve().parent
v=yaml.safe_load((ROOT/'config/controller.yaml').read_text())['velocity_offboard']['ros__parameters']
keys=list(v)
node=(ROOT/'verification/aero_support25/ros2/velocity_offboard/src/node.cpp').read_text()
start=node.index('        ta::Config c;')
end=node.index('        actuator_feedback_required_',start)
conversion=node[start:end]
header = """#pragma once
#include <map>
#include <string>
#include <stdexcept>
#include "aero_thrust_altitude_controller.hpp"
namespace ta=thrust_altitude;
struct SimProfile {
 const double* values;
 inline double number(const std::string& key,double) const {
  static const std::map<std::string,int> index={
""" + ',\n'.join('{"%s",%d}'%(k,i) for i,k in enumerate(keys)) + """
  };
  return values[index.at(key)];
 }
 template<class T> T parameter(const std::string& key,T) const {return static_cast<T>(number(key,0));}
 ta::FlightConfig config() const {
""" + conversion + """
 return fc;
 }
};
constexpr int CONFIG_COUNT=%d;
"""%len(keys)
(D/'generated_config.hpp').write_text(header)
# Stable, explicitly documented vector interface. Numbers below are MATLAB 1-based.
fields=['vertical_speed_sp','acceleration_up_sp','vertical_thrust_needed','compensated_collective','transition_fraction','angle_or_thrust_limited','progress_paused',
'horizontal_disturbance_mps2','aero_up_N','ct_ratio','force_error_mps2','requested_pitch_rad',
'acceleration_limited','equilibrium_limited','handover_ready','speed_priority_active','recovery_requested',
'braking_floor','braking_authority_scale','motor_min','attitude_error_rad','dob_frozen','coordination_limited','coordination_scale',
'predicted_transition_height_error','modeled_collective','descent_allowed','distance_recovery_requested','planned_recovery_requested',
'predicted_speed_gain_mps','remaining_distance_m','stopping_distance_m','tracking_lag_s','stopping_extra_m','recovery_stop_time_s',
'height_budget_remaining_m','predicted_height_excursion_m','vertical_disturbance_mps2']
names=['qw','qx','qy','qz','thrust_x','thrust_y','thrust_z','valid','phase','error']+fields
pack='#pragma once\n#include "aero_thrust_altitude_controller.hpp"\nconstexpr int OUTPUT_COUNT=%d;\ninline void pack(const thrust_altitude::FlightOutput& o,double* y){\n'%len(names)
pack+='for(int i=0;i<4;++i)y[i]=o.q_d[i];for(int i=0;i<3;++i)y[4+i]=o.thrust_body[i];y[7]=o.valid;y[8]=int(o.phase);y[9]=int(o.error);\n'
pack+=''.join('y[%d]=o.%s;\n'%(i+10,k) for i,k in enumerate(fields))+'}\n'
(D/'generated_output.hpp').write_text(pack)
sources=['config/controller.yaml','verification/aero_support25/controller/aero_thrust_altitude_controller.hpp','verification/aero_support25/controller/thrust_altitude_controller.hpp','verification/aero_support25/ros2/velocity_offboard/src/node.cpp']
data={'config_names':keys,'config_values':[float(v[k]) for k in keys],
      'output_names':names,'output_index':{k:i+1 for i,k in enumerate(names)},
      'state_names':['time_s','sample_time_s','height_m','vertical_speed_mps','qw','qx','qy','qz','estimate_valid','vn','ve','vd','forward_distance_m','actuator_feedback_valid','torque_achieved','wx','wy','wz','motor1','motor2','motor3','motor4'],
      'source_hashes':{f:hashlib.sha256((ROOT/f).read_bytes()).hexdigest() for f in sources},
      'git_commit':subprocess.check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True).strip()}
(D/'runtime_profile.json').write_text(json.dumps(data,indent=2,ensure_ascii=False)+'\n')
(D/'config_values.txt').write_text(' '.join(format(float(v[k]),'.17g') for k in keys)+'\n')
print('Exported',len(keys),'YAML parameters and',len(names),'controller outputs.')
