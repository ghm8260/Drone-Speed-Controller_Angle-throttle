from pathlib import Path
import sys, numpy as np, json
from pyulog import ULog
d=Path(__file__).resolve().parent
r=d.parents[1]/'sitl/runs'/d.name
path=next((r/'log').glob('*/03_37_36.ulg'))
topics='vehicle_local_position_groundtruth vehicle_local_position vehicle_status vehicle_land_detected vehicle_attitude vehicle_attitude_setpoint vehicle_command vehicle_command_ack battery_status failsafe_flags input_rc manual_control_switches event vehicle_global_position vehicle_local_position_setpoint vehicle_thrust_setpoint vehicle_angular_velocity actuator_motors vehicle_control_mode home_position rtl_time_estimate rtl_status timesync_status trajectory_setpoint'.split()
u=ULog(str(path),message_name_filter_list=topics)
print(u.start_timestamp,u.last_timestamp,len(u.dropouts))
p={k:v for k,v in u.initial_parameters.items() if any(s in k for s in ['BAT','RTL','COM_FAIL','COM_FLT','COM_LOW','RC_LOSS','COM_RCL','COM_OBC','NAV_DLL','GF_','COM_DL_LOSS','COM_OF_LOSS','DL_LOSS','COM_ACT','COM_POS','COM_DISARM'])}
print(p, u.changed_parameters[-15:])
(d/'params.json').write_text(json.dumps(dict(initial=p,changed=u.changed_parameters,dropouts=[a.duration for a in u.dropouts]),default=str))
for m in u.logged_messages[-25:]: print(m.timestamp*1e-6,m.message)
for t in u.data_list:
 x=t.data
 z=x['timestamp']*1e-6
 if not len(z):continue
 i=z>min(8300,z[-1]-140)
 print(t.name,t.multi_id,len(z),z[0],z[-1],i.sum())
 np.savez(d/(t.name+str(t.multi_id)),**{k:v[i] for k,v in x.items()})
