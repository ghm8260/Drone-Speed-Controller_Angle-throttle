from pathlib import Path
import json,numpy as np,xml.etree.ElementTree as ET
from pyulog import ULog
ROOT=Path(__file__).resolve().parents[3];OUT=Path(__file__).resolve().parent
def stats(x):return {'min':float(np.min(x)),'mean':float(np.mean(x)),'max':float(np.max(x))}
def mat(d,keys):return np.column_stack([d[k] for k in keys])
def analyze(runname):
 run=ROOT/'sitl/runs'/runname;summary=json.loads((run/'analysis_offboard/summary.json').read_text())
 start=summary['px4_start_s'];end=summary['px4_end_s'];rec=start+summary['recovery_start_s']
 model=ET.parse(run/'simulation/t022/model.sdf').getroot().find('model')
 sched=next(x for x in model.findall('plugin') if 'ThrottleScheduler' in x.get('name',''))
 wmax=float(sched.findtext('max_rot_velocity'));k=float(sched.findtext('motor_constant'))
 tmax=float(sched.findtext('mass'))*float(sched.findtext('gravity'))/(4*float(sched.findtext('hover_thrust')))
 cap=float(sched.findtext('collective_headroom_ratio'))
 u=ULog(summary['ulog'],message_name_filter_list=['actuator_motors','control_allocator_status','vehicle_angular_velocity','vehicle_rates_setpoint','vehicle_attitude'])
 datasets={x.name:x.data for x in u.data_list if x.multi_id==0}
 sc=np.genfromtxt(run/'dynamics/T022_0_scheduler.csv',delimiter=',',names=True)
 body=np.genfromtxt(run/'dynamics/T022_0_body_drag.csv',delimiter=',',names=True)
 motors=[np.genfromtxt(run/f'dynamics/T022_0_motor{i}.csv',delimiter=',',names=True) for i in range(4)]
 t=sc['sim_s'];raw=np.clip(mat(sc,[f'raw{i}' for i in range(4)])/wmax,0,1)
 pre=mat(sc,[f'pre_j{i}_rad_s' for i in range(4)])
 post=mat(sc,[f'post_j{i}_rad_s' for i in range(4)])
 final=mat(sc,[f'output{i}_rad_s' for i in range(4)])
 prec=pre**2*k/tmax
 dd=(prec-prec.mean(axis=1)[:,None])-(raw-raw.mean(axis=1)[:,None])
 meanloss=raw.mean(axis=1)-prec.mean(axis=1)
 am=datasets['actuator_motors'];mt=am['timestamp']*1e-6;ac=mat(am,[f'control[{i}]' for i in range(4)])
 ca=datasets['control_allocator_status'];ct=ca['timestamp']*1e-6;saturation=mat(ca,[f'actuator_saturation[{i}]' for i in range(4)])
 att=datasets['vehicle_attitude'];q=mat(att,[f'q[{i}]' for i in range(4)]);at=att['timestamp']*1e-6
 yaw=np.unwrap(np.arctan2(2*(q[:,0]*q[:,3]+q[:,1]*q[:,2]),1-2*(q[:,2]**2+q[:,3]**2)))
 heading=np.interp(start,at,yaw);forward=np.array([np.sin(heading),np.cos(heading),0])
 thrust=np.zeros((len(t),3));drag=np.zeros_like(thrust);actualT=np.zeros(len(t))
 for m in motors:
  for j,c in enumerate('xyz'):
   thrust[:,j]+=np.interp(t,m['sim_s'],m[f'thrust_world_{c}_N'])
   drag[:,j]+=np.interp(t,m['sim_s'],m[f'rotor_drag_world_{c}_N'])
  actualT+=np.interp(t,m['sim_s'],m['thrust_N'])
 for j,c in enumerate('xyz'):drag[:,j]+=np.interp(t,body['sim_s'],body[f'f{c}_world_N'])
 rr=datasets['vehicle_rates_setpoint'];rt=rr['timestamp']*1e-6
 av=datasets['vehicle_angular_velocity'];vt=av['timestamp']*1e-6
 rateerr=mat(av,[f'xyz[{i}]' for i in range(3)])-np.column_stack([np.interp(vt,rt,rr[k]) for k in ['roll','pitch','yaw']])
 report={'run':runname,'target':summary['target_collective'],'parameters':{k:u.initial_parameters[k] for k in ['CA_METHOD','MC_AIRMODE','THR_MDL_FAC']},'segments':{}}
 for name,lo,hi in [('active',start,rec),('steady',start+30,start+39),('recovery',rec,end)]:
  sm=(t>=lo)&(t<hi);mm=(mt>=lo)&(mt<hi);cm=(ct>=lo)&(ct<hi);vm=(vt>=lo)&(vt<hi)
  report['segments'][name]={
   'motor_command_min_each':ac[mm].min(axis=0).tolist(),'motor_command_max_each':ac[mm].max(axis=0).tolist(),
   'minimum_upper_command_headroom_each':(1-ac[mm].max(axis=0)).tolist(),
   'max_differential_from_mean_each':np.max(np.abs(ac[mm]-ac[mm].mean(axis=1)[:,None]),axis=0).tolist(),
   'allocator_saturated_rows':int(np.any(saturation[cm]!=0,axis=1).sum()),
   'allocator_torque_not_achieved_rows':int((ca['torque_setpoint_achieved'][cm]==0).sum()),
   'allocator_thrust_not_achieved_rows':int((ca['thrust_setpoint_achieved'][cm]==0).sum()),
   'allocator_max_unallocated_torque':np.max(np.abs(mat(ca,[f'unallocated_torque[{i}]' for i in range(3)])[cm]),axis=0).tolist(),
   'scheduler_old_cap':cap,'scheduler_cap_reached_rows':int((raw[sm].mean(axis=1)>cap).sum()),
   'scheduler_collective_change_max_abs':float(np.max(np.abs(meanloss[sm]))),
   'scheduler_differential_change_max_abs':float(np.max(np.abs(dd[sm]))),
   'ct_ratio':stats(sc['ct_ratio'][sm]),'advance_ratio':stats(sc['J'][sm]),
   'preJ_mean_rpm':stats(pre[sm].mean(axis=1)*60/(2*np.pi)),
   'postJ_effective_mean_rpm':stats(post[sm].mean(axis=1)*60/(2*np.pi)),
   'j_scaling_error_rad_s':float(np.max(np.abs(post[sm]-pre[sm]*np.sqrt(sc['ct_ratio'][sm])[:,None]))),
   'scheduler_slew_change_max_rad_s':float(np.max(np.abs(final[sm]-post[sm]))),
   'static_reference_thrust_N':stats(np.sum(pre[sm]**2*k,axis=1)),
   'actual_rotor_thrust_N':stats(actualT[sm]),
   'horizontal_thrust_N':stats(thrust[sm]@forward),'horizontal_drag_N':stats(drag[sm]@forward),
   'horizontal_net_N':stats((thrust[sm]+drag[sm])@forward),
   'vertical_thrust_up_N':stats(thrust[sm,2]),'vertical_aero_up_N':stats(drag[sm,2]),
   'rate_error_rms_deg_s':(np.sqrt(np.mean(rateerr[vm]**2,axis=0))*180/np.pi).tolist(),
   'rate_error_max_abs_deg_s':(np.max(np.abs(rateerr[vm]),axis=0)*180/np.pi).tolist()
  }
 # Replay current allocation inputs under a new cap: does not predict a new flight.
 mean85=np.minimum(raw.mean(axis=1),.85)
 replay85=raw-raw.mean(axis=1)[:,None]+mean85[:,None]
 assert np.min(replay85)>=-1e-9 and np.max(replay85)<=1+1e-9
 sm=(t>=start)&(t<end)
 report['cap85_input_replay']={'max_mean':float(replay85[sm].mean(axis=1).max()),
 'max_motor_command':float(replay85[sm].max()),
 'differential_preservation_error':float(np.max(np.abs((replay85[sm]-replay85[sm].mean(axis=1)[:,None])-(raw[sm]-raw[sm].mean(axis=1)[:,None])))),
 'scope':'Recorded inputs replay only; not new closed-loop flight or disturbance robustness proof.'}
 return report
reports=[analyze(x) for x in ['20261204T155036319138Z','20261204T161103545414Z']]
(OUT/'allocation_ct_analysis.json').write_text(json.dumps(reports,indent=2))
for r in reports:
 print('RUN',r['run'],'TARGET',r['target'])
 print(json.dumps(r['segments']['steady'],indent=2))
 print('ACTIVE_MAX_MOTOR',r['segments']['active']['motor_command_max_each'],'ACTIVE_SAT_ROWS',r['segments']['active']['allocator_saturated_rows'])
 print('RECOVERY_SAT_ROWS',r['segments']['recovery']['allocator_saturated_rows'],'REPLAY',r['cap85_input_replay'])
