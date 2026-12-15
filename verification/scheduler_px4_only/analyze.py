from pathlib import Path
from pyulog import ULog
import numpy as np,re,json,hashlib,sys

def analyze(run):
 r=Path(run);u=ULog(str(next(r.rglob('*.ulg'))));log=(r/'controller.log').read_text();lines=log.splitlines();ts=u.get_dataset('timesync_status').data
 shift=float(np.median(ts['estimated_offset']))*1e-6
 def event(text):
  l=next(l for l in lines if text in l);return float(re.search(r'\[(\d+\.\d+)\]',l)[1])+shift
 entry=event('RC Offboard entry confirmed');brake=event('Controlled recovery:')
 p=u.get_dataset('vehicle_local_position').data;t=p['timestamp']*1e-6;vs=u.get_dataset('vehicle_status').data;vt=vs['timestamp']*1e-6
 on=vt[vs['nav_state']==14][0];hold=vt[(vt>on)&(vs['nav_state']==4)][0]
 h0,x0,y0,yaw=map(float,re.search(r'captured h=([\d.+-]+) x=([\d.+-]+) y=([\d.+-]+) yaw=([\d.+-]+)',log).groups());h0=float(re.search(r'stage=3 .*?h_ref=([\d.+-]+)',log)[1])
 speed=np.hypot(p['vx'],p['vy']);height=-p['z'];forward=(p['x']-x0)*np.cos(yaw)+(p['y']-y0)*np.sin(yaw);vf=p['vx']*np.cos(yaw)+p['vy']*np.sin(yaw)
 m=t>=on;flight=(t>=on)&(t<hold);acc=(t>=entry)&(t<brake);dec=(t>=brake)&(t<hold);post=t>=hold
 stop_begin=None;stop=None
 for i in np.where(t>=brake)[0]:
  if speed[i]<=.1:
   if stop_begin is None:stop_begin=i
   if t[i]-t[stop_begin]>=1:stop=i;break
  else:stop_begin=None
 def at(v,time):return float(np.interp(time,t,v))
 def rng(v,mask):return [float(np.min(v[mask])),float(np.max(v[mask]))]
 report={'run':str(r),'timestamp_alignment':'ROS event + median ULog timesync offset; brake distance approximate owing to DDS latency and rounded capture origin',
 'reference_height_m':h0,'entry_px4_s':entry,'brake_px4_s':brake,'hold_px4_s':hold,'entry_to_brake_s':brake-entry,'brake_to_hold_s':hold-brake,
 'brake_forward_m_approx':at(forward,brake),'brake_speed_kmh':at(speed,brake)*3.6,'peak_speed_kmh':float(max(speed[m])*3.6),
 'height_delta_all_m':rng(height-h0,m),'height_delta_accel_m':rng(height-h0,acc),'height_delta_brake_m':rng(height-h0,dec),'vertical_speed_flight_mps':rng(-p['vz'],flight),
 'stop_criterion':'horizontal speed <=0.1m/s for >=1s','stopped_forward_m':float(forward[stop]) if stop else None,'brake_to_stop_distance_m':float(forward[stop])-at(forward,brake) if stop else None,
 'hold_forward_m':at(forward,hold),'hold_speed_mps':at(speed,hold),'hold_height_error_m':at(height,hold)-h0,'max_forward_m':float(max(forward[m])),'boundary_margin_m':2000-float(max(forward[m])),
 'hold_observed_s':float(t[-1]-hold),'hold_height_error_range_m':rng(height-h0,post),'last_speed_mps':float(speed[-1]),'last_height_error_m':float(height[-1]-h0),
 'min_forward_velocity_braking_mps':float(min(vf[t>=brake])),'max_retreat_from_furthest_point_m':float(max(np.maximum.accumulate(forward[m])-forward[m])),
 'ulog_dropouts':len(u.dropouts),'failsafe_during_trial':bool(np.any(vs['failsafe'][vt>=on]))}
 for threshold in [200,280,290,299,300]:
  ids=np.where((t>=entry)&(speed*3.6>=threshold))[0];report['time_to_'+str(threshold)+'kmh_s']=float(t[ids[0]]-entry) if len(ids) else None
 a=u.get_dataset('vehicle_attitude_setpoint').data;am=(a['timestamp']*1e-6>=on)&(a['timestamp']*1e-6<hold);report['collective_range']=rng(-a['thrust_body[2]'],am)
 a=u.get_dataset('actuator_motors').data;am=(a['timestamp']*1e-6>=brake)&(a['timestamp']*1e-6<hold);mot=np.column_stack([a['control[%d]'%i] for i in range(4)]);report['brake_motor_output_min']=float(mot[am].min());report['brake_motor_zero_samples']=int(np.sum(np.any(mot[am]<=.001,axis=1)))
 a=u.get_dataset('failure_detector_status').data;am=a['timestamp']*1e-6>=on;report['pitch_failure']=bool(np.any(a['fd_pitch'][am]))
 rows=[]
 for l in lines:
  if 'stage=' not in l:continue
  d={k:float(v) for k,v in re.findall(r'(\w+)=(-?\d+(?:\.\d+)?(?:e[+-]?\d+)?)(?=\s|$)',l)}
  if d.get('stage') in [3,4,5]:rows.append(d)
 report['active_feedback_all_valid']=all(d.get('feedback')==1 for d in rows);report['active_rc_all_valid']=all(d.get('rc_valid')==1 for d in rows);report['active_source_clock_jumps_max']=max(d.get('source_clock_jumps',0) for d in rows)
 report['brake_max_attitude_error_deg_1hz']=max(d['attitude_error_deg'] for d in rows if d['stage']==4)
 report['brake_reason']=re.search(r'Controlled recovery: (.*?);',log)[1]
 report['normal_hold_handover']='Low-speed level dwell complete; requesting Hold.' in log
 report['event_lines']=[l for l in lines if any(k in l for k in ['RC ready:','RC switch ON:','RC Offboard entry','Controlled recovery:','Low-speed level dwell','Disabled:'])]
 manifest=json.loads((r/'manifest.json').read_text());report['snapshot_hashes_match']=all(hashlib.sha256((r/k).read_bytes()).hexdigest()==v for k,v in manifest['files'].items())
 report['scheduler_allocation_test']=manifest.get('scheduler_allocation_test')
 # Observe the actual simulator scheduler input/output, not just the ROS thrust command.
 audit=r/'dynamics/T022_0_scheduler.csv'
 if audit.exists():
  data=np.genfromtxt(audit,delimiter=',',names=True)
  raw=np.column_stack([data['raw%d'%i] for i in range(4)]);c=np.clip(raw/1915.85,0,1);mean=c.mean(axis=1);diff=c-mean[:,None];cap=np.minimum(mean,.85)
  old=cap.copy()
  for _ in range(3):
   vals=old[:,None]+diff;high=vals.max(axis=1)-1;low=-vals.min(axis=1);old=np.where(high>0,old-high,np.where(low>0,old+low,old))
  target_off=np.clip(cap[:,None]+diff,0,1);target_on=np.clip(old[:,None]+diff,0,1)
  measured=np.column_stack([data['pre_j%d_rad_s'%i] for i in range(4)])
  factor=(5*9.81/(4*.188))/.00001781
  expected=np.sqrt((target_on if manifest['scheduler_allocation_test']['redistribution_enabled'] else target_off)*factor)
  report['scheduler_audit']={'rows':len(data),'redistribution_would_change_rows':int(np.sum(abs(old-cap)>1e-12)),'max_on_off_motor_command_delta':float(abs(target_on-target_off).max()),'pre_j_omega_prediction_max_error_rad_s':float(abs(measured-expected).max()),'collective_cap_active_rows':int(np.sum(mean>.85+1e-12)),'max_pre_cap_collective':float(mean.max()),'ct_ratio_min':float(data['ct_ratio'].min())}
 (r/'allocation_review.json').write_text(json.dumps(report,indent=2))
 return report
if __name__=='__main__':
 report=analyze(sys.argv[1]);print(json.dumps({k:v for k,v in report.items() if k!='event_lines'},indent=2))
