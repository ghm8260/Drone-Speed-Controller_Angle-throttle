"""Read immutable SITL evidence; tolerate abnormal exits without calling them normal Hold."""
from pathlib import Path
import hashlib,json,re,sys
import numpy as np
from pyulog import ULog
HERE=Path(__file__).resolve().parent
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def review(run):
 r=Path(run);manifest=json.loads((r/'manifest.json').read_text());log=(r/'controller.log').read_text()
 result={'run':str(r),'case':manifest['model_mismatch']['case'],'plant_factors':[manifest['model_mismatch'][k] for k in ['plant_thrust_factor','plant_aero_factor','plant_motor_tau_factor']],
 'fixed_hashes':manifest['model_mismatch']['controller_fixed_hashes'],
 'snapshot_hashes_match':all(sha(r/k)==v for k,v in manifest['files'].items()),
 'normal_handover':'Low-speed level dwell complete; requesting Hold.' in log,
 'brake_reasons':re.findall(r'Controlled recovery: (.*?);',log),
 'disable_reasons':re.findall(r'Disabled: (.*?)\. Confirm Hold',log),
 'controller_fault':'controller fault' in log,'diagnostic_rate_hz':1,
 'automatic_test':json.loads((r/'automated_result.json').read_text())}
 # Prove that Gazebo used the changed physical thrust coefficient, rather than
 # accidentally cancelling it in the scheduler's inverse command mapping.
 coefficients=[]
 for i in range(4):
  audit=np.genfromtxt(r/f'dynamics/T022_0_motor{i}.csv',delimiter=',',names=True)
  mask=abs(audit['force_omega_rad_s'])>100
  coefficients.append(float(np.median(audit['thrust_N'][mask]/audit['force_omega_rad_s'][mask]**2)))
 expected=1.781e-5*result['plant_factors'][0]
 result['physical_motor_kT_observed']=coefficients
 result['physical_motor_kT_verified']=all(abs(x-expected)<1e-12 for x in coefficients)
 u=ULog(str(next(r.rglob('*.ulg'))))
 def dataset(name):return u.get_dataset(name).data
 p=dataset('vehicle_local_position');t=p['timestamp']*1e-6
 vs=dataset('vehicle_status');vt=vs['timestamp']*1e-6
 onids=np.where(vs['nav_state']==14)[0]
 if not len(onids):result['flight_entered']=False;return result
 on=vt[onids[0]];result['flight_entered']=True
 holds=np.where((vt>on)&(vs['nav_state']==4))[0];hold=vt[holds[0]] if len(holds) else None
 match=re.search(r'captured h=([\d.+-]+) x=([\d.+-]+) y=([\d.+-]+) yaw=([\d.+-]+)',log)
 h0,x0,y0,yaw=map(float,match.groups())
 ref=re.search(r'stage=3 .*?h_ref=([\d.+-]+)',log)
 if ref:h0=float(ref[1])
 shift=float(np.median(dataset('timesync_status')['estimated_offset']))*1e-6
 def event_time(text):
  lines=[l for l in log.splitlines() if text in l]
  return float(re.search(r'\[(\d+\.\d+)\]',lines[0])[1])+shift if lines else None
 brake=event_time('Controlled recovery:')
 speed=np.hypot(p['vx'],p['vy']);height=-p['z'];vf=p['vx']*np.cos(yaw)+p['vy']*np.sin(yaw)
 forward=(p['x']-x0)*np.cos(yaw)+(p['y']-y0)*np.sin(yaw)
 allmask=t>=on;offmask=allmask&(t<(hold if hold else t[-1]+1))
 def rng(a,m):return [float(np.min(a[m])),float(np.max(a[m]))] if np.any(m) else None
 def at(a,when):return float(np.interp(when,t,a)) if when is not None else None
 stop=None;start=None
 for i in np.where(t>=(brake if brake else on+1))[0]:
  if speed[i]<=.1:
   if start is None:start=i
   if t[i]-t[start]>=1:stop=i;break
  else:start=None
 result.update(reference_height_m=h0,peak_speed_kmh=float(max(speed[allmask])*3.6),height_delta_m=rng(height-h0,allmask),
  offboard_height_delta_m=rng(height-h0,offmask),vertical_speed_range_mps=rng(-p['vz'],offmask),
  brake_forward_m=at(forward,brake),brake_speed_kmh=at(speed*3.6,brake),brake_elapsed_s=brake-on if brake else None,
  stopped_forward_m=float(forward[stop]) if stop is not None else None,max_forward_m=float(max(forward[allmask])),
  boundary_margin_m=2000-float(max(forward[allmask])),
  stop_elapsed_s=float(t[stop]-on) if stop is not None else None,
  brake_to_stop_distance_m=float(forward[stop])-at(forward,brake) if stop is not None and brake else None,
  hold_observed_s=float(t[-1]-hold) if hold else 0,hold_speed_mps=at(speed,hold),hold_forward_m=at(forward,hold),
  hold_height_error_m=at(height-h0,hold),last_speed_mps=float(speed[-1]),last_height_error_m=float(height[-1]-h0),
  post_hold_height_delta_m=rng(height-h0,t>=hold) if hold else None,
  minimum_forward_velocity_after_brake_mps=float(min(vf[t>=brake])) if brake else None,
  retreat_m=float(max(np.maximum.accumulate(forward[allmask])-forward[allmask])),
  failsafe=bool(np.any(vs['failsafe'][vt>=on])),ulog_dropouts=len(u.dropouts),
  time_alignment='Controller event + median PX4 timesync offset; event positions approximate; origin rounded in log')
 fd=dataset('failure_detector_status');result['pitch_failure']=bool(np.any(fd['fd_pitch'][fd['timestamp']*1e-6>=on]))
 mot=dataset('actuator_motors');mt=mot['timestamp']*1e-6
 motor=np.column_stack([mot[f'control[{i}]'] for i in range(4)])
 mm=(mt>=on)&(mt<(hold if hold else mt[-1]+1));bm=mm&(mt>=(brake if brake else on))
 result['motor_min_offboard']=float(np.nanmin(motor[mm]));result['motor_max_offboard']=float(np.nanmax(motor[mm]))
 result['motor_zero_samples_brake']=int(np.sum(np.any(motor[bm]<=.001,axis=1)))
 result['motor_max_samples_offboard']=int(np.sum(np.any(motor[mm]>=.999,axis=1)))
 a=dataset('vehicle_attitude_setpoint');am=(a['timestamp']*1e-6>=on)&(a['timestamp']*1e-6<(hold if hold else t[-1]+1))
 result['collective_range']=rng(-a['thrust_body[2]'],am)
 rows=[]
 for l in log.splitlines():
  if 'stage=' not in l:continue
  d={k:float(v) for k,v in re.findall(r'(\w+)=(-?\d+(?:\.\d+)?(?:e[+-]?\d+)?)(?=\s|$)',l)}
  d['t']=float(re.search(r'\[(\d+\.\d+)\]',l)[1])+shift
  if d.get('stage') in [3,4,5] and d['t']>=on:rows.append(d)
 for label,selection in [('all',rows),('accel',[d for d in rows if d['stage']==3]),('brake',[d for d in rows if d['stage']==4])]:
  if not selection:continue
  dob=np.array([d['vertical_disturbance'] for d in selection]);n=len(selection)
  result['dob_'+label]={'range_mps2':[float(min(dob)),float(max(dob))],'near_limit_samples':int(sum(abs(dob)>=1.45)),
   'samples':n,'near_limit_sample_fraction':float(np.mean(abs(dob)>=1.45)),
   'frozen_samples':sum(d.get('dob_frozen',0)>0 for d in selection),
   'max_attitude_error_deg':max(d.get('attitude_error_deg',0) for d in selection),
   'acceleration_limited_samples':sum(d.get('acc_limited',0)>0 for d in selection)}
 result['active_feedback_valid']=all(d.get('feedback')==1 for d in rows)
 q=[a[f'q_d[{i}]'] for i in range(4)]
 pitch=np.degrees(np.arcsin(np.clip(2*(q[0]*q[2]-q[3]*q[1]),-1,1)))
 freezes=[]
 for d in rows:
  if d['stage']==3 and d.get('coordination_scale')==0 and abs(d.get('h_error',0))>.5:
   freezes.append({k:d[k] for k in ['t','h_error','vz_up','forward_m','u','vertical_disturbance','pitch_goal_deg']})
   freezes[-1]['commanded_pitch_deg']=float(np.interp(d['t'],a['timestamp']*1e-6,pitch))
 result['transition_freeze_outside_corridor']=freezes
 result['last_brake_diagnostics']=[{k:d.get(k) for k in ['h_error','vz_up','speed','u','vertical_disturbance','attitude_error_deg','brake_floor','dob_frozen']} for d in rows if d['stage']==4][-6:]
 result['near_dob_limit_definition']='abs(filtered estimate)>=1.45 m/s2 of configured 1.5 m/s2 limit; 1 Hz diagnostic samples, not exact internal clipping duty'
 result['source_clock_jumps_max']=max([d.get('source_clock_jumps',0) for d in rows] or [0])
 result['passed_requested_mission']=bool(brake is not None and 'planned braking distance reached' in result['brake_reasons'] and
  1695<=result['brake_forward_m']<=1710 and result['normal_handover'] and stop is not None and result['max_forward_m']<2000 and
  max(abs(x) for x in result['height_delta_m'])<5 and result['hold_observed_s']>=30 and
  result['last_speed_mps']<.1 and abs(result['last_height_error_m'])<.3 and not result['failsafe'] and not result['controller_fault'])
 result['stopped_inside_boundary']=bool(stop is not None and result['max_forward_m']<2000)
 # Compact aligned series for independent plotting, not a replacement for ULog.
 inds=np.where(allmask)[0][::10]
 series={'t':(t[inds]-on).tolist(),'speed_kmh':(speed[inds]*3.6).tolist(),'height_error_m':(height[inds]-h0).tolist(),
  'forward_m':forward[inds].tolist(),'dob_t':[d['t']-on for d in rows],'dob':[d['vertical_disturbance'] for d in rows]}
 (r/'mismatch_series.json').write_text(json.dumps(series))
 return result
if __name__=='__main__':
 reports=[]
 for casefile in sorted((HERE/'case_runs').glob('*.txt')):
  run=casefile.read_text().strip()
  if not (Path(run)/'automated_result.json').exists():continue
  try:
   result=review(run);reports.append(result)
   (Path(run)/'mismatch_review.json').write_text(json.dumps(result,indent=2))
  except Exception as e:print('ANALYSIS ERROR',casefile.name,repr(e),flush=True)
 fixed=[r['fixed_hashes'] for r in reports]
 summary={'controller_identical_across_runs':bool(fixed) and all(f==fixed[0] for f in fixed),'reports':reports}
 (HERE/'results.json').write_text(json.dumps(summary,indent=2))
 for r in reports:print(r['case'],{k:r.get(k) for k in ['passed_requested_mission','peak_speed_kmh','height_delta_m','brake_forward_m','stopped_forward_m','normal_handover','disable_reasons','dob_all']})
