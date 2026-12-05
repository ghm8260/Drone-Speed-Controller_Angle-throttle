from pathlib import Path
import sys,json,re,hashlib
import numpy as np
from pyulog import ULog
ROOT=Path(__file__).resolve().parents[1]
RUN=Path(sys.argv[1]) if len(sys.argv)>1 else Path((ROOT/'sitl/latest_run.txt').read_text().strip())
OUT=RUN/'analysis_route2000';OUT.mkdir(exist_ok=True)
ulog=next(RUN.rglob('*.ulg'));u=ULog(str(ulog))
def data(n):return u.get_dataset(n).data
def tm(d):return d['timestamp']*1e-6
def stats(x):
 return {'min':float(np.min(x)),'max':float(np.max(x)),'mean':float(np.mean(x))} if len(x) else None
status=data('vehicle_status');nt=tm(status);nav=status['nav_state']
idx=np.flatnonzero(nav==14);assert len(idx)
a=idx[-1]
while a>0 and nav[a-1]==14:a-=1
b=idx[-1]+1;assert b<len(nav),'No actual exit from Offboard recorded'
start=float(nt[a]);end=float(nt[b])
sync=data('timesync_status');sx=tm(sync);sw=sync['remote_timestamp']*1e-6
assert np.all(np.diff(sw)>0),'Time map needs piecewise handling'
def wall2sim(w):return float(np.interp(w,sw,sx))
log=(RUN/'controller.log').read_text()
rows=[];events=[]
for line in log.splitlines():
 m=re.search(r'\[(\d+\.\d+)\]',line)
 if not m:continue
 row={'wall':float(m[1]),'sim':wall2sim(float(m[1]))}
 if 'stage=' in line:
  row.update({k:float(v) for k,v in re.findall(r'(\w+)=([-\d.e+]+)',line)})
  rows.append(row)
 else:events.append({'sim':row['sim'],'t':row['sim']-start,'line':line})
rec_event=next(x for x in events if 'Controlled recovery:' in x['line'])
rec=rec_event['sim']
active_rows=[r for r in rows if r.get('stage')==3]
priority_rows=[r for r in active_rows if r.get('speed_priority')==1]
ref=active_rows[0]['h_ref'];priority_start=priority_rows[0]['sim']
pos=data('vehicle_local_position');pt=tm(pos);h=-pos['z'];vup=-pos['vz'];speed=np.hypot(pos['vx'],pos['vy'])
att=data('vehicle_attitude');at=tm(att);q=np.column_stack([att[f'q[{i}]'] for i in range(4)])
yaw=np.unwrap(np.arctan2(2*(q[:,0]*q[:,3]+q[:,1]*q[:,2]),1-2*(q[:,2]**2+q[:,3]**2)))
heading=float(np.interp(start,at,yaw));forward=pos['vx']*np.cos(heading)+pos['vy']*np.sin(heading)
along=pos['x']*np.cos(heading)+pos['y']*np.sin(heading)
tilt=np.degrees(np.arccos(np.clip(1-2*(q[:,1]**2+q[:,2]**2),-1,1)))
sp=data('vehicle_attitude_setpoint');st=tm(sp);collective=-sp['thrust_body[2]']
def mask(t,lo,hi):return (t>=lo)&(t<hi)
def segment(lo,hi):
 m=mask(pt,lo,hi)
 return {'duration_s':hi-lo,'height_m':stats(h[m]),'height_error_m':stats(h[m]-ref),'vertical_up_mps':stats(vup[m]),
  'speed_kmh':stats(speed[m]*3.6),'forward_mps':stats(forward[m]),'tilt_deg':stats(tilt[mask(at,lo,hi)])}
peakmask=mask(pt,start,rec);peak=np.flatnonzero(peakmask)[np.argmax(speed[peakmask])]
minh=np.flatnonzero(peakmask)[np.argmin(h[peakmask])]
first80=st[mask(st,start,rec)&(abs(collective-.8)<1e-6)][0]
holdmask=mask(pt,end,pt[-1]+1e-6)
at_hold={k:float(np.interp(end,pt,v)) for k,v in [('height_m',h),('height_error_m',h-ref),('speed_mps',speed),('vup_mps',vup),('forward_mps',forward)]}
at_hold['tilt_deg']=float(np.interp(end,at,tilt))
recoverymask=mask(pt,rec,end);late=mask(pt,end-5,end)
backward=float(np.max(np.maximum.accumulate(along[holdmask])-along[holdmask]))
integrate=getattr(np,'trapezoid',np.trapz)
result={'run':str(RUN),'ulog':str(ulog),'reference_height_m':ref,
 'px4_start_s':start,'px4_end_s':end,'offboard_duration_s':end-start,'recovery_start_from_entry_s':rec-start,
 'recovery_duration_s':end-rec,'priority_first_observed_s':priority_start-start,
 'priority_activation_interval_s':[max(r['sim'] for r in active_rows if r['sim']<priority_start)-start,priority_start-start],
 'priority_rows':len(priority_rows),'reference_values_active':sorted(set(r['h_ref'] for r in rows if r.get('stage') in [3,4])),
 'events':events,'segments':{'active':segment(start,rec),'priority_observed':segment(priority_start,rec),'recovery':segment(rec,end),'post_hold':segment(end,float(pt[-1])+1e-6)},
 'peak':{'speed_mps':float(speed[peak]),'speed_kmh':float(speed[peak]*3.6),'t_from_entry_s':float(pt[peak]-start),'height_m':float(h[peak]),'vup_mps':float(vup[peak]),'reached_300':bool(np.any(speed[peakmask]>=300/3.6))},
 'height_use':{'minimum_height_m':float(h[minh]),'maximum_drop_m':float(ref-h[minh]),'time_of_minimum_s':float(pt[minh]-start),'margin_to_5m_m':float(5-(ref-h[minh]))},
 'transition':{'first_80_s':float(first80-start),'collective_offboard':stats(collective[mask(st,start+.1,end)]),'max_sampled_predicted_excursion':max(r['predicted_excursion'] for r in priority_rows),
 'maximum_priority_vertical_disturbance':max(abs(r['vertical_disturbance']) for r in priority_rows),
 'equilibrium_limited_rows':sum(r.get('eq_limited',0)!=0 for r in rows if r.get('stage') in [3,4])},
 'at_hold':at_hold,'post_hold_observed_s':float(pt[-1]-end),
 'recovery_reverse':{'any':bool(np.any(forward[recoverymask]<0)),'min_forward_mps':float(forward[recoverymask].min()),'last5s_min_forward_mps':float(forward[late].min())},
 'post_hold_reverse':{'min_forward_mps':float(forward[holdmask].min()),'max_backward_position_excursion_m':backward,'integrated_negative_speed_m':float(integrate(np.maximum(-forward[holdmask],0),pt[holdmask]))},
 'post_hold_nav_states':sorted(set(int(x) for x in nav[nt>=end])),
 'post_hold_arming_states':sorted(set(int(x) for x in status['arming_state'][nt>=end])),
 'controller_fault_or_stale_offboard':[line for line in log.splitlines() if ('controller fault' in line or 'feedback stale' in line) and (m:=re.search(r'\[(\d+\.\d+)\]',line)) and start<=wall2sim(float(m[1]))<end],
 'source_clock_jumps_offboard':max(r.get('source_clock_jumps',0) for r in rows if r.get('stage') in [3,4]),
 'ulog_dropouts':[{'timestamp':x.timestamp,'duration':x.duration} for x in u.dropouts],
 'px4_failsafe_offboard':bool(np.any(status['failsafe'][mask(nt,start,end)])),
 'ulog_messages_during_offboard':[x.message for x in u.logged_messages if start<=x.timestamp*1e-6<end],
 'nav_transitions':[(float(nt[i]),int(nav[i])) for i in np.r_[0,np.flatnonzero(nav[1:]!=nav[:-1])+1]]}
for name,keys in [('failure_detector_status',['fd_pitch','fd_roll','fd_alt','fd_imbalanced_prop','fd_motor']),
 ('failsafe_flags',['attitude_invalid','local_altitude_invalid','local_position_invalid','local_velocity_invalid','offboard_control_signal_lost','fd_critical_failure'])]:
 try:d=data(name)
 except KeyError:continue
 m=mask(tm(d),start,end)
 result[name]={k:bool(np.any(d[k][m])) for k in keys if k in d}
man=json.loads((RUN/'manifest.json').read_text())
result['snapshot_hashes_valid']=all(hashlib.sha256((RUN/k).read_bytes()).hexdigest()==v for k,v in man['files'].items())
result['experiment']=man['experiment']
motors=[np.genfromtxt(RUN/f'dynamics/T022_0_motor{i}.csv',delimiter=',',names=True) for i in range(4)]
gt=motors[0]['sim_s'];vel=np.zeros((len(gt),3))
for mo in motors:
 for j,k in enumerate(['relative_air_x_m_s','relative_air_y_m_s','relative_air_z_m_s']):vel[:,j]+=np.interp(gt,mo['sim_s'],mo[k])/4
gs=np.hypot(vel[:,0],vel[:,1]);gf=vel[:,1]*np.cos(heading)+vel[:,0]*np.sin(heading)
common_end=min(float(pt[-1]),*[float(m['sim_s'][-1]) for m in motors])
gm=mask(gt,start,rec);gh=mask(gt,end,common_end);gr=mask(gt,rec,end)
result['gazebo']={'max_horizontal_kmh':float(gs[gm].max()*3.6),'speed_rms_error_vs_ekf_mps':float(np.sqrt(np.mean((gs[gm]-np.interp(gt[gm],pt,speed))**2))),
 'vertical_displacement_active_m':float(integrate(vel[gm,2],gt[gm])),
 'recovery_min_forward_mps':float(gf[gr].min()),'post_hold_min_forward_mps':float(gf[gh].min()),
 'common_post_hold_s':common_end-end,'recording_end_s':float(gt[-1]),'recording_after_ulog_s':float(gt[-1]-pt[-1])}
# Preserve common time interval only when assessing controlled Hold.
sc=np.genfromtxt(RUN/'dynamics/T022_0_scheduler.csv',delimiter=',',names=True)
sm=mask(sc['sim_s'],start,rec)
k=.00001781;tmax=5*9.81/(4*.188)
pre=np.column_stack([sc[f'pre_j{i}_rad_s'] for i in range(4)])
result['scheduler']={'collective_max':float((np.mean(pre[sm]**2,axis=1)*k/tmax).max()),'ct_ratio_active':stats(sc['ct_ratio'][sm])}
ca=data('control_allocator_status');cm=mask(tm(ca),start,end)
result['allocation']={'not_achieved_torque':int(np.sum(ca['torque_setpoint_achieved'][cm]==0)),'not_achieved_thrust':int(np.sum(ca['thrust_setpoint_achieved'][cm]==0)),
 'saturation_rows':int(np.any(np.column_stack([ca[f'actuator_saturation[{i}]'] for i in range(4)])[cm]!=0,axis=1).sum())}
# Height recovery time: final uninterrupted within +/-0.3m until actual Hold.
outside=np.flatnonzero(recoverymask&(np.abs(h-ref)>=.3))
result['height_recovered_from_entry_s']=float(pt[outside[-1]+1]-start) if len(outside) else rec-start
result['height_recovered_after_recovery_s']=result['height_recovered_from_entry_s']-(rec-start)
# Track target/actual attitude and thrust smoothness within the Offboard ownership interval.
qm=np.column_stack([sp[f'q_d[{i}]'] for i in range(4)])
qm=qm.astype(float);qm/=np.linalg.norm(qm,axis=1)[:,None]
ds=np.diff(st);pair=(st[:-1]>start+.15)&(st[1:]<end-.15)&(ds>0)
qa=qm[:-1];qb=qm[1:]*np.where(np.sum(qm[:-1]*qm[1:],axis=1)<0,-1.,1.)[:,None]
qangle=np.degrees(4*np.arctan2(np.linalg.norm(qb-qa,axis=1),np.linalg.norm(qb+qa,axis=1)))
result['sampled_command_rates']={'max_collective_per_s':float((np.abs(np.diff(collective))[pair]/ds[pair]).max()),
 'max_quaternion_deg_s_float32_sensitive':float((qangle[pair]/ds[pair]).max())}
(OUT/'summary.json').write_text(json.dumps(result,indent=2))
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
fig,ax=plt.subplots(3,2,figsize=(13,10),constrained_layout=True)
t=pt-start
ax[0,0].plot(t,speed*3.6,label='PX4 EKF');ax[0,0].plot(gt[gm]-start,gs[gm]*3.6,'--',label='Gazebo rotor mean');ax[0,0].set_ylabel('Horizontal speed (km/h)');ax[0,0].legend()
ax[0,1].plot(t,h);ax[0,1].axhline(ref,color='black',ls=':',label='Captured height');ax[0,1].axhline(ref-5,color='red',ls=':',label='Recovery boundary');ax[0,1].set_ylabel('Local height (m)');ax[0,1].legend()
ax[1,0].plot(st-start,collective*100);ax[1,0].set_ylabel('Collective command (%)')
ax[1,1].plot(t,vup);ax[1,1].axhline(-1,color='red',ls=':');ax[1,1].axhline(1,color='red',ls=':');ax[1,1].set_ylabel('Vertical up speed (m/s)')
ax[2,0].plot(at-start,tilt);ax[2,0].set_ylabel('Actual tilt (deg)')
ax[2,1].plot(t,forward,label='PX4');ax[2,1].plot(gt-start,gf,'--',label='Gazebo rotor mean');ax[2,1].axhline(0,color='black',ls=':');ax[2,1].set_ylabel('Forward speed near Hold (m/s)');ax[2,1].legend()
for z in ax.flat:
 z.axvline(priority_start-start,color='purple',ls=':',alpha=.6);z.axvline(rec-start,color='orange',ls='--');z.axvline(end-start,color='green',ls='--');z.grid(alpha=.25);z.set_xlabel('Seconds after Offboard entry');z.set_xlim(0,common_end-start)
ax[2,1].set_xlim(end-start-5,common_end-start);ax[2,1].set_ylim(-.1,.8)
fig.suptitle('Actual T022 SITL: 80% collective / 25% aero support / captured height\nPurple: first logged speed priority | Orange: recovery | Green: PX4 Hold')
fig.savefig(OUT/'flight_review.png',dpi=150);plt.close(fig)



capture=next(x for x in events if 'Captured height reference' in x['line'])
origin_t=capture['sim']
entry_heading=float(np.interp(origin_t,at,yaw))
dist=(pos['x']-np.interp(origin_t,pt,pos['x']))*np.cos(entry_heading)+(pos['y']-np.interp(origin_t,pt,pos['y']))*np.sin(entry_heading)
cfg=__import__('yaml').safe_load((RUN/'controller.yaml').read_text())['velocity_offboard']['ros__parameters']
limit=cfg['forward_distance_limit_m'];decel=cfg['distance_braking_deceleration_mps2']
rv=float(np.interp(rec,pt,speed));rd=float(np.interp(rec,pt,dist))
hd=float(np.interp(end,pt,dist))
whole=mask(pt,start,end)
whole_peak=np.flatnonzero(whole)[np.argmax(speed[whole])]
hold30=mask(pt,end,min(end+30,pt[-1])+1e-6)
post_hold_window_s=max(0.,min(30.,float(pt[-1])-end))
supervisor_rows=[x for x in rows if x.get('stage') in [3,4]]
tracking_rows=[x for x in supervisor_rows if 'tracking_lag_s' in x]
last_active=next((x for x in reversed(rows) if x.get('stage')==3 and x['sim']<=rec),None)
lag_at_brake=last_active.get('tracking_lag_s',0.) if last_active else 0.
lead_gain=max(1.,min(cfg.get('recovery_lead_max',1.),lag_at_brake/cfg.get('recovery_tracking_time_s',.35)))
effective_lag=lag_at_brake/lead_gain
extra_response=cfg.get('distance_tracking_lag_gain',0)*max(0.,effective_lag-cfg.get('distance_nominal_tracking_lag_s',.5)) if cfg.get('distance_tracking_guard',False) else 0.
tail_time=max(cfg['recovery_stop_time_s'],cfg.get('recovery_stop_time_lag_gain',0)*effective_lag) if cfg.get('distance_tracking_guard',False) else cfg['recovery_stop_time_s']
extra_tail=.5*decel*(tail_time**2-(0 if cfg.get('planned_brake_distance_m',0)>0 else cfg['recovery_stop_time_s']**2))
result['tracking_guard']={
 'enabled':cfg.get('distance_tracking_guard',False),
 'sampled_max_estimated_lag_s':max((x['tracking_lag_s'] for x in tracking_rows),default=None),
 'threshold_s':cfg.get('distance_nominal_tracking_lag_s'),
 'sampled_max_extra_distance_m':max((x.get('stopping_extra_m',0) for x in tracking_rows),default=None),
 'sampled_brake_stop_time_values_s':sorted(set(x.get('brake_stop_time_s') for x in tracking_rows)),
 'extra_distance_active_rows':sum(x.get('stopping_extra_m',0)>0 for x in tracking_rows),
 'effective_lag_at_brake_s':effective_lag,'lead_gain_at_brake':lead_gain,'scope':'1 Hz diagnostics; planned route includes baseline low-speed braking tail'}

low=np.flatnonzero((pt>=end)&(speed<.1))
stop_i=next((int(i) for i in low if pt[-1]>=pt[i]+1 and np.max(speed[(pt>=pt[i])&(pt<pt[i]+1)])<.1),None)
result['route']={
 'limit_m':limit,'origin_capture_s':origin_t,
 'recovery_distance_m':rd,'recovery_speed_kmh':rv*3.6,
 'remaining_at_recovery_m':limit-rd,
 'braking_term_m':rv*rv/(2*decel),'response_term_m':rv*cfg['distance_response_time_s'],
 'margin_term_m':cfg['distance_margin_m'],
 'predicted_stop_m':rv*rv/(2*decel)+rv*cfg['distance_response_time_s']+cfg['distance_margin_m']+rv*extra_response+extra_tail,
 'low_speed_tail_term_m':extra_tail,'extra_tracking_margin_at_recovery_m':rv*extra_response,
 'actual_distance_recovery_to_hold_m':hd-rd,
 'hold_distance_m':hd,'max_distance_through_observed_hold_window_m':float(dist[mask(pt,start,min(end+30,pt[-1])+1e-6)].max()),
 'remaining_at_hold_m':limit-hd,'stop_under_0_1mps_for_1s_distance_m':float(dist[stop_i]) if stop_i is not None else None,
 'stop_under_0_1mps_for_1s_after_entry_s':float(pt[stop_i]-start) if stop_i is not None else None,
 'peak_whole_offboard_kmh':float(speed[whole_peak]*3.6),'peak_whole_offboard_at_s':float(pt[whole_peak]-start),
 'recovery_reason':rec_event['line'],
 'descent_allowed_rows':sum(x.get('descent_allowed',0)!=0 for x in rows if x.get('stage') in [3,4]),
 'diagnostic_distance_reconstruction_max_error_m':max(abs(x['forward_m']-float(np.interp(x['sim'],pt,dist))) for x in rows if x.get('stage') in [3,4]),
 'post_hold_window_observed_s':post_hold_window_s,
 'post_hold_30s_complete':post_hold_window_s>=30,
 'post_hold_window_height_error_m':stats(h[hold30]-ref),
 'post_hold_window_speed_mps':stats(speed[hold30]),
}
(OUT/'summary.json').write_text(json.dumps(result,indent=2))
fig,axs=plt.subplots(2,1,figsize=(10,7),constrained_layout=True)
window=mask(pt,start,min(end+30,pt[-1]))
axs[0].plot(dist[window],speed[window]*3.6,label='Measured PX4 speed')
axs[0].axvline(rd,c='orange',ls='--',label=f'Brake at {rd:.1f} m')
axs[0].axvline(hd,c='green',ls='--',label=f'Hold at {hd:.1f} m')
axs[0].axvline(limit,c='red',ls=':',label=f'Boundary {limit:g} m')
axs[0].set(xlabel='Forward distance from enable (m)',ylabel='Speed (km/h)',xlim=(0,limit+50));axs[0].legend()
axs[1].plot(pt[window]-start,(h-ref)[window])
axs[1].axhline(5,c='red',ls=':');axs[1].axhline(-5,c='red',ls=':')
axs[1].axvline(rec-start,c='orange',ls='--');axs[1].axvline(end-start,c='green',ls='--')
axs[1].set(xlabel='Time after Offboard entry (s)',ylabel='Captured-height error (m)',ylim=(-5.5,5.5))
for a in axs:a.grid(alpha=.25)
fig.suptitle(f'Measured SITL: 80% collective / support25 / brake1500 / boundary{limit:g}')
fig.savefig(OUT/'distance_review.png',dpi=150);plt.close(fig)


previous=ROOT/'sitl/runs/20261205T100537988376Z/analysis_route1500/summary.json'
if RUN.name!='20261205T100537988376Z' and previous.exists():
    old=json.loads(previous.read_text())
    result['previous_flight_comparison']={
      'previous_run':'20261205T100537988376Z',
      'peak_speed_gain_kmh':result['route']['peak_whole_offboard_kmh']-old['route']['peak_whole_offboard_kmh'],
      'recovery_start_delay_s':result['recovery_start_from_entry_s']-old['recovery_start_from_entry_s'],
      'braking_start_distance_gain_m':rd-old['route']['recovery_distance_m'],
      'hold_distance_gain_m':hd-old['route']['hold_distance_m'],
      'stop_distance_gain_m':result['route']['stop_under_0_1mps_for_1s_distance_m']-old['route']['stop_under_0_1mps_for_1s_distance_m'],
      'previous_reference_height_m':old['reference_height_m'],
      'current_reference_height_m':ref,
      'note':'Separate observed flights with different captured heights; small speed difference is not a replicated controlled A/B result.'
    }
(OUT/'summary.json').write_text(json.dumps(result,indent=2))

# Additional segmented checks for the new braking transition.
result['planned_distance_m']=cfg['planned_brake_distance_m']
result['attitude_thrust_by_segment']={}
for label,lo,hi in [('acceleration',start+.15,rec),('braking',rec,end-.15)]:
 pm=pair&(st[:-1]>=lo)&(st[1:]<hi)
 am=mask(at,lo,hi);spm=mask(st,lo,hi)
 ia=np.column_stack([np.interp(st,at,q[:,i]) for i in range(4)])
 ia/=np.linalg.norm(ia,axis=1)[:,None]
 angle=np.degrees(2*np.arccos(np.clip(np.abs(np.sum(qm*ia,axis=1)),0,1)))
 result['attitude_thrust_by_segment'][label]={
  'collective':stats(collective[spm]),
  'max_sampled_collective_slew_per_s':float(np.max(np.abs(np.diff(collective))[pm]/ds[pm])),
  'max_sampled_q_command_deg_s':float(np.max(qangle[pm]/ds[pm])),
  'tracking_error_deg':stats(angle[spm]),
  'actual_tilt_deg':stats(tilt[am]),
 }
# Actual motor commands and allocator status during braking, separately from acceleration.
ac=data('actuator_motors');act=tm(ac)
result['motor_commands']={}
for label,lo,hi in [('acceleration',start,rec),('braking',rec,end),('post_hold',end,common_end)]:
 m=mask(act,lo,hi);cam=mask(tm(ca),lo,hi)
 result['motor_commands'][label]={
  'each_motor':{str(i):stats(ac[f'control[{i}]'][m]) for i in range(4)},
  'allocator_saturation_rows':int(np.any(np.column_stack([ca[f'actuator_saturation[{i}]'] for i in range(4)])[cam]!=0,axis=1).sum()),
  'torque_not_achieved_rows':int(np.sum(ca['torque_setpoint_achieved'][cam]==0)),
  'thrust_not_achieved_rows':int(np.sum(ca['thrust_setpoint_achieved'][cam]==0))}
common=mask(pt,start,common_end)
result['recovery_reverse']['max_backward_position_excursion_m']=float(np.max(np.maximum.accumulate(dist[recoverymask])-dist[recoverymask]))
# An independent displacement check from Gazebo rotor-mean air velocity (wind zero).
origin_index=np.searchsorted(gt,origin_t)
gzdist=np.zeros(len(gt));gzdist[1:]=np.cumsum((gf[1:]+gf[:-1])*.5*np.diff(gt))
gzdist-=np.interp(origin_t,gt,gzdist)
result['gazebo']['integrated_distance_at_hold_m']=float(np.interp(end,gt,gzdist))
result['gazebo']['max_integrated_distance_common_m']=float(gzdist[mask(gt,start,common_end)].max())
result['gazebo']['post_hold_integrated_backwards_m']=float(integrate(np.maximum(-gf[gh],0),gt[gh]))
result['observed_endpoint']={'ulog_last_s':float(pt[-1]),'common_end_s':common_end,
 'last_ulog_speed_mps':float(speed[-1]),'last_ulog_height_error_m':float(h[-1]-ref)}
(OUT/'summary.json').write_text(json.dumps(result,indent=2))
print(json.dumps({k:result[k] for k in ['reference_height_m','offboard_duration_s','recovery_start_from_entry_s','recovery_duration_s','peak','height_use','segments','at_hold','route','transition','recovery_reverse','post_hold_reverse','post_hold_observed_s','gazebo','allocation','motor_commands','tracking_guard','attitude_thrust_by_segment','controller_fault_or_stale_offboard','source_clock_jumps_offboard','px4_failsafe_offboard','failure_detector_status','snapshot_hashes_valid','previous_flight_comparison']},indent=2))
