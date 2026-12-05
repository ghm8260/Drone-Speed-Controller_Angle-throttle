from pathlib import Path
import numpy as np,json,re,hashlib
from pyulog import ULog
ROOT=Path(__file__).resolve().parents[1]
RUN=Path((ROOT/'sitl/latest_run.txt').read_text().strip());OUT=RUN/'analysis_offboard'
summary=json.loads((OUT/'summary.json').read_text());start=summary['px4_start_s'];end=summary['px4_end_s'];rec=start+summary['recovery_start_s']
target=float(summary['target_collective'])
d=np.load(OUT/'ulog_window.npz')
def data(name):return {k.split('__',1)[1]:d[k] for k in d.files if k.startswith(name+'__')}
pos=data('vehicle_local_position');att=data('vehicle_attitude');sp=data('vehicle_attitude_setpoint')
pt=pos['timestamp']*1e-6;at=att['timestamp']*1e-6;st=sp['timestamp']*1e-6
q=np.array([att[f'q[{i}]'] for i in range(4)]);yaw=np.unwrap(np.arctan2(2*(q[0]*q[3]+q[1]*q[2]),1-2*(q[2]**2+q[3]**2)))
heading=np.interp(start,at,yaw)
forward=pos['vx']*np.cos(heading)+pos['vy']*np.sin(heading)
along=pos['x']*np.cos(heading)+pos['y']*np.sin(heading)
h=-pos['z'];speed=np.hypot(pos['vx'],pos['vy']);u=-sp['thrust_body[2]']
active=(pt>=start)&(pt<rec);i=np.where(active)[0][np.argmax(speed[active])]
hold=(pt>=end)&(pt<end+20);rm=(pt>=rec)&(pt<end)
um=(st>=start+.15)&(st<rec);imax=np.where(um)[0][np.argmax(u[um])]
exact=(st>=start)&(st<rec)&(np.abs(u-target)<1e-6)
firstexact=st[exact][0]
def span(lo,hi):
 m=(pt>=lo)&(pt<hi)
 return dict(min_h=float(h[m].min()),max_h=float(h[m].max()),max_speed_kmh=float(speed[m].max()*3.6))
holdt=pt[hold];holdf=forward[hold];holdx=along[hold]
cross=np.flatnonzero(holdf<0)
logs=(RUN/'controller.log').read_text()
activerows=[]
for line in logs.splitlines():
 if 'stage=3 ' in line or 'stage=4 ' in line:
  activerows.append({k:float(x) for k,x in re.findall(r'(\w+)=([-\d.e+]+)',line)})
out={
 'speed_peak':{'kmh':float(speed[i]*3.6),'t_from_entry_s':float(pt[i]-start),'height_m':float(h[i]),'reached_300':bool(np.any(speed[active]>=300/3.6))},
 'transition':{'peak_collective':float(u[imax]),'peak_at_s':float(st[imax]-start),'first_exact_target_s':float(firstexact-start),
 'exact_target_duration_to_recovery_s':float(rec-firstexact),'fixed_height':span(firstexact,rec)},
 'signed_speed':{'recovery_min_mps':float(forward[rm].min()),'hold_observed_min_mps':float(holdf.min()),'hold_observed_first_negative_s':float(holdt[cross[0]]-end) if len(cross) else None,
 'hold_observed_max_backward_excursion_from_running_max_m':float(np.max(np.maximum.accumulate(holdx)-holdx)),
 'hold_observed_integrated_negative_speed_m':float(np.trapezoid(np.maximum(-holdf,0),holdt))},
 'diagnostics':{'active_rows':len(activerows),'eq_limited_rows':sum(x.get('eq_limited',0)!=0 for x in activerows),'max_horizontal_disturbance':max(x.get('horizontal_disturbance',0) for x in activerows),
 'max_source_clock_jumps':max(x.get('source_clock_jumps',0) for x in activerows),'controller_fault_lines':[l for l in logs.splitlines() if 'controller fault' in l.lower() or 'feedback stale' in l.lower()]}
}
def readcsv(name):return np.genfromtxt(RUN/'dynamics'/name,delimiter=',',names=True)
body=readcsv('T022_0_body_drag.csv');motors=[readcsv(f'T022_0_motor{i}.csv') for i in range(4)]
def matrix(a,names):return np.column_stack([a[k] for k in names])
def overlay(f,v):
 vv=np.sum(v*v,axis=1);parallel=np.sum(f*v,axis=1)[:,None]*v/np.maximum(vv[:,None],1e-12)
 return parallel+.25*(f-parallel)
bm=(body['sim_s']>=start)&(body['sim_s']<end)
v=matrix(body,['vx_flu','vy_flu','vz_flu'])[bm];actual=matrix(body,['fx_flu_N','fy_flu_N','fz_flu_N'])[bm]
nominal=np.column_stack([-.5*1.21*.19*np.hypot(v[:,0],v[:,1])*v[:,0],-.5*1.21*.19*np.hypot(v[:,0],v[:,1])*v[:,1],-.5*1.21*.0215*np.abs(v[:,2])*v[:,2]])
body_error=np.max(np.linalg.norm(overlay(nominal,v)-actual,axis=1))
body_work_error=np.max(np.abs(np.sum(nominal*v,axis=1)-np.sum(actual*v,axis=1)))
motor_err=[];motor_work=[]
for m in motors:
 mm=(m['sim_s']>=start)&(m['sim_s']<end)
 v=matrix(m,['relative_air_x_m_s','relative_air_y_m_s','relative_air_z_m_s'])[mm]
 force=matrix(m,['thrust_world_x_N','thrust_world_y_N','thrust_world_z_N'])[mm]
 axis=force/np.linalg.norm(force,axis=1)[:,None]
 nominal=-np.abs(m['force_omega_rad_s'][mm])[:,None]*8.06428e-5*(v-np.sum(v*axis,axis=1)[:,None]*axis)
 actual=matrix(m,['rotor_drag_world_x_N','rotor_drag_world_y_N','rotor_drag_world_z_N'])[mm]
 motor_err.append(float(np.max(np.linalg.norm(overlay(nominal,v)-actual,axis=1))))
 motor_work.append(float(np.max(np.abs(np.sum(nominal*v,axis=1)-np.sum(actual*v,axis=1)))))
# Interpolate all motor link velocities to one clock; average the four rotor links.
gt=motors[0]['sim_s'];avg=np.zeros((len(gt),3))
for m in motors:
 for j,k in enumerate(['relative_air_x_m_s','relative_air_y_m_s','relative_air_z_m_s']):avg[:,j]+=np.interp(gt,m['sim_s'],m[k])/4
gm=(gt>=start)&(gt<rec);gr=(gt>=rec)&(gt<end)
common_end=min(end+20,pt[-1],*[m['sim_s'][-1] for m in motors])
gh=(gt>=end)&(gt<common_end)
gforward=avg[:,1]*np.cos(heading)+avg[:,0]*np.sin(heading) # ENU -> NED horizontal
groundspeed=np.hypot(avg[:,0],avg[:,1])
out['gazebo_crosscheck']={'body_force_overlay_max_error_N':float(body_error),'body_work_preservation_max_error_W':float(body_work_error),
 'rotor_force_overlay_max_errors_N':motor_err,'rotor_work_preservation_max_errors_W':motor_work,
 'motor_mean_max_horizontal_speed_kmh':float(groundspeed[gm].max()*3.6),
 'motor_mean_recovery_min_forward_mps':float(gforward[gr].min()),
 'motor_mean_hold_observed_min_forward_mps':float(gforward[gh].min()),
 'motor_mean_vs_ekf_speed_rms_mps':float(np.sqrt(np.mean((groundspeed[gm]-np.interp(gt[gm],pt,speed))**2))),
 'common_post_hold_observation_s':float(common_end-end),
 'note':'Four rotor-link mean velocity crosscheck, not exact vehicle COM ground truth; post-Hold comparison is restricted to the common ULog/Gazebo interval.'}
outside=(gt>pt[-1])&(gt<=end+20)
out['gazebo_after_ulog_end']={
 'gazebo_extra_recording_s':float(max(0,gt[-1]-pt[-1])),
 'min_forward_mps':float(gforward[outside].min()) if np.any(outside) else None,
 'minimum_vertical_up_velocity_mps':float(avg[outside,2].min()) if np.any(outside) else None,
 'assessment':'Excluded from confirmed controlled-Hold interval: PX4 state/commands are no longer recorded. Large movement after log end may reflect simulator continuing after PX4 shutdown; this is not proof of normal 20-second Hold stability.'}
fs=(gt>=start+30)&(gt<start+39)
body_up=np.interp(gt,body['sim_s'],body['fz_world_N'])
rotor_up=sum(np.interp(gt,m['sim_s'],m['rotor_drag_world_z_N']) for m in motors)
thrust_up=sum(np.interp(gt,m['sim_s'],m['thrust_world_z_N']) for m in motors)
out['steady_force_balance_30_39s']={'weight_N':5*9.798261091,'body_aero_up_N':float(body_up[fs].mean()),'rotor_aero_up_N':float(rotor_up[fs].mean()),
 'total_aero_up_N':float((body_up+rotor_up)[fs].mean()),'rotor_thrust_up_N':float(thrust_up[fs].mean()),'total_up_N':float((body_up+rotor_up+thrust_up)[fs].mean())}
ulog=ULog(summary['ulog'],message_name_filter_list=['failsafe_flags','estimator_status_flags','failure_detector_status'])
out['ulog_dropouts']=[{'timestamp':x.timestamp,'duration':x.duration} for x in ulog.dropouts]
out['logged_warnings']=[{'t_from_entry_s':m.timestamp*1e-6-start,'message':m.message} for m in ulog.logged_messages if start<=m.timestamp*1e-6<end+20]
out['failure_detector_parameters']={k:float(v) for k,v in ulog.initial_parameters.items() if k in ['FD_FAIL_P','FD_FAIL_R','FD_FAIL_P_TTRI','CBRK_FLIGHTTERM','COM_LKDOWN_TKO']}
for name,keys in [('failsafe_flags',['attitude_invalid','local_altitude_invalid','local_position_invalid','local_velocity_invalid','offboard_control_signal_lost','fd_critical_failure','fd_motor_failure','fd_alt_loss']),
 ('estimator_status_flags',None),('failure_detector_status',None)]:
 try:a=ulog.get_dataset(name).data
 except KeyError:continue
 tm=a['timestamp']*1e-6;mask=(tm>=start)&(tm<end)
 if keys is None:keys=[k for k in a if k.startswith('fs_') or k.startswith('fd_')]
 out[name]={k:bool(np.any(a[k][mask])) for k in keys if k in a}
manifest=json.loads((RUN/'manifest.json').read_text())
out['snapshot_hashes_valid']=all(hashlib.sha256((RUN/f).read_bytes()).hexdigest()==h for f,h in manifest['files'].items())

# Separate initial DDS startup from the actual Offboard interval.
sync=data('timesync_status')
wallstart=np.interp(start,sync['timestamp']*1e-6,sync['remote_timestamp']*1e-6)
wallend=np.interp(end,sync['timestamp']*1e-6,sync['remote_timestamp']*1e-6)
allfaults=out['diagnostics'].pop('controller_fault_lines')
out['diagnostics']['all_run_fault_or_stale_lines']=allfaults
out['diagnostics']['active_fault_or_stale_lines']=[line for line in allfaults if (mt:=re.search(r'\[(\d+\.\d+)\]',line)) and wallstart<=float(mt[1])<=wallend]
a=ulog.get_dataset('failure_detector_status').data
ft=a['timestamp']*1e-6
flag=(ft>=start)&(ft<end)&a['fd_pitch'].astype(bool)
out['pitch_flag_interval']={'first_s':float(ft[flag][0]-start),'last_true_sample_s':float(ft[flag][-1]-start)} if np.any(flag) else None
out['diagnostics']['note']='Fault/stale rows are separated into full log and actual Offboard interval.'
above=active&(speed>=300/3.6)
above_ix=np.flatnonzero(above)
out['speed_peak']['first_300_s']=float(pt[above_ix[0]]-start) if len(above_ix) else None
out['speed_peak']['sampled_time_over_300_s']=float(np.sum(np.diff(pt)[above[:-1]]))
out['post_hold_observation_s']=float(min(20,pt[-1]-end))
out['target_collective']=target
out['interpretation']={
 'normal_handover_completed':summary['normal_handover_completed'],
 'reached_300':bool(np.any(above)),
 'recovery_reverse_observed':bool(np.any(forward[rm]<0)),
 'hold_reverse_observed':bool(np.any(holdf<0)),
 'pitch_failure_observed':bool(np.any(flag)),
 'force_definition':'25% of perpendicular aerodynamic component at the same state; not 25% of previous equilibrium vertical force.',
 'observation_limit':'Post-Hold duration is limited to the data actually recorded, up to 20 seconds.'}
# Compact view of actual EKF measurements and the Gazebo speed crosscheck.
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
fig,axs=plt.subplots(2,2,figsize=(12,7),constrained_layout=True)
axs[0,0].plot(pt-start,speed*3.6,label='PX4 EKF')
axs[0,0].plot(gt[gm]-start,groundspeed[gm]*3.6,'--',label='Gazebo rotor mean',alpha=.7)
axs[0,0].axhline(300,color='gray',ls=':');axs[0,0].set(ylabel='Horizontal speed [km/h]',title=f'Peak {speed[active].max()*3.6:.2f} km/h');axs[0,0].legend()
axs[0,1].plot(pt-start,h);axs[0,1].axhline(20,color='gray',ls=':');axs[0,1].set(ylabel='Height [m]',title='Altitude during flight and Hold')
axs[1,0].plot(st-start,u);axs[1,0].axhline(target,color='gray',ls=':');axs[1,0].set(ylabel='Normalized collective',title=f'{target:.0%} reached at +{firstexact-start:.2f} s')
axs[1,1].plot(pt-start,forward,label='PX4 signed forward speed')
gclose=(gt>=end-5)&(gt<common_end)
axs[1,1].plot(gt[gclose]-start,gforward[gclose],'--',label='Gazebo rotor mean')
axs[1,1].axhline(0,color='gray',ls=':');axs[1,1].set(ylabel='Signed forward speed [m/s]',title='Small reverse correction after Hold',ylim=(-.06,.7));axs[1,1].legend(fontsize=8)
for ax in axs.flat:
 ax.axvline(rec-start,color='orange',ls='--');ax.axvline(end-start,color='green',ls='--');ax.grid(alpha=.25);ax.set_xlabel('Seconds after Offboard entry')
 ax.set_xlim(0,min(end+20,pt[-1])-start)
axs[1,1].set_xlim(end-start-4,min(end+20,pt[-1])-start)
fig.suptitle(f'Actual T022 SITL: 25% aerodynamic support, {target:.0%} collective\nOrange: recovery | Green: actual PX4 Hold')
fig.savefig(OUT/'support25_review.png',dpi=150);plt.close(fig)

(OUT/'support25_review.json').write_text(json.dumps(out,indent=2))
print(json.dumps(out,indent=2))
