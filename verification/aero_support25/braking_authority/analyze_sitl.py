from pathlib import Path
import sys,json,re,hashlib,os
import numpy as np,yaml
from pyulog import ULog
HERE=Path(__file__).resolve().parent
RUN=Path(sys.argv[1]) if len(sys.argv)>1 else Path((HERE/'latest_validation.txt').read_text().strip())
OUT=RUN/os.environ.get('VELOCITY_ANALYSIS_DIR','analysis_braking_authority');OUT.mkdir(exist_ok=True)
u=ULog(str(next(RUN.rglob('*.ulg'))))
def get(n):return u.get_dataset(n).data
def tm(d):return np.asarray(d['timestamp'],dtype=float)*1e-6
def stats(a):
 return {'min':float(np.min(a)),'max':float(np.max(a)),'mean':float(np.mean(a))}
def mask(t,a,b):return (t>=a)&(t<b)
status=get('vehicle_status');nt=tm(status);nav=status['nav_state']
ids=np.flatnonzero(nav==14);assert len(ids)
i=ids[0];j=ids[-1]+1;assert j<len(nt)
start=float(nt[i]);end=float(nt[j]);assert nav[j]==4
sy=get('timesync_status');sx=tm(sy);sw=sy['remote_timestamp'].astype(float)*1e-6;assert np.all(np.diff(sw)>0)
def wall2sim(w):return float(np.interp(w,sw,sx))
events=[];rows=[]
for line in (RUN/'controller.log').read_text().splitlines():
 m=re.search(r'\[(\d+\.\d+)\]',line)
 if not m:continue
 t=wall2sim(float(m[1]))
 if 'stage=' in line:rows.append({'t':t,**{k:float(v) for k,v in re.findall(r'(\w+)=([-\d.e+]+)',line)}})
 else:events.append({'t':t,'line':line})
entry=next(x for x in events if 'Captured height reference' in x['line'])
recovery=next(x for x in events if 'Controlled recovery:' in x['line']);rec=recovery['t']
ref=next(x['h_ref'] for x in rows if x.get('stage')==3)
po=get('vehicle_local_position');pt=tm(po);speed=np.hypot(po['vx'],po['vy']);h=-po['z']-ref;vup=-po['vz']
at=get('vehicle_attitude');atime=tm(at);q=np.column_stack([at[f'q[{k}]'] for k in range(4)]).astype(float)
q/=np.linalg.norm(q,axis=1)[:,None]
for k in range(1,len(q)):
 if q[k]@q[k-1]<0:q[k]*=-1
yaw=np.unwrap(np.arctan2(2*(q[:,0]*q[:,3]+q[:,1]*q[:,2]),1-2*(q[:,2]**2+q[:,3]**2)))
heading=float(np.interp(entry['t'],atime,yaw));cs=np.cos(heading);sn=np.sin(heading)
dist=(po['x']-np.interp(entry['t'],pt,po['x']))*cs+(po['y']-np.interp(entry['t'],pt,po['y']))*sn
forward=po['vx']*cs+po['vy']*sn
pitch=np.degrees(np.arcsin(np.clip(2*(q[:,0]*q[:,2]-q[:,3]*q[:,1]),-1,1)))
sp=get('vehicle_attitude_setpoint');st=tm(sp);col=-sp['thrust_body[2]']
qd=np.column_stack([sp[f'q_d[{k}]'] for k in range(4)]).astype(float);qd/=np.linalg.norm(qd,axis=1)[:,None]
qa=np.column_stack([np.interp(st,atime,q[:,k]) for k in range(4)]);qa/=np.linalg.norm(qa,axis=1)[:,None]
error=np.degrees(2*np.arccos(np.clip(abs(np.sum(qa*qd,axis=1)),0,1)))
pd=np.degrees(np.arcsin(np.clip(2*(qd[:,0]*qd[:,2]-qd[:,3]*qd[:,1]),-1,1)))
nextmode=np.flatnonzero((nt>end)&(nav!=4))
holdend=min(end+30,float(pt[-1]),float(nt[nextmode[0]]) if len(nextmode) else float(pt[-1]))
am=mask(pt,start,rec);rm=mask(pt,rec,end);hm=mask(pt,end,holdend);sm=mask(st,rec,end-.02)
ac=get('actuator_motors');act=tm(ac);cam=get('control_allocator_status');cat=tm(cam)
motor=np.column_stack([ac[f'control[{k}]'] for k in range(4)])
cm=mask(cat,rec,end);sat=np.column_stack([cam[f'actuator_saturation[{k}]'] for k in range(4)])
threshold={}
for v in [200,250,280,290,295,299,300]:
 ids=np.flatnonzero(am&(speed*3.6>=v))
 threshold[str(v)]=float(pt[ids[0]]-start) if len(ids) else None
stop=None
for k in np.flatnonzero(hm&(speed<.1)):
 if holdend<pt[k]+1:break
 if np.max(speed[mask(pt,pt[k],pt[k]+1)])<.1:stop=k;break
br=[x for x in rows if x.get('stage')==4]
cfg=yaml.safe_load((RUN/'controller.yaml').read_text())['velocity_offboard']['ros__parameters']
maxdist=float(dist[mask(pt,start,holdend)].max())
result={'run':str(RUN),'scope':'actual PX4/Gazebo SITL flight','reference_height_m':ref,
 'entry_s':start,'hold_s':end,'brake_after_entry_s':rec-start,'hold_after_entry_s':end-start,
 'peak_kmh':float(speed[am].max()*3.6),'threshold_s':threshold,
 'active_height_error_m':stats(h[am]),'brake_height_error_m':stats(h[rm]),'brake_vertical_up_mps':stats(vup[rm]),
 'brake_distance_m':float(np.interp(rec,pt,dist)),'hold_distance_m':float(np.interp(end,pt,dist)),
 'maximum_distance_m':maxdist,'remaining_m':cfg['forward_distance_limit_m']-maxdist,
 'stop_distance_m':float(dist[stop]) if stop is not None else None,
 'stop_after_entry_s':float(pt[stop]-start) if stop is not None else None,
 'hold_observed_s':holdend-end,'hold_height_error_m':stats(h[hm]),
 'hold_speed_mps':stats(speed[hm]),'brake_min_forward_mps':float(forward[rm].min()),
 'hold_min_forward_mps':float(forward[hm].min()),'hold_max_backward_excursion_m':float((np.maximum.accumulate(dist[hm])-dist[hm]).max()),
 'brake_collective':stats(col[sm]),'brake_attitude_error_deg':stats(error[sm]),'brake_pitch_deg':stats(pitch[mask(atime,rec,end)]),
 'brake_motor_min':float(motor[mask(act,rec,end)].min()),'brake_motor_max':float(motor[mask(act,rec,end)].max()),
 'motor_lower_saturation_samples':int(np.any(sat[cm]<0,axis=1).sum()),
 'motor_upper_saturation_samples':int(np.any(sat[cm]>0,axis=1).sum()),
 'unachieved_torque_samples':int(np.sum(cam['torque_setpoint_achieved'][cm]==0)),
 'unachieved_thrust_samples':int(np.sum(cam['thrust_setpoint_achieved'][cm]==0)),
 'brake_floor_sampled':stats([x.get('brake_floor',0) for x in br]),
 'authority_limited_rows':sum(x.get('brake_authority',1)<.999 for x in br),
 'dob_frozen_rows':sum(x.get('dob_frozen',0)!=0 for x in br),
 'recovery_reason':recovery['line'],
 'normal_hold_event':any('Low-speed level dwell complete' in x['line'] for x in events),
 'fault_events':[x['line'] for x in events if start<=x['t']<end and ('fault' in x['line'].lower() or 'Disabled:' in x['line'])],
 'px4_failsafe':bool(np.any(status['failsafe'][mask(nt,start,end)])),
 'cfg':cfg}
fd=get('failure_detector_status')
result['fd_pitch']=bool(np.any(fd['fd_pitch'][mask(tm(fd),start,end)]))
man=json.loads((RUN/'manifest.json').read_text())
result['snapshot_hashes_valid']=all(hashlib.sha256((RUN/f).read_bytes()).hexdigest()==sha for f,sha in man['files'].items())
checks={
 'normal Hold event':result['normal_hold_event'],
 'no motor saturation':result['motor_lower_saturation_samples']==0 and result['motor_upper_saturation_samples']==0,
 'torque and thrust achieved':result['unachieved_torque_samples']==0 and result['unachieved_thrust_samples']==0,
 'attitude tracking below 15 degrees':result['brake_attitude_error_deg']['max']<15,
 'inside forward boundary':maxdist<cfg['forward_distance_limit_m'],
 'stopped below 0.1 m/s for 1 s':stop is not None,
 'Hold observation at least 30 s':holdend-end>=30,
 'no braking reverse motion':result['brake_min_forward_mps']>=0,
 'no PX4 or controller fault':not result['px4_failsafe'] and not result['fault_events'] and not result['fd_pitch'],
 'snapshot hashes valid':result['snapshot_hashes_valid'],
 'vertical speed below hard limit':max(abs(result['brake_vertical_up_mps']['min']),abs(result['brake_vertical_up_mps']['max']))<cfg['maximum_vertical_speed_mps'],
 'height within recovery envelope':max(abs(result['active_height_error_m']['min']),abs(result['active_height_error_m']['max']),abs(result['brake_height_error_m']['min']),abs(result['brake_height_error_m']['max']))<cfg['recovery_height_trigger_m']}
result['checks']={key:bool(value) for key,value in checks.items()}
result['passed']=all(checks.values())
result['hold_observation_complete']=bool(holdend-end>=30)
result['strict_pass_failure_reasons']=[key for key,value in checks.items() if not value]
early=mask(st,rec,min(end,rec+3))
early_u=col[early];early_t=st[early]
rise=early_u-np.minimum.accumulate(early_u)
peak=int(np.argmax(rise));dip=int(np.argmin(early_u[:peak+1]))
result['early_thrust_rebound']={'window_s':3,'rise':float(rise[peak]),
 'dip':float(early_u[dip]),'peak_after_dip':float(early_u[peak]),
 'dip_after_brake_s':float(early_t[dip]-rec),'peak_after_brake_s':float(early_t[peak]-rec)}
ids=np.flatnonzero(sm);k=ids[np.argmax(error[sm])]
result['peak_tracking_detail']={'after_brake_s':float(st[k]-rec),
 'actual_pitch_deg':float(np.interp(st[k],atime,pitch)),'command_pitch_deg':float(pd[k])}
result['brake_duration_s']=end-rec
(OUT/'summary.json').write_text(json.dumps(result,indent=2))
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
fig,axs=plt.subplots(3,2,figsize=(12,10),layout='constrained')
win=mask(pt,start,holdend);bw=mask(st,rec,min(end,rec+7));aw=mask(atime,rec,min(end,rec+7))
axs[0,0].plot(dist[win],speed[win]*3.6);axs[0,0].axvline(1700,c='orange',ls='--');axs[0,0].axvline(2000,c='red',ls=':')
axs[0,0].set(xlabel='Forward distance (m)',ylabel='Speed (km/h)')
axs[0,1].plot(pt[win]-start,h[win]);axs[0,1].set(xlabel='After Offboard entry (s)',ylabel='Height error (m)')
axs[1,0].plot(st[bw]-rec,col[bw]*100,label='Collective');axs[1,0].plot([x['t']-rec for x in br],[x.get('brake_floor',0)*100 for x in br],'.--',label='Floor (1 Hz)')
axs[1,0].set(xlabel='After braking (s)',ylabel='Command (%)',xlim=(0,7));axs[1,0].legend()
axs[1,1].plot(atime[aw]-rec,pitch[aw],label='Actual');axs[1,1].plot(st[bw]-rec,pd[bw],'--',label='Desired');axs[1,1].set(xlabel='After braking (s)',ylabel='Pitch (deg)');axs[1,1].legend()
mw=mask(act,rec,min(end,rec+7))
for k in range(4):axs[2,0].plot(act[mw]-rec,motor[mw,k]*100,label=str(k))
axs[2,0].set(xlabel='After braking (s)',ylabel='Individual motor commands (%)');axs[2,0].legend()
late=mask(pt,end-3,holdend);axs[2,1].plot(pt[late]-end,forward[late]);axs[2,1].axhline(0,c='black',ls=':')
axs[2,1].set(xlabel='Relative to PX4 Hold (s)',ylabel='Forward speed (m/s)')
for z in axs.flat:z.grid(alpha=.25)
fig.suptitle('PX4 / Gazebo SITL | 85% collective / aero25 / brake1700 / boundary2000')
fig.savefig(OUT/'flight.png',dpi=150);plt.close(fig)
print(json.dumps({k:v for k,v in result.items() if k!='cfg'},indent=2))
