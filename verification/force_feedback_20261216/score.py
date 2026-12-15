"""Paired ULog and controller diagnostics from immutable SITL runs. No flight execution."""
from launch import *
import math,re
from pathlib import Path
import numpy as np
import pandas as pd
from pyulog import ULog
def field(s,name):
    v=re.search(r'(?:^| )'+re.escape(name)+r'=([-+0-9.eE]+)',s)
    return float(v[1]) if v else np.nan
def rms(x):return np.sqrt(np.mean(x*x)) if len(x) else np.nan
def ma(x):return np.mean(abs(x)) if len(x) else np.nan
def when(mask,t):return t[np.argmax(mask)] if mask.any() else np.nan
def held(time,values,grid):
    idx=np.searchsorted(time,grid,side='right')-1
    assert idx.min()>=0
    return values[idx]
def avg_abs_dev(x):
    return rms(x[10:-10]-np.convolve(x,np.ones(21)/21,'valid')) if len(x)>21 else np.nan
def pitch(a,key):
    w,x,y,z=[a[key+f'[{i}]'].astype(float) for i in range(4)]
    return np.degrees(np.arcsin(np.clip(2*(w*y-z*x),-1,1)))
def verify(d,k,new):
    m=read(d/'manifest.json');b=read(RUNS/cases[k]/'manifest.json')
    assert all(m[key]==b[key] for key in ('parameters','simulation_config','field_plant','experiment','automated_validation','px4_binary_sha256','drag_validation'))
    assert all(sha(d/key)==h for key,h in m['files'].items())
    expected=b['files'].copy()
    if new:
        expected.update(read(R/'serial_plan.json')['new'])
        assert m['force_feedback']['plan']==sha(R/'serial_plan.json')
    assert expected==m['files']
    assert expected['controller.yaml']==plan['yaml']
    assert m['drag_validation']['case']==k
    r=read(d/'automated_result.json')
    assert r['software_only']
    assert r['loaded_motor_paths']==[str(d/'plugins/libAmaxLoadedMotor.so')]
    assert r['loaded_scheduler_paths']==[str(d/'plugins/libThrottleSchedulerPX4.so')]
    return r
def score(d,k,new):
    r=verify(d,k,new);met=r['full_flight_metrics']
    cl=log(d/'controller.log')
    lines=cl.splitlines()
    def wall(l):return float(re.search(r'\[(\d+\.\d+)\]',l)[1])
    origin=next(wall(l) for l in lines if 'RC Offboard entry confirmed' in l)
    def event(item):return next((wall(l)-origin for l in lines if item in l and wall(l)>=origin),np.nan)
    brake=event('Controlled recovery:'); priority=event('speed_priority=1')
    ds=[l for l in lines if 'stage=3 ' in l and wall(l)>=origin]
    stime=np.array([wall(l)-origin for l in ds])
    dob=np.array([field(l,'vertical_disturbance') for l in ds])
    ul=ULog(str(next(d.rglob('*.ulg'))),message_name_filter_list=['vehicle_status','vehicle_local_position','vehicle_attitude','vehicle_attitude_setpoint'])
    st,pos,att,sp=[ul.get_dataset('vehicle_'+v).data for v in ['status','local_position','attitude','attitude_setpoint']]
    on=int(st['timestamp'][st['nav_state']==14][0])
    off=int(st['timestamp'][(st['timestamp']>on)&(st['nav_state']!=14)][0])
    dur=(off-on)*1e-6
    def ts(q):return (q['timestamp'].astype(np.int64)-on)*1e-6
    t=ts(pos);tu=ts(sp);ta=ts(att)
    alt=-pos['z'].astype(float)-met['reference_height_m']
    vz=-pos['vz'].astype(float)
    speed=np.hypot(pos['vx'],pos['vy'])*3.6
    cmd=-sp['thrust_body[2]'].astype(float)
    ang=pitch(att,'q');psp=pitch(sp,'q_d')
    end=min(dur,brake) if np.isfinite(brake) else dur
    act=(t>=0)&(t<end);ua=(tu>=0)&(tu<end)
    tr=(t>=0)&(t<min(end,priority if np.isfinite(priority) else 10))
    first=act&(t<10)
    assert np.any(first) and np.any(ua)
    grid=np.arange(0,dur,.02)
    h=np.interp(grid,t,alt);p=np.interp(grid,ta,ang)
    u=held(tu,cmd,grid);pq=held(tu,psp,grid)
    trace=pd.DataFrame(dict(case=k,variant='feedback' if new else 'baseline',time_s=grid,h_m=h,vup=np.interp(grid,t,vz),kmh=np.interp(grid,t,speed),pitch=p,pitch_sp=pq,collective=u))
    first10=grid<min(10,end)
    # First 1 s inside +/-0.2 m after worst first-10s excursion, no credit after braking.
    pk_t=t[first][np.argmax(abs(alt[first]))]
    ok=(abs(h)<=.2)&(grid>=pk_t)&(grid<end)
    settle=when(np.convolve(ok.astype(int),np.ones(50,dtype=int),'valid')==50,grid) if len(grid)>=50 else np.nan
    up=when(ua&(cmd>=.8499),tu)
    steady=(grid>=10)&(grid<min(25,end))
    hi=(tu>=10)&(tu<min(25,end))
    motor=[np.loadtxt(d/f'dynamics/T022_0_motor{i}.csv',delimiter=',',skiprows=1,usecols=[0,21]) for i in range(4)]
    msel=(motor[0][:,0]*1e6>=on)&(motor[0][:,0]*1e6<off)
    rpm=np.maximum.reduce([m[:,1] for m in motor])[msel]
    assert len(rpm)
    flag='Failsafe activated' in log(d/'px4_console.log')
    locked=(grid>=12)&(grid<25)
    locked_cmd=(tu>=12)&(tu<25)
    result=dict(locked_rms=rms(h[locked]),locked_abs=max(abs(h[locked]),default=np.nan),
        locked_cmd_pp=100*max(abs(cmd[locked_cmd]-.85),default=np.nan),
        locked_dob=rms(dob[(stime>=12)&(stime<25)]),case=k,variant='feedback' if new else 'baseline',run=d.name,
        kb=plan['cases'][k][0],kr=plan['cases'][k][1],kj=plan['cases'][k][2],
        checks=len(r['checks']),passed=r['passed'],failures=' / '.join(j['name'] for j in r['checks'] if not j['passed']),
        brake_reason=' / '.join(r['brake_reason']),normal_hold='Low-speed level dwell complete' in cl,
        failsafe=flag,peak_kmh=met['max_speed_kmh'],stop_m=met['stopped_forward_m'],max_forward=met['max_forward_m'],
        full_min=met['height_min_delta_m'],full_max=met['height_max_delta_m'],
        full_abs=max(abs(met['height_min_delta_m']),abs(met['height_max_delta_m'])),
        last_h=met['last_height_error_m'],last_speed=met['last_speed_mps'],
        tr_min=min(alt[tr]),tr_max=max(alt[tr]),tr_abs=max(abs(alt[tr])),tr_rms=rms(alt[tr]),
        first10_min=min(alt[first]),first10_max=max(alt[first]),first10_abs=max(abs(alt[first])),first10_rms=rms(alt[first]),
        first10_vz=max(abs(vz[first])),t_peak=pk_t,settled_at=settle,recover_s=settle-pk_t,
        pitch_ripple=avg_abs_dev(p[first10]),pitch_sp_ripple=avg_abs_dev(pq[first10]),u_ripple_pp=100*avg_abs_dev(u[first10]),
        priority_ripple=avg_abs_dev(p[steady]),h_priority_rms=rms(h[steady]),h_priority_abs=max(abs(h[steady]),default=np.nan),
        priority_cmd_err_pp=100*ma(cmd[hi]-.85),u_max=max(cmd[ua]),target_s=up,priority_s=priority,
        brake_s=brake,hold_s=dur,hold_v=np.interp(dur,t,speed)/3.6,
        dob_peak=max(abs(dob),default=np.nan),dob_ma=ma(dob),dob_rms=rms(dob),dob10_rms=rms(dob[stime<10]),
        dob_steady_rms=rms(dob[(stime>=10)&(stime<25)]),dob_samples=len(dob),rpm=max(rpm),above_s=.02*sum(rpm>16666.666667))
    if new:
        y=pd.read_csv(d/'feedback.csv')
        assert len(y)>0 and np.isfinite(y.values).all() and y.t.is_monotonic_increasing
        assert y.drag_gain.between(.5,1.5).all() and y.corrected_N.min()>=0
        q=y[y.recovery==0].copy()
        assert q.updated.mean()>.90
        p=q[q.priority==1]
        steadyq=q[(q.t>=10)&(q.t<25)]
        both=(q.vertical_delta_mps2.abs()>.05)&(q.vertical_dob.abs()>.05)
        same=(q.vertical_delta_mps2*q.vertical_dob>0)&both
        # Use the previous DOB state to avoid algebraic self-scoring. Time-weighted
        # 0.5 s windows approximate velocity increments including sensor/clock noise.
        q['nominal_res']=q.innovation+q.vertical_delta_mps2
        q['corrected_res']=q.innovation
        q['joint_res']=q.innovation-q.vertical_dob.shift(1,fill_value=0.)
        cols=['nominal_res','corrected_res','joint_res']
        bins=(q.t/.5).astype(int)
        w=q.dt.groupby(bins).sum()
        block=q[cols].mul(q.dt,axis=0).groupby(bins).sum().div(w,axis=0)
        block=block[(w>=.44)&(w<=.56)]
        for phase,lo,hi in [('active',0,1.e6),('early',0,10),('fast',10,25)]:
            block_phase=block[(block.index*.5>=lo)&(block.index*.5<hi)]
            for name in cols:result[phase+'_'+name]=rms(block_phase[name].values)
        result['time_guarded']=float((q.dt.diff().abs()>.025).sum())
        # Same direction is a screening signal only. An independent force reference is needed for overcompensation.
        result.update(samples=len(q),update_pct=100*q.updated.mean(),dt_med_ms=1000*q.dt.median(),
            gain_min=q.drag_gain.min(),gain_max=q.drag_gain.max(),adjust_mae_N=ma((q.corrected_N-q.lut_N).values),
            adjust_peak_N=max(abs(q.corrected_N-q.lut_N)),vertical_model_change_rms=rms(q.vertical_delta_mps2.values),
            high_rate_dob_rms=rms(q.vertical_dob.values),high_rate_dob_max=q.vertical_dob.abs().max(),
            same_sign_pct=100*same.mean(),frozen_pct=100*q.frozen.mean(),priority_exact_s=p.t.min(),
            priority_max_error_pp=100*(p.cmd-.85).abs().max(),priority_end_error_pp=100*(p.cmd-.85).abs().iloc[-1] if len(p) else np.nan,
            priority_last_dob=steadyq.vertical_dob.mean(),priority_last_correction=steadyq.vertical_delta_mps2.mean())
    return result,trace
def run():
    freeze()
    scores=[];traces=[]
    trials=history()
    for k,b in cases.items():
        rows=[i for i in trials if i['case']==k and not i['issue']]
        if not rows:continue
        assert len(rows)==1 and rows[0]['workers']==1
        for new,folder in [(False,b),(True,rows[0]['run'])]:
            result,trace=score(RUNS/folder,k,new)
            scores.append(result);traces.append(trace)
        print(k,*(f"{s['passed']}  h10={s['first10_abs']:.3f} full={s['full_abs']:.3f} speed={s['peak_kmh']:.2f} dob={s['dob_rms']:.3f}" for s in scores[-2:]),flush=True)
    if not scores:return
    v=pd.DataFrame(scores)
    v.to_csv(R/'metrics.csv',index=False,encoding='utf-8-sig')
    pd.concat(traces).to_csv(R/'traces.csv',index=False,float_format='%.7f',encoding='utf-8-sig')
    z=v.set_index('case').select_dtypes(include='number').columns
    a=v[v.variant=='baseline'].set_index('case')[z];b=v[v.variant=='feedback'].set_index('case')[z]
    (b-a).dropna(axis=1,how='all').to_csv(R/'delta.csv',encoding='utf-8-sig')
    print('pairs',len(a))
if __name__=='__main__':run()

