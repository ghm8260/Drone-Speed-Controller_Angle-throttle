"""Check unmodified controller images and online estimation against recorded inputs and Gazebo."""
from compare import *
from live import runs,lock,BUILD,sha,read,CASES
import re
def stats(row):
    key=row['case'];d=RUNS/row['run']
    m=read(d/'manifest.json')
    meta=read(d/'shadow_fixture.json')
    src=RUNS/meta['source']
    assert m['files']==read(src/'manifest.json')['files']
    assert all(sha(d/path)==h for path,h in m['files'].items())
    assert sha(d/'controller')==sha(BUILD.parent/'amax_lut_build/controller')
    assert sha(d/'controller.yaml')==sha(RUNS/'lut_amax2826_hj814_tu/controller.yaml')
    assert meta['harness']==sha(HERE.parent/'amax_closed_loop_20261215/closed_loop.py')
    raw=read(d/'automated_result.json')
    cl=(d/'controller.log').read_text().splitlines()
    def first(k):
        return next((float(line.split('[')[2].split(']')[0]) for line in cl if k in line),None)
    origin=first('RC Offboard entry confirmed')
    def rel(k):
        tm=first(k)
        return tm-origin if tm else None
    braking=rel('Controlled recovery:')
    ul=next(d.rglob('*.ulg'))
    x,on,off=inputs(d,ul)
    y,check=compare(x)
    t,T,D,axis,_,_=labels(d,on,off)
    ids=past(np.round(x.ts,6),t)
    before=t<(braking or off)
    gg=raw['full_flight_metrics']
    def mae(a,b):return float(np.mean(abs(a-b)))
    motors=[np.loadtxt(d/f'dynamics/T022_0_motor{i}.csv',skiprows=1,delimiter=',',usecols=[0,2,8,21,22]) for i in range(4)]
    keep=(motors[0][:,0]>=on)&(motors[0][:,0]<on+off)
    rpm=np.maximum.reduce([p[:,3] for p in motors])[keep]
    assert len(rpm)==len(t)
    info=dict(case=key,mode=meta['mode'],run=d.name,flight_pass=raw['passed'],count=len(raw['checks']),
        failures=' / '.join(ch['name'] for ch in raw['checks'] if not ch['passed']),controller=m['files']['controller'],yaml=m['files']['controller.yaml'],
        peak_kmh=gg['max_speed_kmh'],h_min=gg['height_min_delta_m'],h_max=gg['height_max_delta_m'],stop_m=gg['stopped_forward_m'],
        initial=raw['first_sent_collective'],max_command=float(x.command[x.tu>=0].max()),priority_s=rel('speed_priority=1'),brake_s=braking,hold_s=off,
        brake=' / '.join(raw.get('brake_reason',[])),normal_handover=rel('Low-speed level dwell complete') is not None,
        ulog_samples=check['samples'],ulog_native_error=check['max_thrust_N'],rpm=rpm.max(),above_s=float(np.sum(rpm>16666.6666666667)*.02),
        ulog_lut_mae=mae(T[before],y[ids[before],3]),ulog_adjusted_mae=mae(T[before],y[ids[before],5]))
    if meta['mode']=='disabled':
        assert not (d/'shadow_samples.csv').exists()
        return info,None
    assert sha(d/'shadow')==meta['binary']==sha(BUILD/'shadow')
    el=pd.read_csv(d/'shadow_events.csv');s=pd.read_csv(d/'shadow_samples.csv',float_precision='round_trip')
    cmd=pd.read_csv(d/'shadow_commands.csv',float_precision='round_trip')
    assert el.event.tolist()==['entry','exit'], el
    assert (s.segment==1).all() and (s.origin==el['at'].iloc[0]).all()
    base=int(s.origin.iloc[0])
    assert (np.diff(s['at'])==8000).all()
    assert (s[['pos_rx','att_rx','cmd_rx']].values<=s['at'].values[:,None]).all()
    ti=(s['at'].to_numpy()-base)*1.e-6
    tc=(cmd['at'].to_numpy()-base)*1.e-6
    a=Sensors(ti,s[['vx','vy','vz']].to_numpy(),ti,s[['q0','q1','q2','q3']].to_numpy(),tc,cmd.command.to_numpy())
    # Live inputs use the last available quaternion/velocity on each diagnostic tick.
    ref=reference(a)
    diff=np.max(np.abs(ref-s[['at','motor','axial','lut','gain','thrust','dx','dy','dz']].assign(at=ti).to_numpy()),axis=0)
    assert diff.max()<1e-7, diff
    # Gazebo audit time is steady_clock at each physics step, in the same isolated kernel.
    wall=np.mean(np.stack([p[keep,1] for p in motors]),axis=0)
    real_time=s['at'].to_numpy()*1.e-6
    sel=(wall>=real_time[0])&(wall<=real_time[-1])&before
    jj=past(real_time,wall[sel])
    ts=s.iloc[jj]
    assert np.isfinite(s.values).all()
    assert np.all(np.diff(wall)>0)
    test=wall[sel]-real_time[jj]
    assert test.max()<.008001
    # Repeat with the first moment a computed value is available, including timer jitter.
    ready=real_time+s.lag_us.to_numpy()*1e-6+s.compute_ns.to_numpy()*1e-9
    ready=np.maximum.accumulate(ready)
    ok=(wall>=ready[0])&(wall<=ready[-1])&before
    online=s.iloc[past(ready,wall[ok])]
    tau=t[ok]
    err=online.thrust.to_numpy()-T[ok]
    priority=info['priority_s']
    if priority is not None:
        early=tau<priority
        late=~early
        end=tau>braking-5
        info.update(pre_priority_mae=np.abs(err[early]).mean(),priority_mae=np.abs(err[late]).mean(),
                    priority_bias=err[late].mean(),final_5s_bias=err[end].mean(),peak_time=tau[np.argmax(abs(err))])
    info.update(available_lut_mae=mae(online.lut.values,T[ok]),
        available_mae=mae(online.thrust.values,T[ok]),available_coverage=ok.sum()/before.sum(),
        available_peak=float(abs(online.thrust.values-T[ok]).max()),available_rmse=float(np.sqrt(np.mean((online.thrust.values-T[ok])**2))),
        gain_min=s.gain.min(),gain_max=s.gain.max(),max_correction_N=float(abs(s.thrust-s.lut).max()))
    info.update(live_count=len(s),gap_count=int((np.diff(s['at'])!=8000).sum()),live_max_delta_N=diff[5],live_max_gain_diff=diff[4],live_cpp_python_max=diff.max(),
       peak_cmd_age_ms=(s['at']-s.cmd_rx).max()/1000,peak_pos_age_ms=(s['at']-s.pos_rx).max()/1000,
       peak_att_age_ms=(s['at']-s.att_rx).max()/1000,live_common_mae=mae(ts.thrust.values,T[sel]),live_lut_mae=mae(ts.lut.values,T[sel]),
       coverage=sel.sum()/before.sum(),live_count_scored=int(sel.sum()),compute_median_us=np.median(s.compute_ns)/1000,
       compute_p99_us=np.percentile(s.compute_ns,99)/1000,compute_max_us=s.compute_ns.max()/1000,emit_p99_ms=np.percentile(s.lag_us,99)/1000,
       emit_max_ms=float(s.lag_us.max()/1000),span_s=ti[-1],aligned_max_ms=test.max()*1000)
    tr=pd.DataFrame(dict(case=key,t=t[sel],actual_N=T[sel],lut_N=ts.lut.values,live_N=ts.thrust.values,ulog_N=y[ids[sel],5],gain=ts.gain.values,
         compute_us=ts.compute_ns.values/1000,age_ms=test*1000))
    return info,tr
def all_cases():
    lock()
    meta=[];trace=[]
    for row in runs():
        if row['issue'] or not row['diagnostic']:continue
        i,t=stats(row);meta.append(i)
        print(i['case'],i['flight_pass'],i['ulog_adjusted_mae'],i.get('live_count'),i.get('live_cpp_python_max'),i.get('coverage'),i.get('live_lut_mae'),i.get('live_common_mae'),flush=True)
        if t is not None:trace.append(t)
    v=pd.DataFrame(meta)
    if len(v):v.to_csv(OUT/'flights.csv',encoding='utf-8-sig',index=False)
    if trace:pd.concat(trace,ignore_index=True).to_csv(OUT/'live_trace.csv',index=False,encoding='utf-8-sig')
    return v
if __name__=='__main__':all_cases()

