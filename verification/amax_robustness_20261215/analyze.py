"""Read-only evaluation of each isolated run. ROS diagnostics are ~1 Hz; ULog timestamps are simulation time."""
from matrix import HERE,ROOT,SRC,SDF,BASE,CASES,sha,render,original,PAT
import math,json,re,csv,sys
from pathlib import Path
import numpy as np
from pyulog import ULog

runs=ROOT/'sitl/runs'
def read(p):return p.read_text(errors='replace') if p.exists() else ''
def load(p):return json.loads(p.read_text())
def span(a):
    return [float(min(a)),float(max(a))] if len(a) else [None,None]
def field(line,k):
    hit=re.search(r'(?:^| )'+re.escape(k)+r'=([-0-9.e+]+)',line)
    return float(hit[1]) if hit else None

def report(d):
    run=load(d/'manifest.json')
    meta=run['robustness']
    case=meta['case']
    kt,kj=CASES[case]
    execution=load(d/'execution.json')
    assert (kt,kj)==(meta['KT'],meta['KJ'])
    assert all(run[k]==BASE[k] for k in ['parameters','simulation_config','field_plant','experiment','automated_validation','px4_binary_sha256','thrust_predictor'])
    assert {k:v for k,v in run['files'].items() if k!=SDF}=={k:v for k,v in BASE['files'].items() if k!=SDF}
    assert all(sha(d/k)==v for k,v in run['files'].items())
    assert (d/SDF).read_text()==render(kt,kj)
    log=read(d/'controller.log')
    console=read(d/'px4_console.log')
    result=load(d/'automated_result.json') if (d/'automated_result.json').is_file() else {}
    active=[l for l in log.splitlines() if 'stage=3 ' in l]
    recover=[l for l in log.splitlines() if 'stage=4 ' in l]
    diag=active+recover
    def vals(key,lines=active):return [field(l,key) for l in lines if field(l,key)!=None]
    def wall(l):return float(re.search(r'\[(\d+\.\d+)\]',l)[1])
    start=next((wall(l) for l in log.splitlines() if 'RC Offboard entry confirmed' in l),None)
    def event(msg):
        return next((wall(l)-start for l in log.splitlines() if msg in l),None) if start else None
    def first(key,target):
        return next((wall(l)-start for l in active if (field(l,key) or 0)>=target),None) if start else None
    error=result.get('error','') or ('' if result else 'no test result')
    stops=re.findall(r'Disabled: (.*?)\. Confirm Hold',log)
    brakes=re.findall(r'Controlled recovery: (.*?);',log)
    out=dict(id=case,kt=kt,kj=kj,run=d.name,workers=execution['workers'],duration=execution['seconds'],
             auto_pass=result.get('passed',False),checks_failed=[x['name'] for x in result.get('checks',[]) if not x['passed']],
             error=error,stop=stops,brake=brakes,px4_failsafe='Failsafe activated' in console,
             recovery_s=event('Controlled recovery:'),handover='Low-speed level dwell complete' in log,
             progress=max(vals('progress'),default=0),complete_s=first('progress',1),priority_s=first('speed_priority',1),
             start_height=result.get('full_flight_metrics',{}).get('reference_height_m'),
             dob_range=span(vals('vertical_disturbance',diag)),dob_frozen=sum(vals('dob_frozen',diag)),
             acc_limited=sum(vals('acc_limited',diag)),paused=sum(vals('paused')),coord_limited=sum(vals('coordination_limited')),
             active_samples=len(active),total_samples=len(diag),min_coord=min(vals('coordination_scale'),default=None),
             predicted_error=span(vals('predicted_acc_error',diag)),diagnostic_motor_min=span(vals('motor_min',recover)),
             same_inputs=True,hold_s=None)
    def invalid(reason):
        out.update(classification='invalid',invalid_reason=reason)
        return out
    if execution['workers']!=1:return invalid('parallel setup excluded')
    if 'controller fault 3' in log or 'feedback stale' in ' '.join(stops) or 'RC feedback lost' in log:
        return invalid('feedback or clock')
    if not result or not start or not active:return invalid('startup or telemetry')
    if error:return invalid('harness timeout')
    assert result['loaded_motor_paths']==[str(d/'plugins/libAmaxLoadedMotor.so')]
    assert result['loaded_scheduler_paths']==[str(d/'plugins/libThrottleSchedulerPX4.so')]
    m=result['full_flight_metrics']
    logfile=next(d.rglob('*.ulg'))
    ulog=ULog(str(logfile),message_name_filter_list=['vehicle_status','vehicle_local_position','vehicle_attitude','vehicle_attitude_setpoint','actuator_motors','control_allocator_status'])
    def ds(name):return ulog.get_dataset(name).data
    def sec(a):return a['timestamp']*1e-6
    stat=ds('vehicle_status')
    on=sec(stat)[stat['nav_state']==14][0]
    ends=sec(stat)[(sec(stat)>on)&(stat['nav_state']!=14)]
    if not len(ends):return invalid('missing offboard exit')
    end=ends[0]
    pos=ds('vehicle_local_position')
    sp=ds('vehicle_attitude_setpoint')
    a=ds('vehicle_attitude')
    t=sec(pos)-on
    height=-pos['z']-m['reference_height_m']
    vup=-pos['vz']
    speed=np.hypot(pos['vx'],pos['vy'])
    yaw=float(re.search(r'RC Offboard entry confirmed; captured .*?yaw=([-\d.]+)',log)[1])
    dist=(pos['x']-m['reference_x_m'])*math.cos(yaw)+(pos['y']-m['reference_y_m'])*math.sin(yaw)
    off=(t>=0)&(t<end-on)
    htime=out['priority_s'] or out['recovery_s'] or (end-on)
    trans=off&(t<=htime)
    def event_sample(i):
        return dict(t=float(t[i]),h=float(height[i]),v=float(vup[i]),speed=float(speed[i]))
    for key,cond in [('soft',(abs(vup)>1)|(abs(height)>=5)),('hard',(abs(vup)>3)|(abs(height)>=10))]:
        idx=np.flatnonzero(off&cond)
        out[key]=event_sample(idx[0]) if len(idx) else None
    cmd=-sp['thrust_body[2]']
    in_sp=(sec(sp)>=on)&(sec(sp)<end)
    target=sec(sp)[in_sp&(cmd>=.8499)]
    out.update(log=str(logfile.relative_to(d)),capture=result['captured_initial_collective'],first_u=result['first_sent_collective'],
        hold_s=end-on,exit_nav=int(stat['nav_state'][np.flatnonzero(sec(stat)>=end)[0]]),
        post_hold_s=float(t[-1]-(end-on)),peak_command=float(np.max(cmd[in_sp])),target_s=float(target[0]-on) if len(target) else None,
        transition_vup=span(vup[trans]),transition_height=span(height[trans]),offboard_vup=span(vup[off]),
        offboard_height=span(height[off]),first10_height=span(height[off&(t<=10)]),
        hold_speed=float(np.interp(end-on,t,speed)),hold_height=float(np.interp(end-on,t,height)),
        recovery_m=float(np.interp(out['recovery_s'],t,dist)) if out['recovery_s'] else None,
        max_kmh=m['max_speed_kmh'],max_forward=m['max_forward_m'],stop_m=m['stopped_forward_m'],
        final_speed=m['last_speed_mps'],final_height=m['last_height_error_m'],
        full_height=[m['height_min_delta_m'],m['height_max_delta_m']])
    # Confirm that the DLL applied this run's intended Ct and unmodified Cp.
    jj,ct,cp=original().T
    use=['sim_s','J','ct','cp','shaft_rpm','above_advisory','thrust_N']
    motors=[np.genfromtxt(d/f'dynamics/T022_0_motor{i}.csv',delimiter=',',names=True,usecols=use) for i in range(4)]
    tm=motors[0]['sim_s']
    assert all(np.array_equal(motor['sim_s'],tm) for motor in motors)
    ct_err=max(float(np.max(abs(motor['ct']-kt*np.interp(motor['J']/kj,jj,ct)))) for motor in motors)
    cp_err=max(float(np.max(abs(motor['cp']-np.interp(motor['J'],jj,cp)))) for motor in motors)
    assert ct_err<1e-9 and cp_err<1e-9
    rpm=np.maximum.reduce([motor['shaft_rpm'] for motor in motors])
    above=np.logical_or.reduce([motor['above_advisory']>0 for motor in motors])
    dur=(tm>=on)&(tm<end)
    out.update(ct_error=ct_err,cp_error=cp_err,plugin_samples=int(tm.size*4),peak_rpm=float(np.max(rpm[dur])),
               above_s=float((above&dur).sum()*np.median(np.diff(tm))),above_share=float(np.mean(above[dur])))
    w,x,y,z=[a['q[%d]'%i] for i in range(4)]
    pitch=np.degrees(np.arcsin(np.clip(2*(w*y-z*x),-1,1)))
    out['pitch_range']=span(pitch[(sec(a)>=on)&(sec(a)<end)])
    try:
        act=ds('actuator_motors')
        valid=(sec(act)>=on)&(sec(act)<end)
        motor=np.array([act[f'control[{i}]'][valid] for i in range(4)])
        out.update(motor_min=float(motor.min()),motor_max=float(motor.max()),
                   motor_ceiling_fraction=float(np.mean(motor.max(axis=0)>=.999)),
                   motor_floor_fraction=float(np.mean(motor.min(axis=0)<=.001)))
    except (KeyError,IndexError,ValueError):pass
    q=np.arange(0,min(t[-1],end-on+30),.10)
    series=dict(t=q,h=np.interp(q,t,height),up=np.interp(q,t,vup),speed=np.interp(q,t,speed)*3.6,
        command=np.interp(q,sec(sp)-on,cmd),x=np.interp(q,t,dist),rpm=np.interp(q,tm-on,rpm),pitch=np.interp(q,sec(a)-on,pitch))
    out['series']={k:np.round(v,4).tolist() for k,v in series.items()}
    hmax=max(map(abs,out['transition_height']))
    vmax=max(map(abs,out['transition_vup']))
    reached=out['target_s'] is not None and out['priority_s'] is not None and out['progress']>=1
    out['reached']=reached
    out['transition_grade']=('fail' if not reached or hmax>3 or vmax>2 or out['complete_s']>15 else
        'good' if hmax<=1 and vmax<=1 and out['complete_s']<=10 else 'degraded')
    out['normal_stop']=out['handover'] and out['exit_nav']==4
    out['route_ok']=out['normal_stop'] and out['auto_pass'] and out['max_forward']<2000 and 'planned braking distance reached' in brakes
    if out['px4_failsafe'] or out['max_forward']>=2000 or out['exit_nav']!=4 or any('controller fault' in v for v in stops):grade='fail'
    elif out['route_ok'] and out['transition_grade']=='good': grade='pass'
    elif out['route_ok'] and out['transition_grade']=='degraded': grade='degraded'
    elif out['route_ok'] and out['priority_s'] is None:grade='unconfirmed'
    elif out['route_ok']:grade='incomplete'
    else:grade='protection'
    out['classification']=grade
    return out

def analyze():
    selected={}
    attempts=[]
    hover={}
    contaminated=[]
    for p in sorted(runs.glob('robust_*'),key=lambda d:d.name):
        if not (p/'execution.json').exists():continue
        ex=load(p/'execution.json')
        if ex['workers']!=1:
            reason=load(p/'automated_result.json').get('error','') if (p/'automated_result.json').exists() else ''
            attempts.append(dict(run=p.name,id=ex['case'],excluded='parallel batch',detail=reason))
            continue
        cache=p/'robustness_summary.json'
        if not cache.exists() or cache.stat().st_mtime<Path(__file__).stat().st_mtime:
            r=report(p)
            cache.write_text(json.dumps(r,ensure_ascii=False,allow_nan=False))
        else:r=load(cache)
        if 'Airborne stable Hold' in r['error'] and r['invalid_reason']=='startup or telemetry':
            from startup import startup
            snap=startup(p)
            if snap and snap['hold_seconds']>10 and snap['last15_v'][0]>1 and snap['stable_samples']==0 and max(abs(a-snap['MPC_THR_MIN']) for a in snap['last10_command'])<.0001:
                hover.setdefault(r['id'],[]).append(snap)
                continue
        if r['classification']=='invalid':
            attempts.append(dict(run=p.name,id=r['id'],excluded=r['invalid_reason'],detail=r['error'] or str(r['stop'])))
        elif r['px4_failsafe'] and 'TIMEOUT!' in read(p/'px4_console.log'):
            st=ULog(str(p/r['log']),message_name_filter_list=['vehicle_status']).get_dataset('vehicle_status').data
            times=st['timestamp'][st['failsafe']>0]*1e-6
            on=st['timestamp'][st['nav_state']==14][0]*1e-6
            if len(times) and times[0]-on>r['hold_s']:
                item={k:v for k,v in r.items() if k!='series'}
                item['px4_failsafe_s']=float(times[0]-on)
                contaminated.append(item)
                attempts.append(dict(run=p.name,id=r['id'],excluded='sensor timeout during post-Hold observation',detail=f"Offboard 종료 {r['hold_s']:.2f} s, 센서 오류 및 PX4 failsafe {times[0]-on:.2f} s"))
            else:
                assert r['id'] not in selected
                selected[r['id']]=r
        else:
            assert r['id'] not in selected, 'Do not cherry-pick multiple completed trials'
            selected[r['id']]=r
    for k,items in hover.items():
        if k in selected:continue
        kt,kj=CASES[k]
        selected[k]=dict(id=k,kt=kt,kj=kj,run=items[0]['run'],workers=1,classification='blocked',
                         auto_pass=False,checks_failed=[],stop=['Airborne stable Hold timeout'],brake=[],
                         progress=None,priority_s=None,target_s=None,full_height=[None,None],max_forward=None,
                         max_kmh=None,stop_m=None,normal_stop=False,route_ok=False,transition_grade='untested',
                         same_inputs=True,preflight_attempts=len(items))
    valid=[selected[k] for k in CASES if k in selected]
    short=[{k:v for k,v in r.items() if k!='series'} for r in valid]
    data=dict(controller_sha256=BASE['files']['controller'],controller_yaml_sha256=BASE['files']['controller.yaml'],
              PX4_sha256=BASE['px4_binary_sha256'],preflight=hover,post_hold_timeouts=contaminated,results=short,excluded=attempts,missing=[k for k in CASES if k not in selected])
    (HERE/'summary.json').write_text(json.dumps(data,indent=2,ensure_ascii=False,allow_nan=False)+'\n')
    if valid:
        with (HERE/'summary.csv').open('w',encoding='utf-8-sig',newline='') as f:
            writer=csv.DictWriter(f,fieldnames=list(dict.fromkeys(k for r in short for k in r)))
            writer.writeheader()
            writer.writerows(short)
    for r in valid:
        if r['classification']=='blocked':
            print(r['id'],'blocked',r['preflight_attempts'])
            continue
        print(r['id'],r['classification'],round(r['progress'],3), round(r['max_kmh'],1),np.round(r['full_height'],2),round(r['max_forward'],1),r['brake'],r['stop'])
    print('Missing:',data['missing'],'Rejected:',len(attempts))
    return data,valid
if __name__=='__main__':analyze()

