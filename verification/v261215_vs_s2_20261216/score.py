"""Offline comparison. PX4 simulation timestamps, same windows for both releases."""
from launch import *
import numpy as np
import pandas as pd
from pyulog import ULog
def rms(a):
    return np.sqrt(np.mean(np.square(a))) if len(a) else np.nan
def first_time(t,ok):
    return t[np.argmax(ok)] if np.any(ok) else np.nan
def held(t,a,grid):
    return a[np.maximum(0,np.searchsorted(t,grid,side='right')-1)]
def sustained(t,ok,num=50):
    if len(ok)<num:return np.nan
    return first_time(t,np.convolve(ok.astype(int),np.ones(num,dtype=int),'valid')==num)
def pitch(m,prefix):
    w,x,y,z=[m[prefix+'['+str(i)+']'].astype(float) for i in range(4)]
    return np.degrees(np.arcsin(np.clip(2*(w*y-x*z),-1,1)))
def check(d,r,config):
    m=read(d/'manifest.json')
    k=r['case'];v=r['variant']
    b=read(RUNS/cases[k]/'manifest.json')
    for tag in ['parameters','experiment','simulation_config','automated_validation','field_plant','drag_validation','scheduler_allocation_test']:
        assert m[tag]==b[tag],tag
    assert m['paired_trial']==dict(variant=v,commit=refs[v],case=k,source=cases[k],plan=sha(R/'plan.json'))
    expected={key:h for key,h in b['files'].items() if not key.endswith('.hpp') and key not in ('controller','node.cpp')}
    expected.update(config['files'][v])
    assert m['files']==expected and all(sha(d/key)==h for key,h in expected.items()),d.name
    assert m['px4_binary_sha256']==config['px4'] and sha(d/'controller.yaml')==config['yaml']
    assert sha(d/'simulation/t022/model.sdf')==config['sdfs'][k]
    a=read(d/'automated_result.json')
    assert a['software_only'] and a['loaded_motor_paths']==[str(d/'plugins/libAmaxLoadedMotor.so')]
    assert a['loaded_scheduler_paths']==[str(d/'plugins/libThrottleSchedulerPX4.so')]
    assert a['passed']==r['passed'] and len(a['checks'])==12
    return a
def score(r,config):
    d=RUNS/r['run'];a=check(d,r,config)
    variant=r['variant'];key=r['case'];met=a['full_flight_metrics']
    raw=text(d/'controller.log')
    cl=raw.splitlines()
    def wall(line):return float(re.search(r'\[(\d+\.\d+)\]',line)[1])
    start=next(wall(l) for l in cl if 'RC Offboard entry confirmed' in l)
    def event(pattern):
        return next((wall(l)-start for l in cl if pattern in l and wall(l)>=start),np.nan)
    priority=event('speed_priority=1')
    brake=event('Controlled recovery:')
    paths=list(d.rglob('*.ulg'))
    assert len(paths)==1
    names=['vehicle_status','vehicle_local_position','vehicle_attitude','vehicle_attitude_setpoint','vehicle_local_position_groundtruth']
    ul=ULog(str(paths[0]),message_name_filter_list=names)
    st,pos,att,sp,gt=[ul.get_dataset(x).data for x in names]
    on=int(st['timestamp'][st['nav_state']==14][0]);off=int(st['timestamp'][(st['timestamp']>on)&(st['nav_state']!=14)][0])
    duration=(off-on)*1.e-6
    def times(z):return (z['timestamp'].astype(np.int64)-on)*1.e-6
    t,ta,tu,tg=map(times,(pos,att,sp,gt))
    rawh=-pos['z'].astype(float)-met['reference_height_m'];rawv=-pos['vz'].astype(float)
    gt_h=-gt['z'].astype(float);gt_h-=np.interp(0,tg,gt_h)
    req=-sp['thrust_body[2]'].astype(float)
    active_end=min(brake,duration) if np.isfinite(brake) else duration
    grid=np.arange(0,duration,.02)
    u=held(tu,req,grid);h=np.interp(grid,t,rawh)
    ht=np.interp(grid,tg,gt_h);pitch_a=np.interp(grid,ta,pitch(att,'q'));pitch_sp=held(tu,pitch(sp,'q_d'),grid)
    kmh=np.interp(grid,t,np.hypot(pos['vx'],pos['vy'])*3.6)
    initial=(t>=0)&(t<10);true_initial=(tg>=0)&(tg<10)
    assert t.max()>=10 and tg.max()>=10
    ia=(tu>=0)&(tu<active_end)
    pk=t[initial][np.argmax(abs(rawh[initial]))]
    rec=sustained(grid,(grid>=pk)&(abs(h)<=.20)&(grid<active_end))-pk
    win=(grid>=12)&(grid<25)
    in_window=bool(active_end>=25 and np.isfinite(priority) and priority<=12 and win.sum()==650)
    mot=[np.loadtxt(d/('dynamics/T022_0_motor%d.csv'%i),delimiter=',',skiprows=1,usecols=(0,21)) for i in range(4)]
    rpm=max(max(x[(x[:,0]*1.e6>=on)&(x[:,0]*1.e6<off),1],default=0) for x in mot)
    disabled=next((l.split("Disabled: ")[-1].split(". Confirm Hold")[0] for l in raw.partition('RC Offboard entry confirmed')[2].splitlines() if 'Disabled: ' in l),'')
    row=dict(disabled=disabled,case=key,variant=variant,run=d.name,commit=refs[variant],kb=plan['cases'][key][0],kr=plan['cases'][key][1],kj=plan['cases'][key][2],
        passed=bool(a['passed']),checks_pass=sum(q['passed'] for q in a['checks']),checks_total=len(a['checks']),
        failed=' / '.join(r['checks_failed']),reason=' / '.join(a.get('brake_reason',[])),normal_hold='Low-speed level dwell complete' in raw,
        failsafe='Failsafe activated' in text(d/'px4_console.log'),initial_u=a['captured_initial_collective'],
        first10_active=active_end>=10,first10_abs=max(abs(rawh[initial])),first10_min=min(rawh[initial]),first10_max=max(rawh[initial]),first10_rms=rms(rawh[initial]),
        first10_vz=max(abs(rawv[initial])),peak_time=pk,gt_abs=max(abs(gt_h[true_initial])),gt_rms=rms(gt_h[true_initial]),
        target_s=first_time(tu,ia&(req>=.8499)),sustained_s=sustained(grid,(u>=.8499)&(grid<active_end)),
        recover_s=rec,priority_log_s=priority,brake_log_s=brake,active_end_s=active_end,hold_s=duration,
        steady_complete=in_window,steady_rms=rms(h[win]) if in_window else np.nan,steady_gt_rms=rms(ht[win]) if in_window else np.nan,
        steady_cmd_err_pp=100*max(abs(u[win]-.85)) if in_window else np.nan,
        peak_kmh=met['max_speed_kmh'],stop_m=met['stopped_forward_m'],max_forward=met['max_forward_m'],
        full_min=met['height_min_delta_m'],full_max=met['height_max_delta_m'],full_abs=max(abs(met['height_min_delta_m']),abs(met['height_max_delta_m'])),
        last_h=met['last_height_error_m'],last_v=met['last_speed_mps'],rpm=rpm,gt_offset=rawh[initial][0])
    row['reached85']=np.isfinite(row['target_s'])
    row['priority']=np.isfinite(row['priority_log_s'])
    row['planned']=any(q['name']=='distance_braking_logged' and q['passed'] for q in a['checks'])
    row['max_initial_collective']=max(req[ia],default=np.nan)
    row['above_limit']=rpm>16666.66667
    row['stopped_in_limit']=any(q['name']=='stopped_inside_2000m' and q['passed'] for q in a['checks'])
    row['peak_initial_speed']=max(np.hypot(pos['vx'],pos['vy'])[initial])*3.6
    row['first5_max']=max(rawh[initial & (t<5)])
    row['first5_abs']=max(abs(rawh[initial & (t<5)]))
    row['end_10']=np.interp(10.,t,rawh)
    row['raw_ulg']=str(paths[0].relative_to(ROOT))
    row['ulg_sha256']=sha(paths[0])
    trace=pd.DataFrame(dict(variant=variant,case=key,time_s=grid,h_m=h,gt_h_m=ht,vup=np.interp(grid,t,rawv),pitch=pitch_a,pitch_sp=pitch_sp,collective=u,kmh=kmh))
    for prefix,l,h0 in [('early',0,3),('late',4.9,5.7),('post',5.7,6.5)]:
        part=trace[trace.time_s.between(l,h0,inclusive='left')]
        for col in ['pitch','pitch_sp','vup','collective','kmh']:row[prefix+'_'+col]=part[col].mean()
    return row,trace

def table(x):
    out=[]
    for v in refs:
        f=x[x.variant==v]
        counts={c:int(f[c].sum()) for c in ['passed','first10_active','normal_hold','planned','reached85','priority','steady_complete','above_limit','failsafe','stopped_in_limit']}
        means={c:f[c].mean() for c in ['first10_abs','first5_abs','first5_max','first10_rms','first10_min','first10_max','gt_abs','gt_rms','end_10','first10_vz','recover_s','target_s','sustained_s','priority_log_s','steady_rms','steady_gt_rms','peak_initial_speed','peak_kmh','stop_m','max_forward','full_abs','last_v','initial_u','max_initial_collective']}
        out.append(dict(variant=v,n=len(f),**counts,**means,recovered=f.recover_s.notna().sum(),sustained=f.sustained_s.notna().sum(),
            worst=f.first10_abs.max(),worst_case=f.loc[f.first10_abs.idxmax(),'case'],max_full=f.full_abs.max(),max_distance=f.max_forward.max(),max_rpm=f.rpm.max()))
    return pd.DataFrame(out)
def run():
    config=freeze()
    data=[];traces=[];inter=[];checks=[]
    hist=history()
    for r in hist:
        d=RUNS/r['run']
        if r['issue']:
            inter.append(dict(variant=r['variant'],case=r['case'],run=r['run'],issue=r['issue'],passed=r['passed'],active='RC Offboard entry confirmed' in text(d/'controller.log'),failsafe='Failsafe activated' in text(d/'px4_console.log')))
            continue
        val,trace=score(r,config)
        print(r['variant'],r['case'],val['passed'],*(f"{key}={val[key]:.3f}" for key in ('first10_abs','first10_rms','target_s','priority_log_s','brake_log_s','steady_rms')),flush=True)
        data.append(val);traces.append(trace)
        for q in read(d/'automated_result.json')['checks']:checks.append(dict(variant=r['variant'],case=r['case'],**q))
    f=pd.DataFrame(data)
    assert len(f)==26 and len(f.groupby(['variant','case']))==26 and f.run.nunique()==26
    assert all(len(f[f.variant==k])==13 for k in refs) and f.ulg_sha256.nunique()==26
    c=pd.DataFrame(checks)
    assert len(c)==26*12 and c.name.nunique()==12
    c.to_csv(R/'checks.csv',encoding='utf-8-sig',index=False)
    pd.DataFrame(inter,columns=['variant','case','run','issue','passed','active','failsafe']).to_csv(R/'interruptions.csv',encoding='utf-8-sig',index=False)
    f.to_csv(R/'metrics.csv',encoding='utf-8-sig',index=False)
    pd.concat(traces,ignore_index=True).to_csv(R/'traces.csv',index=False,encoding='utf-8-sig',float_format='%.7f')
    sm=table(f);sm.to_csv(R/'summary.csv',index=False,encoding='utf-8-sig')
    print(sm.set_index('variant').T.round(5).to_string())
    print('raw trials',len(hist),'interrupted',len(inter))
    print(c.groupby(['name','variant']).passed.sum().unstack().to_string())
    first,second=[f[f.variant==v].set_index('case').loc[list(cases)] for v in refs]
    diff=first[['kb','kr','kj']].copy()
    for k in ['passed','planned','normal_hold','reason','first10_abs','first10_min','first10_max','first10_rms','gt_abs','first10_vz','target_s','sustained_s','priority_log_s','steady_rms','peak_kmh','max_forward','full_abs']:
        diff[k+'_original']=first[k];diff[k+'_s2']=second[k]
        if k not in ['passed','planned','normal_hold','reason']:diff[k+'_change']=second[k]-first[k]
    diff['reduction_pct']=(1-second.first10_abs/first.first10_abs)*100
    diff.to_csv(R/'pairs.csv',encoding='utf-8-sig')
    print(diff[['first10_abs_original','first10_abs_s2','reduction_pct','peak_kmh_original','peak_kmh_s2','passed_original','passed_s2']].round(4).to_string())
    print(f.groupby(['variant','reason','disabled']).size().to_string())
if __name__=='__main__':run()
