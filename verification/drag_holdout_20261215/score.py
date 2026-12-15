"""Evaluation only: isolated runs -> sensor replay -> predictions -> sealed simulator labels."""
from launch import HERE,ROOT,EST,read,readlog,sha,history,freeze,render,BASE,SDF,CASES,base
import numpy as np,pandas as pd,json,sys,re
from pathlib import Path
sys.path.insert(0,str(EST/'separation'))
from split import predict
from run import inputs,config,past,labels,norm,dot,estimate,Sensors
from pyulog import ULog
METHODS=('lut','original','common','rotor','joint')
GROUPS=['drag','mixed']
def operations(v,f):
    return .25*f+.75*v*(dot(f,v)/np.maximum(1.e-12,dot(v,v)))[:,None]
def audit(d,key,on,off):
    # Verify that the simulation applied the assigned coefficients, independent of file metadata.
    kb,kr,kj=CASES[key]
    body=np.loadtxt(d/'dynamics/T022_0_body_drag.csv',delimiter=',',skiprows=1,usecols=[0,4,5,6,7,8,9])
    body=body[(body[:,0]>=on)&(body[:,0]<off)]
    v=body[:,1:4];applied=body[:,4:7]
    xy=np.linalg.norm(v[:,:2],axis=1)
    model=operations(v,-.5*1.21*v*np.c_[.19*xy,.19*xy,.0215*abs(v[:,2])])
    def factor(actual,pred):
        return float((actual*pred).sum()/(pred**2).sum())
    measured_body=factor(applied,model)
    body_err=float(norm(applied-kb*model).max())
    per_rotor=[];residual=[];peak_rpm=0;ct_err=cp_err=0
    jj,ct,cp=base.original().T
    for i in range(4):
        data=np.loadtxt(d/f'dynamics/T022_0_motor{i}.csv',delimiter=',',skiprows=1,usecols=[0,12,13,14,15,16,17,21,22,24,25,26,27])
        data=data[(data[:,0]>=on)&(data[:,0]<off)]
        v=data[:,4:7];rpm=data[:,7]
        power=dot(data[:,1:4],v)
        axial=data[:,9];J=data[:,10]
        # Support25 preserves power along relative velocity.
        ref=-8.06428e-5*rpm*(2*np.pi/60)*(dot(v,v)-axial**2)
        per_rotor.append(factor(power,ref))
        residual.append(float(max(abs(power-kr*ref))))
        peak_rpm=max(peak_rpm,float(rpm.max()))
        above=data[:,8].astype(bool) if i==0 else above|(data[:,8]>0)
        ct_err=max(ct_err,float(max(abs(data[:,11]-np.interp(J/kj,jj,ct)))))
        cp_err=max(cp_err,float(max(abs(data[:,12]-np.interp(J,jj,cp)))))
    return dict(body_actual=measured_body,rotor_min=min(per_rotor),rotor_max=max(per_rotor),body_err_N=body_err,
                power_err_W=max(residual),ct_err=ct_err,cp_err=cp_err,rpm=peak_rpm,above_s=.02*sum(above))

def item(row):
    key=row['case']
    d=ROOT/'sitl/runs'/row['folder']
    manifest=read(d/'manifest.json');m=read(d/'automated_result.json')
    assert manifest['drag_validation']['plan']==sha(HERE/'plan.json')
    assert all(sha(d/k)==v for k,v in manifest['files'].items())
    assert all(manifest['files'][k]==v for k,v in BASE['files'].items() if k!=SDF)
    assert (d/SDF).read_text()==render(key)
    assert m['loaded_motor_paths']==[str(d/'plugins/libAmaxLoadedMotor.so')]
    assert m['loaded_scheduler_paths']==[str(d/'plugins/libThrottleSchedulerPX4.so')]
    assert len(m['checks'])==12
    lines=readlog(d/'controller.log').splitlines()
    def timestamp(l):return float(l.split('[')[2].split(']')[0])
    start=next(timestamp(l) for l in lines if 'RC Offboard entry confirmed' in l)
    def event(s):return next((timestamp(l)-start for l in lines if s in l and timestamp(l)>=start),None)
    def diagnostic(name):return [float(re.search(' '+name+r'=([-0-9.e+]+)',l)[1]) for l in lines if 'stage=3 ' in l and ' '+name+'=' in l]
    stop=' / '.join(re.findall(r'Disabled: (.*?)\. Confirm Hold','\n'.join(lines)))
    priority=event('speed_priority=1')
    braking=event('Controlled recovery:')
    handover=event('Low-speed level dwell complete')
    log=next(d.rglob('*.ulg'));x,on,off=inputs(d,log);c=config()
    predicted,f,g=predict(x,c,1.,1.)
    old=estimate(x,c)
    assert np.allclose(old['G'],predicted['original'],rtol=0,atol=1.e-8)
    predicted['lut']=old['LUT'];f['lut']=f['original']
    # No label is given to the methods. Check outputs are invariant to removing the future.
    delta=0.
    for frac in (.17,.51,.89):
        stamp=x.ts[int(frac*(len(x.ts)-1))]
        cut=x.ts<=stamp;qs=x.tq<=stamp;us=x.tu<=stamp
        short=Sensors(x.ts[cut],x.velocity[cut],x.tq[qs],x.quaternion[qs],x.tu[us],x.command[us])
        sp,sf,sg=predict(short,c,1,1)
        for k in sp:delta=max(delta,float(max(abs(sp[k]-predicted[k][cut]))))
    assert delta<1.e-8
    t,T,D,axis,body,rotors=labels(d,on,off)
    audit_result=audit(d,key,on,on+off)
    ii=past(np.round(x.ts,6),t)
    assert np.all(np.diff(t)>.019) and np.max(t-x.ts[ii])<.01
    ul=ULog(str(log),message_name_filter_list=['vehicle_local_position','vehicle_attitude_setpoint'])
    pos=ul.get_dataset('vehicle_local_position').data
    sp=ul.get_dataset('vehicle_attitude_setpoint').data
    tp=pos['timestamp']*1.e-6-on
    cmd=-sp['thrust_body[2]'];tu=sp['timestamp']*1.e-6-on
    target=tu[(tu>=0)&(tu<off)&(cmd>=.8499)]
    speed=np.hypot(pos['vx'],pos['vy'])
    active=t<(braking if braking is not None else off)
    prior=active&(t>=priority) if priority is not None else np.zeros(len(t),bool)
    group='mixed' if key.startswith('X') else 'drag'
    base_row=dict(case=key,group=group,kb=CASES[key][0],kr=CASES[key][1],kj=CASES[key][2])
    metrics=[]
    for phase,sel in [('active',active),('transition',active&~prior),('priority',prior),('recovery',~active),('common4',t<min(4.,braking or off))]:
        if not sel.any():continue
        for method in METHODS:
            err=(predicted[method][ii]-T)[sel]
            force=(f[method][ii]-D)[sel]
            metrics.append(dict(**base_row,method=method,phase=phase,n=int(sel.sum()),mae=np.mean(abs(err)),peak=max(abs(err)),rmse=np.sqrt(np.mean(err*err)),bias=np.mean(err),p95=np.percentile(abs(err),95),
                                drag_mae=norm(force).mean(),drag_axial=abs(dot(force,axis[sel])).mean()))
    mm=m['full_flight_metrics']
    flight=dict(**base_row,run=d.name,auto=m['passed'],failed=' / '.join(x['name'] for x in m['checks'] if not x['passed']),
                max_kmh=mm['max_speed_kmh'],min_h=mm['height_min_delta_m'],max_h=mm['height_max_delta_m'],
                forward=mm['max_forward_m'],stop_m=mm['stopped_forward_m'],last_h=mm['last_height_error_m'],last_speed=mm['last_speed_mps'],
                target_s=float(target[0]) if len(target) else None,progress=max(diagnostic('progress'),default=0.),
                priority_s=priority,brake_s=braking,hold_s=off,hold_speed=float(np.interp(off,tp,speed)),hold_h=float(np.interp(off,tp,-pos['z'])-mm['reference_height_m']),
                handover=handover is not None,brake=' / '.join(m.get('brake_reason',[]) or []),exit=stop,
                failsafe='Failsafe activated' in readlog(d/'px4_console.log'),prefix_err=delta,**audit_result)
    trace=pd.DataFrame(dict(case=key,t=t,active=active,priority=prior,truth_N=T,drag_N=norm(D),height=np.interp(t,tp,-pos['z'])-mm['reference_height_m'],
            speed_kmh=np.interp(t,tp,speed)*3.6,vup=-np.interp(t,tp,pos['vz']),**{name:predicted[name][ii] for name in METHODS}))
    return flight,metrics,trace

def score():
    freeze()
    rows=[];flights=[];traces=[]
    cache=HERE/'scored';cache.mkdir(exist_ok=True)
    for key in CASES:
        samples=[r for r in history() if not r['issue'] and r['case']==key]
        if not samples:continue
        assert len(samples)==1
        row=samples[0]
        meta=cache/(row['folder']+'.json')
        csv=cache/(row['folder']+'.csv')
        if not meta.exists() or read(meta)['hash']!=sha(Path(__file__)):
            flight,metrics,tr=item(row)
            tr.to_csv(csv,index=False)
            meta.write_text(json.dumps(dict(hash=sha(Path(__file__)),flight=flight,metrics=metrics),default=float,allow_nan=False))
            print(key,flight['auto'],flight['brake'],flight['exit'],'MAE',np.round([r['mae'] for r in metrics[:5]],3),'audit',flight['body_err_N'],flight['power_err_W'],flight['ct_err'],flight['cp_err'],flush=True)
        saved=read(meta)
        rows.extend(saved['metrics']);flights.append(saved['flight']);traces.append(pd.read_csv(csv))
    if not traces:return
    fm=pd.DataFrame(flights);mt=pd.DataFrame(rows)
    fm.to_csv(HERE/'flights.csv',index=False,encoding='utf-8-sig')
    mt.to_csv(HERE/'errors.csv',index=False,encoding='utf-8-sig')
    pd.concat(traces,ignore_index=True).to_csv(HERE/'trace.csv',index=False,encoding='utf-8-sig')
    a=mt[mt.phase=='active']
    g=a.groupby(['group','method']).agg(cases=('case','size'),mean_mae_N=('mae','mean'),worst_mae_N=('mae','max'),peak_N=('peak','max'),mean_drag_mae_N=('drag_mae','mean'))
    g.to_csv(HERE/'summary.csv',encoding='utf-8-sig')
    print('Evaluated',len(fm),'missing',set(CASES)-set(fm.case))
if __name__=='__main__':score()

