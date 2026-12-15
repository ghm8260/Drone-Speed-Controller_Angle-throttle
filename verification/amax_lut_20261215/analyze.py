"""Compare logged outputs against both AMAX tests with the original predictor."""
from pathlib import Path
from pyulog import ULog
import numpy as np
import json, hashlib, re, csv
from generate_lut import OUTPUT, generate

HERE=Path(__file__).resolve().parent
RUNS=HERE.parents[1]/'sitl/runs'
REFS=['isolated_amax2826_uwb5b0xm','isolated_amax2826_c0u0bs7a']
REF=json.loads((RUNS/REFS[0]/'manifest.json').read_text())
assert OUTPUT.read_text()==generate()
TABLE=np.asarray([float(x) for x in re.findall(r'([0-9]+\.[0-9]*)f',OUTPUT.read_text())],dtype=np.float32).reshape(101,101)

def lookup(u,axial):
    x=np.clip(100*u,0,100)
    y=np.clip(axial,0,100)
    i=np.minimum(x.astype(int),99)
    j=np.minimum(y.astype(int),99)
    a,b=x-i,y-j
    return (1-b)*((1-a)*TABLE[j,i]+a*TABLE[j,i+1])+b*((1-a)*TABLE[j+1,i]+a*TABLE[j+1,i+1])

def review(d):
    manifest=json.loads((d/'manifest.json').read_text())
    auto=json.loads((d/'automated_result.json').read_text())
    lut=manifest.get('thrust_predictor')=='AMAX_2D_LUT'
    changed={k for k,h in manifest['files'].items() if REF['files'].get(k)!=h}
    if lut:
        assert manifest['files']['propulsion_lut.hpp']==hashlib.sha256(OUTPUT.read_bytes()).hexdigest()
    assert changed==({'controller','aero_thrust_altitude_controller.hpp','propulsion_lut.hpp'} if lut else set())
    assert all(manifest[k]==REF[k] for k in ['parameters','simulation_config','field_plant','experiment','automated_validation','px4_binary_sha256'])
    assert all(hashlib.sha256((d/k).read_bytes()).hexdigest()==h for k,h in manifest['files'].items())
    text=(d/'controller.log').read_text() if (d/'controller.log').exists() else ''
    result=dict(run=d.name,lut=lut,passed=auto['passed'],failed=[c['name'] for c in auto['checks'] if not c['passed']],
                brake=auto.get('brake_reason',[]),stop=re.findall(r'Disabled: (.*?)\. Confirm Hold',text),
                controller_hash=manifest['files']['controller'])
    if 'error' in auto:
        result['error']=auto['error']
        return result
    result.update(auto['full_flight_metrics'])
    log=next(d.rglob('*.ulg'))
    result['ulog']=str(log.relative_to(d))
    ulog=ULog(str(log),message_name_filter_list=['vehicle_local_position','vehicle_status','vehicle_attitude','vehicle_attitude_setpoint'])
    def ds(name): return ulog.get_dataset('vehicle_'+name).data
    def secs(dataset):return dataset['timestamp']*1e-6
    vs=ds('status')
    on=secs(vs)[vs['nav_state']==14][0]
    hold=secs(vs)[(secs(vs)>on)&(vs['nav_state']==4)][0]
    p=ds('local_position')
    att=ds('attitude')
    sp=ds('attitude_setpoint')
    t=secs(p)-on
    h=-p['z']-result['reference_height_m']
    vz=-p['vz']
    speed=np.hypot(p['vx'],p['vy'])
    active=(t>=0)&(t<hold-on)
    prefix=(t>=0)&(t<=min(10.,hold-on))
    cmd=-sp['thrust_body[2]']
    spmask=(secs(sp)>=on)&(secs(sp)<hold)
    rows=[line for line in text.splitlines() if 'stage=3 ' in line]
    def val(row,k):return float(re.search(' '+k+r'=([-0-9.e+]+)',row)[1])
    def wall(line):return float(re.search(r'\[([0-9]+\.[0-9]+)\]',line)[1])
    start=wall(next(line for line in text.splitlines() if 'RC Offboard entry confirmed' in line))
    def first(key):
        return next((round(wall(row)-start,3) for row in rows if val(row,key)>=1),None)
    result.update(entry=auto['captured_initial_collective'],on=on,offboard_s=hold-on,
        first10_min_h=float(h[prefix].min()),first10_max_h=float(h[prefix].max()),
        first10_min_vup=float(vz[prefix].min()),first10_max_vup=float(vz[prefix].max()),
        hold_speed_mps=float(np.interp(hold-on,t,speed)),
        max_command=float(cmd[spmask].max()),progress=max(val(row,'progress') for row in rows),
        progress100_diag_s=first('progress'),speed_priority_diag_s=first('speed_priority'),
        recovery_wall_s=next((round(wall(line)-start,3) for line in text.splitlines() if 'Controlled recovery:' in line),None),
        min_vup=float(vz[active].min()),max_vup=float(vz[active].max()))
    motors=[np.genfromtxt(d/f'dynamics/T022_0_motor{i}.csv',names=True,delimiter=',') for i in range(4)]
    tm=motors[0]['sim_s']
    assert all(np.array_equal(m['sim_s'],tm) for m in motors)
    rpm=np.maximum.reduce([m['shaft_rpm'] for m in motors])
    actual=sum(m['thrust_N'] for m in motors)
    above=np.logical_or.reduce([m['above_advisory']>0 for m in motors])
    motor_mask=(tm>=on)&(tm<hold)
    result.update(peak_rpm=float(rpm[motor_mask].max()),above_s=float((above&motor_mask).sum()*np.median(np.diff(tm))),
                  first_above_s=float(tm[above&motor_mask][0]-on) if (above&motor_mask).any() else None)
    def interp(dataset,k):return np.interp(tm,secs(dataset),dataset[k])
    w,x,y,z=[interp(att,'q[%d]'%i) for i in range(4)]
    vx,vy,vd=[interp(p,k) for k in ('vx','vy','vz')]
    axial=np.maximum(0,-(vx*2*(x*z+w*y)+vy*2*(y*z-w*x)+vd*(1-2*(x*x+y*y))))
    command=-interp(sp,'thrust_body[2]')
    if lut:
        predicted=lookup(command,axial)
    else:
        code=(d/'aero_thrust_altitude_controller.hpp').read_text()
        def arr(k):return np.fromstring(re.search(' '+k+r'\{([^}]+)\}',code)[1],sep=',')
        omega=np.minimum(1915.85,np.sqrt(np.maximum(0,command)*5*9.81/(4*.188*.00001781)))
        j=axial*2*np.pi/(.23*np.maximum(1,omega))
        ratio=np.where((axial>.5)&(omega>=2*np.pi),np.interp(j,arr('js'),arr('cs'),right=0),1.)
        predicted=4*.00001781*omega**2*ratio
    ten=motor_mask&(tm<on+10.)
    result['first10_reconstructed_thrust_mae_N']=float(np.mean(abs(predicted[ten]-actual[ten])))
    result['first10_above_s']=float((above&ten).sum()*np.median(np.diff(tm)))
    index=(tm>=on)&(tm<=hold+30)
    series=dict(s=tm-on,altitude=np.interp(tm-on,t,h),vertical=-vd,speed=np.hypot(vx,vy),
                pitch=np.degrees(np.arcsin(np.clip(2*(w*y-z*x),-1,1))),command=command,rpm=rpm,
                predicted=np.where(motor_mask,predicted,np.nan),actual=actual)
    if lut:
        with (d/'lut_trace.csv').open('w') as stream:
            writer=csv.writer(stream)
            writer.writerow(series)
            writer.writerows(zip(*(a[index] for a in series.values())))
    target=(tm>=on)&(tm<=on+45)
    result['series']={k:[round(float(n),4) if np.isfinite(n) else None for n in a[target][::4]] for k,a in series.items()}
    return result

if __name__=='__main__':
    data=[]
    for d in [RUNS/name for name in REFS]+sorted(RUNS.glob('lut_amax2826_*'),key=lambda p:(p/'ISOLATED_SOFTWARE_TEST').stat().st_mtime):
        if not (d/'automated_result.json').exists():continue
        item=review(d)
        data.append(item)
        if item['lut']:print({k:v for k,v in item.items() if k not in ('series','controller_hash')})
    (HERE/'result.json').write_text(json.dumps([{k:v for k,v in r.items() if k!='series'} for r in data],indent=2)+'\n')
    import report
    report.render(data,HERE/'comparison.html')
