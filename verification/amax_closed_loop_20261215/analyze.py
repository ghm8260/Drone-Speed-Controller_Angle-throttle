"""Use completed PX4 ULogs and Gazebo motor measurements on the same simulation clock."""
from pathlib import Path
import json, re, csv, hashlib, sys, math
import numpy as np
from pyulog import ULog
here=Path(__file__).resolve().parent
root=here.parents[1]
data_dir=root/'sitl/runs'
def review(path):
    manifest=json.loads((path/'manifest.json').read_text())
    auto=json.loads((path/'automated_result.json').read_text())
    assert all(hashlib.sha256((path/k).read_bytes()).hexdigest()==v for k,v in manifest['files'].items())
    text=(path/'controller.log').read_text()
    result=dict(run=path.name,plant=manifest['test_plant'],passed=auto['passed'],checks_failed=[x['name'] for x in auto['checks'] if not x['passed']],
                controller=manifest['files']['controller'],yaml=manifest['files']['controller.yaml'],px4=manifest['px4_binary_sha256'],
                stop=re.findall(r'Disabled: (.*?)\. Confirm Hold',text),normal_handover='Low-speed level dwell complete' in text)
    if 'error' in auto:
        result['error']=auto['error']
        return result,None
    result.update(auto['full_flight_metrics'])
    result['brake_reason']=auto['brake_reason']
    log=next(path.rglob('*.ulg'))
    u=ULog(str(log),message_name_filter_list=['vehicle_local_position','vehicle_status','vehicle_attitude','vehicle_attitude_setpoint','vehicle_command'])
    def ds(name):return u.get_dataset(name).data
    def sec(d):return d['timestamp']*1e-6
    vs=ds('vehicle_status')
    on=sec(vs)[vs['nav_state']==14][0]
    hold=sec(vs)[(vs['nav_state']==4)&(sec(vs)>on)][0]
    p=ds('vehicle_local_position')
    a=ds('vehicle_attitude')
    sp=ds('vehicle_attitude_setpoint')
    def pitch(a,stem):
        w,x,y,z=[a[f'{stem}[{i}]'] for i in range(4)]
        return np.degrees(np.arcsin(np.clip(2*(w*y-z*x),-1,1)))
    t=sec(p)
    vz=-p['vz']
    h=-p['z']-result['reference_height_m']
    v=np.hypot(p['vx'],p['vy'])
    mask=(t>=on)&(t<hold)
    cmd=-sp['thrust_body[2]']
    active=[r for r in text.splitlines() if 'stage=3 ' in r]
    assert active
    def nums(key):
        return [float(re.search(' '+key+r'=([-0-9.e+]+)',l)[1]) for l in active]
    result.update(log=str(log.relative_to(path)),offboard_s=hold-on,hold_speed_mps=np.interp(hold,t,v),
                  hold_h_m=np.interp(hold,t,h),min_vup=float(min(vz[mask])),max_vup=float(max(vz[mask])),
                  max_thrust=float(max(cmd[(sec(sp)>=on)&(sec(sp)<hold)])),
                  peak_progress=max(nums('progress')),speed_priority=bool(max(nums('speed_priority'))),
                  max_pitch_deg=float(max(abs(pitch(a,'q')[(sec(a)>=on)&(sec(a)<hold)]))),
                  entry=auto['captured_initial_collective'],on=on)
    final_mask = mask & (t >= hold-10)
    if 'controller fault 5' in text:
        valid = mask & (np.abs(h)<.3) & (np.abs(vz)<.2) & (v<.5)
        idx=np.flatnonzero(valid)
        spans=np.split(idx,np.where(np.diff(idx)>1)[0]+1)
        result['longest_height_vup_speed_ready_s']=max([float(t[s[-1]]-t[s[0]]) for s in spans if len(s)] or [0])
        result['final_10s_height_error_range']=[float(min(h[final_mask])),float(max(h[final_mask]))]
    def event(i):
        return dict(time=t[i]-on,height=float(h[i]),speed=float(v[i]),vup=float(vz[i]),
                    pitch=np.interp(t[i],sec(a),pitch(a,'q')),command=np.interp(t[i],sec(sp),cmd))
    for label,cond in [('soft',(abs(vz)>1)|(abs(h)>=5)),('hard',(abs(vz)>3)|(abs(h)>=10))]:
        ids=np.flatnonzero(mask & cond)
        if len(ids): result[label]=event(ids[0])
    if 'early height/vertical-speed recovery' in auto['brake_reason']:
        result['brake_s']=result['soft']['time']
    q=np.arange(0,min(25.,t[-1]-on),.04)+on
    rows=dict(s=q-on,delta_h=np.interp(q,t,h),vup=np.interp(q,t,vz),speed=np.interp(q,t,v),
              collective=np.interp(q,sec(sp),cmd),pitch=np.interp(q,sec(a),pitch(a,'q')),
              offboard=(q<hold).astype(int))
    if manifest['test_plant']=='amax2826':
        assert 'libAmaxLoadedMotor.so' in auto['loaded_motor_paths'][0]
        motors=[np.genfromtxt(path/f'dynamics/T022_0_motor{i}.csv',delimiter=',',names=True) for i in range(4)]
        tm=motors[0]['sim_s']
        assert all(np.array_equal(m['sim_s'],tm) for m in motors)
        rpm=np.maximum.reduce([m['shaft_rpm'] for m in motors])
        over=np.logical_or.reduce([m['above_advisory']>0 for m in motors])
        dur=(tm>=on)&(tm<hold)
        rows['rpm']=np.interp(q,tm,rpm)
        result['peak_rpm']=float(max(rpm[dur]))
        result['above_s']=float(np.sum(over&dur)*np.median(np.diff(tm)))
        result['first_above_s']=float(tm[over&dur][0]-on)
        result['last_active_predicted_ct_ratio']=nums('ct_ratio')[-1]
        result['last_active_progress']=nums('progress')[-1]
        # Match the final active diagnostic to simulation time via measured ground speed and altitude.
        near=np.flatnonzero((t>on+result['brake_s']-1.3)&(t<=on+result['brake_s']))
        idx=near[np.argmin((h[near]-nums('h_error')[-1])**2+(vz[near]-nums('vz_up')[-1])**2+(v[near]-nums('speed')[-1])**2)]
        j=np.argmin(abs(tm-t[idx]))
        result['estimated_controller_thrust_N']=nums('u')[-1]*5*9.81/.188*nums('ct_ratio')[-1]
        result['last_active_collective']=nums('u')[-1]
        result['active_height_error']=nums('h_error')[-1]
        result['prior_to_recovery']=dict(t=tm[j]-on,avg_ct_ratio=float(np.mean([m['ct'][j] for m in motors])/.1321),
            axial=float(np.mean([m['axial_m_s'][j] for m in motors])),thrust_N=float(sum(m['thrust_N'][j] for m in motors)))
    return result,rows

if __name__=='__main__':
    result=[]
    for p in sorted(data_dir.glob('isolated_*'),key=lambda p:(p/'ISOLATED_SOFTWARE_TEST').stat().st_mtime if (p/'ISOLATED_SOFTWARE_TEST').exists() else 0):
        if not (p/'ISOLATED_SOFTWARE_TEST').exists():continue
        if not (p/'automated_result.json').exists():continue
        item,rows=review(p)
        result.append(item)
        if rows:
            with (p/'comparison.csv').open('w') as f:
                w=csv.writer(f);w.writerow(rows);w.writerows(zip(*rows.values()))
        print(json.dumps({k:v for k,v in item.items() if k not in ('controller','yaml','px4','reference_x_m','reference_y_m','no_material_reverse_motion','minimum_forward_velocity_mps')},ensure_ascii=False))
    assert len({(r['controller'],r['yaml'],r['px4']) for r in result})==1
    (here/'result.json').write_text(json.dumps(result,indent=2,ensure_ascii=False)+'\n')
