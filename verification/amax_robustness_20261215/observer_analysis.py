"""Offline attribution for the original SITL runs. Never launches or writes to a flight controller."""
from analyze import HERE, runs, load, read, field, original, sha, BASE, SRC, ULog, np, re, csv, json
from matrix import check_base
import yaml

J0, CT0, CP0=original().T
table=np.array(re.findall(r'([0-9]+\.[0-9]*)f',read(SRC/'propulsion_lut.hpp')),np.float32).reshape(101,101).astype(float)
def lut(u,v,table=table):
    x=np.clip(u,0,1)*100
    y=np.clip(v,0,100)
    i=np.minimum(99,x.astype(int))
    j=np.minimum(99,y.astype(int))
    def row(k):return (1-(x-i))*table[k,i]+(x-i)*table[k,i+1]
    return (1-(y-j))*row(j)+(y-j)*row(j+1)
def ct_adjusted_table(kj):
    # Offline oracle, using the known injected KJ. Motor equilibrium at the original inflow, Cp unchanged.
    info=load(HERE.parents[1]/'sitl/generated/amax2826/plant.json')
    D=.2286
    rho=info['air_density_kg_m3']
    ke=60/(2*np.pi*info['profile']['motor']['kv_rpm_per_v'])
    u,v=np.meshgrid(np.arange(101)/100,np.arange(101))
    voltage=info['nominal_v']*np.sqrt(u)
    lo=np.zeros_like(u);hi=voltage/ke
    for i in range(40):
        w=(lo+hi)*.5
        j=v*2*np.pi/(np.maximum(w,1e-9)*D)
        torque=rho*np.interp(j,J0,CP0)*(w/(2*np.pi))**2*D**5/(2*np.pi)
        low=ke*w+info['effective_loss_ohm']*torque/ke<voltage
        lo,hi=np.where(low,w,lo),np.where(low,hi,w)
    return 4*rho*np.interp(j/kj,J0,CT0)*(w/(2*np.pi))**2*D**4
def save(name,rows):
    with (HERE/name).open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
def case(r):
    d=runs/r['run']
    for k in ['controller','controller.yaml','propulsion_lut.hpp','aero_thrust_altitude_controller.hpp']:
        assert sha(d/k)==BASE['files'][k]
    c=list(yaml.safe_load(read(d/'controller.yaml')).values())[0]['ros__parameters']
    assert c['vertical_dob_enabled'] and c['thrust_effectiveness_scale']==1 and c['aero_mass_kg']==5
    m=c['aero_mass_kg']
    limit=c['vertical_disturbance_limit_mps2']
    ul=ULog(str(d/r['log']),message_name_filter_list=['vehicle_status','vehicle_local_position','vehicle_attitude','vehicle_attitude_setpoint'])
    def ds(s):return ul.get_dataset('vehicle_'+s).data
    def sec(x):return x['timestamp']*1e-6
    st,p,q,sp=map(ds,['status','local_position','attitude','attitude_setpoint'])
    on=sec(st)[st['nav_state']==14][0]
    logs=read(d/'controller.log').splitlines()
    def wall(l):return float(re.search(r'\[(\d+\.\d+)\]',l)[1])
    start=next(wall(l) for l in logs if 'RC Offboard entry confirmed' in l)
    diag=[dict(t=wall(l)-start,**{k:field(l,k) for k in 'vertical_disturbance dob_frozen speed_priority progress u acc_sp vz_up modeled_u predicted_acc_error'.split()}) for l in logs if 'stage=3 ' in l]
    # Use 50 Hz simulator time. Hold the previous command, then simulate the nominal motor lag.
    names='sim_s,shaft_rpm,J,ct,thrust_N,thrust_world_z_N,axial_m_s'.split(',')
    motors=[np.genfromtxt(d/f'dynamics/T022_0_motor{i}.csv',names=True,delimiter=',',usecols=names) for i in range(4)]
    tm=motors[0]['sim_s']
    assert all(np.array_equal(tm,a['sim_s']) for a in motors)
    def stack(k):return np.array([a[k] for a in motors])
    J=stack('J')
    gain=1.21*(stack('shaft_rpm')/60)**2*.2286**4
    actual=stack('thrust_N').sum(axis=0)
    assert np.max(abs(stack('thrust_N')-gain*stack('ct')))<1e-6
    nominal=(gain*np.interp(J,J0,CT0)).sum(axis=0)
    pure=actual-nominal
    cos_sim=stack('thrust_world_z_N').sum(axis=0)/np.maximum(actual,1e-9)
    def interp(x,k):return np.interp(tm,sec(x),x[k])
    quat=np.array([interp(q,f'q[{i}]') for i in range(4)])
    w,x,y,z=quat/np.maximum(np.linalg.norm(quat,axis=0),1e-9)
    cos=1-2*(x*x+y*y)
    vx,vy,vd=[interp(p,k) for k in ('vx','vy','vz')]
    axial=np.maximum(0,-(vx*2*(x*z+w*y)+vy*2*(y*z-w*x)+vd*cos))
    ts=sec(sp)
    cmd=-sp['thrust_body[2]'].astype(float)
    idx=np.maximum(0,np.searchsorted(ts,tm,'right')-1)
    u=cmd[idx]
    tau=c['vertical_dob_motor_tau_s']
    state=cmd.copy()
    for i in range(1,len(cmd)):
        state[i]=cmd[i-1]+(state[i-1]-cmd[i-1])*np.exp(-(ts[i]-ts[i-1])/tau)
    modeled=u+(state[idx]-u)*np.exp(-np.maximum(0,tm-ts[idx])/tau)
    pred=lut(modeled,axial)
    scaled=r['kt']*lut(modeled,axial/r['kj'])
    corrected=r['kt']*lut(modeled,axial,ct_adjusted_table(r['kj']))
    t=tm-on
    end=r['recovery_s']
    active=(t>=0)&(t<end)
    assert np.min(actual[active])>0
    # Compare on the same rotor axis. The vertical component is not total net acceleration.
    tilt=cos_sim
    a_curve=pure*tilt/m
    a_lut=(actual-pred)*tilt/m
    dt=np.median(np.diff(tm))
    assert abs(dt-.02)<1e-6
    report=[]
    for a,b,label in [(0,end,'active'),(max(0,end-.6),end-.1,'before_recovery'),(4,4.5,'common_4s'),(5.5,6,'common_5.5s')]:
        if b>end or b<=a:continue
        use=(t>=a)&(t<b)
        mean=lambda ar:float(np.mean(ar[use]))
        obs=[v for v in diag if a<=v['t']<b]
        near=[v for v in obs if abs(v['vertical_disturbance'])>=.95*limit]
        row=dict(case=r['id'],KJ=r['kj'],KT=r['kt'],period=label,start=a,end=b,
                 avg_J=mean(J.mean(axis=0)),avg_axial=mean(axial),avg_cmd=mean(u),avg_thrust_N=mean(actual),
                 avg_lut_N=mean(pred),avg_delta_N=mean(actual-pred),
                 avg_curve_N=mean(pure),avg_curve_up_mps2=mean(a_curve),avg_lut_up_mps2=mean(a_lut),
                 lut_mae_N=mean(abs(actual-pred)),axis_oracle_mae_N=mean(abs(actual-scaled)),ct_oracle_mae_N=mean(abs(actual-corrected)),curve_over_limit_s=round(float(((abs(a_curve)>limit)&use).sum()*dt),3),
                 axis_projection_diff=mean(abs(tilt-cos)),diag_n=len(obs),frozen_n=sum(v['dob_frozen'] for v in obs),
                 near_limit_n=len(near),first_near_s=near[0]['t'] if near else None,
                 last_dob=obs[-1]['vertical_disturbance'] if obs else None,
                 last_diag_s=obs[-1]['t'] if obs else None,run=d.name)
        report.append(row)
    trace=[dict(case=r['id'],time_s=round(t[i],4),J_mean=J[:,i].mean(),axial_mps=axial[i],command=u[i],modeled_u=modeled[i],
                actual_N=actual[i],lut_N=pred[i],axis_oracle_N=scaled[i],ct_oracle_N=corrected[i],nominal_same_rpm_N=nominal[i],curve_up_mps2=a_curve[i],
                lut_up_mps2=a_lut[i],vup_mps=-vd[i]) for i in np.flatnonzero(active)]
    return report,trace,[dict(case=r['id'],**x) for x in diag]
if __name__=='__main__':
    check_base()
    assert np.max(abs(ct_adjusted_table(1.)-table))<2e-5
    rows=[];tr=[];di=[]
    for r in load(HERE/'summary.json')['results']:
        if r['classification']=='blocked':continue
        a,b,c=case(r)
        rows+=a;tr+=b;di+=c
        print(r['id'],*[round(v[key],3) for v in a[:2] for key in ('lut_mae_N','axis_oracle_mae_N','ct_oracle_mae_N')])
    save('observer_windows.csv',rows)
    save('observer_trace.csv',tr)
    save('observer_diag.csv',di)

