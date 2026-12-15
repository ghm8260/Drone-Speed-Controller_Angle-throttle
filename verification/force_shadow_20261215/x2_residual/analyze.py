"""Offline attribution using recorded Shadow inputs. No changes to controller or simulator.
Force labels used in diagnostic counterfactuals are NOT available to a flight estimator.
"""
import sys
from pathlib import Path
out=Path(__file__).resolve().parent
sys.path.insert(0,str(out.parent))
from compare import RUNS,inputs,labels,config,past,Sensors,pd,np,json
from split import fit
from run import dot,norm,project
from given import estimate_given
c=config()
flights=pd.read_csv(out.parent/'results/flights.csv').set_index('case')
drag=out.parents[1]/'drag_holdout_20261215'
abc=json.loads((drag/'plan.json').read_text())['cases']
def interp(t,source,y):
    return np.stack([np.interp(t,source,h) for h in y.T],axis=-1)
rows=[]
def case(k):
    f=flights.loc[k];d=RUNS/f.run
    _,on,off=inputs(d,next(d.rglob('*.ulg')))
    tm,T,D,axis,body,rotor=labels(d,on,off)
    s=pd.read_csv(d/'shadow_samples.csv',float_precision='round_trip')
    cmd=pd.read_csv(d/'shadow_commands.csv',float_precision='round_trip')
    t=(s['at'].values-s.origin[0])*1e-6
    x=Sensors(t,s[['vx','vy','vz']].values,t,s[['q0','q1','q2','q3']].values,(cmd['at'].values-s.origin[0])*1e-6,cmd.command.values)
    ms=[np.loadtxt(d/f'dynamics/T022_0_motor{i}.csv',delimiter=',',skiprows=1,usecols=[0,2,21,25,26]) for i in range(4)]
    mark=(ms[0][:,0]>=on)&(ms[0][:,0]<on+off)
    wall=np.mean([m[mark,1] for m in ms],axis=0)
    assert len(wall)==len(tm) and np.all(np.diff(wall)>0)
    ticks=s['at'].values*1.e-6
    ready=np.maximum.accumulate(ticks+s.lag_us.values*1.e-6+s.compute_ns.values*1.e-9)
    ii=past(ready,wall[tm<f.brake_s])
    assert wall[len(ii)-1]<=ready[-1]
    # Feed measured thrust only into an idealised kinematic replay for transient attribution.
    # Integrate on the monitor clock, preserving sampled orientation, velocity-based features and LUT.
    tt=np.interp(ticks,wall,T)
    N=len(ii);T=T[:N]
    forces,aux,g=fit(x,c,1.,1.)
    a,d0,u,ax,b,stat=aux
    bh=fit(x,c,1.,0.)[0]['original']
    rh=d0-bh
    dx=forces['common']
    def pred(v):return estimate_given(x,c,(a,v,u,ax,b,stat))
    base=pred(dx)
    assert abs(base['G']-s.thrust).max()<1.e-7
    assert abs(dx-s[['dx','dy','dz']].values).max()<1.e-7
    assert abs(np.mean(abs(base['G'][ii]-T))-f.available_mae)<1.e-8
    kb,kr,kj=abc[k]
    # Estimate the common coefficient that would match the true transverse force at each tick.
    true=interp(ticks,wall,D)
    L=project(d0,a)
    gperp=dot(L,true)/np.maximum(1e-12,dot(L,L))
    exact_transverse=d0*np.clip(gperp,.5,1.5)[:,None]
    # Replace either drag component by its measured value, keeping logged gain fixed.
    corrected_body=interp(ticks,wall,body)+rh*g[:,0,None]
    corrected_rotor=interp(ticks,wall,rotor)+bh*g[:,0,None]
    # Replace only plant scale factors, then both scale and rotor speed.
    rpm=np.mean([m[mark,2] for m in ms],axis=0)
    vv=x.velocity
    across=project(vv,a)
    om_est=norm(rh)/np.maximum(1.e-12,norm(.25*across+.75*vv*(dot(across,vv)/np.maximum(1e-12,dot(vv,vv)))[:,None])*4*8.06428e-5)
    omega=np.interp(ticks,wall,rpm)*np.pi/30
    rh_rpm=rh*(omega/np.maximum(om_est,1.))[:,None]
    def exactgain(r):
        f=project(r,a)
        q=dot(f,true)/np.maximum(1e-12,dot(f,f))
        return r*np.clip(q,.5,1.5)[:,None]
    tests={'truth_drag':true,'true_body':corrected_body,'true_rotor':corrected_rotor,'ideal_transverse':exact_transverse,
           'plant_scales':kb*bh+kr*rh,'scales_and_rpm':kb*bh+kr*rh_rpm,
           'rpm_only_transverse':exactgain(bh+rh_rpm),'fixed_nominal':d0}
    errs={k:pred(v)['G'][ii]-T for k,v in tests.items()}
    for dt in (-.02,.02):
        errs['truth_shift_%+.2f'%dt]=pred(interp(ticks+dt,wall,D))['G'][ii]-T
    from dataclasses import replace
    def ideal(use_axis=False):
        # At each diagnostic tick impose exact force balance. No estimator coefficient change.
        true_T=tt
        af=interp(ticks,wall,axis) if use_axis else a
        acc=(af*true_T[:,None]+true)/c.mass
        acc[:,2]+=c.g
        vel=np.vstack([np.zeros(3),np.cumsum(.5*(acc[:-1]+acc[1:])*np.diff(t)[:,None],axis=0)])
        return estimate_given(replace(x,velocity=vel),c,(a,true,u,ax,b,stat))['G'][ii]-T
    errs['ideal_balance']=ideal()
    errs['ideal_actual_axis']=ideal(use_axis=True)
    errs['perfect_lag0']=tt[ii]-T
    if k=='X2':
        # Descriptive alignment only. Estimate a common shift from vector acceleration,
        # not by minimizing the reconstructed thrust error. Preserve original LUT features.
        aa=(interp(ticks,wall,axis)*tt[:,None]+true)/c.mass
        aa[:,2]+=c.g
        vel=np.vstack([np.zeros(3),np.cumsum(.5*(aa[:-1]+aa[1:])*np.diff(t)[:,None],axis=0)])
        def acc(v):return (v[8:]-v[:-8])/(t[8:]-t[:-8])[:,None]
        tm_ac=t[8:]
        lagrows=[]
        for lag in range(-80,161,2):
            dif=acc(x.velocity)-acc(interp(t-lag*.001,t,vel))
            def rms(l,r):return np.sqrt(np.mean(norm(dif[(tm_ac>=l)&(tm_ac<r)])**2))
            lagrows.append(dict(lag_ms=lag,rms=rms(3,9),early=rms(3,6),late=rms(6,9)))
        delays=pd.DataFrame(lagrows)
        delays.to_csv(out/'lag.csv',index=False)
        print(delays.loc[delays[['rms','early','late']].idxmin().values.tolist()+[40]])
        best=delays.lag_ms[delays.rms.idxmin()]*.001
        xshift=replace(x,velocity=interp(t+best,t,x.velocity))
        errs['align_measured']=estimate_given(xshift,c,(a,true,u,ax,b,stat))['G'][ii]-T
        errs['align_common']=estimate_given(xshift,c,(a,dx,u,ax,b,stat))['G'][ii]-T
        peak=np.argmax(abs(base['G'][ii]-T))
        print('peak align',errs['align_measured'][peak],errs['align_common'][peak])
        for key in ['align_measured','align_common']:
            print(key,np.abs(errs[key][tm[:N]<f.priority_s]).mean())
    errs.update(lut=b[ii]-T,shadow=base['G'][ii]-T,no_guard=base['C'][ii]-T)
    # Positive contribution means the predicted opposing axial force magnitude is too large.
    n=a[ii]
    def mag(v):return -dot(v,n)
    B=mag(body[:N]);R=mag(rotor[:N]);B0=mag(bh[ii]);R0=mag(rh[ii])
    Bp=B0*g[ii,0];Rp=R0*g[ii,0]
    physical=mag(D[:N]);perp=norm(project(D[:N],n))
    assert np.max(abs(B+R-physical))<1.e-8
    data=dict(t=tm[:N],measured=T,baseline=b[ii],estimate=base['G'][ii],gain=g[ii,0],transverse_gain=gperp[ii],
        axial_gain=physical/np.maximum(.01,mag(d0[ii])),speed=norm(x.velocity[ii]),axial_speed=ax[ii],rpm=rpm[:N],rpm_proxy=om_est[ii]*30/np.pi,
        body_opp=B,rotor_opp=R,body_model=Bp,rotor_model=Rp,body_base=B0,rotor_base=R0,
        d_perp=perp,model_perp=norm(project(dx[ii],n)),d_axial=physical,model_axial=mag(dx[ii]),
        delta_body=Bp-B,delta_rotor=Rp-R,delta_drag=mag(dx[ii])-physical,
        residual_other=errs['shadow']-(mag(dx[ii])-physical),
        angle_deg=np.degrees(np.arccos(np.clip(dot(axis[:N],n),-1,1))),
        capped=base['capped_G'][ii],guard_on=abs(base['G'][ii]-base['C'][ii])>1e-8,**errs)
    w=pd.DataFrame(data)
    if k=='X2':w.to_csv(out/'x2_timeseries.csv',index=False)
    for label,sel in [('all',w.t>=0),('transition',w.t<f.priority_s),('priority',w.t>=f.priority_s),('last5',w.t>f.brake_s-5)]:
        z=w[sel]
        rows.append(dict(case=k,period=label,count=len(z),**z.mean().to_dict(),**{p+'_mae':z[p].abs().mean() for p in errs}))
for k in ['X2','X3','REF','B80']:case(k)
z=pd.DataFrame(rows)
z.to_csv(out/'summary.csv',index=False)
w=pd.read_csv(out/'x2_timeseries.csv')
p=w.loc[w.shadow.abs().idxmax()]
print(p[['t','shadow','truth_drag','ideal_balance','ideal_actual_axis','perfect_lag0','truth_shift_-0.02','truth_shift_+0.02']])
print(z.query('case=="X2"')[['period','shadow_mae','truth_drag_mae','ideal_balance_mae','perfect_lag0_mae','ideal_actual_axis_mae']])
print(w[w.t<10].groupby(w.t.astype(int))[['truth_drag','ideal_balance','perfect_lag0','ideal_actual_axis']].mean().round(3))
old=pd.read_csv(drag/'errors.csv')
old.query("group=='mixed' and method=='common' and phase=='priority'").to_csv(out/'independent.csv',index=False)

