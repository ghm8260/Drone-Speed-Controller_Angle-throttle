"""Offline C+ evaluation. Same logic as estimators/forward.py with the nominal forces passed explicitly."""
import numpy as np
def estimate_given(x,c,forces):
    t=x.ts
    assert np.all(np.diff(t)>0) and np.all(np.diff(x.tu)>=0) and np.all(np.diff(x.tq)>=0)
    axis,drag,u,axial,base,static=forces
    # Regressors represent a static-scale error and a flow-dependent residual. No true J or RPM.
    flow=np.clip(axial/(80*np.sqrt(np.maximum(.05,u))),0.,1.3)
    features=np.c_[static,static*flow*(.5+flow)]/100
    step=np.diff(t)
    def integral(arr):
        return np.vstack([np.zeros((1,arr.shape[1])), np.cumsum((arr[1:]+arr[:-1])*.5*step[:,None],axis=0)])
    force=drag+axis*base[:,None]
    force[:,2]+=c.mass*c.g
    totals=integral(np.c_[force,axis,features])
    first=np.maximum(0,np.arange(len(t))-8)
    span=t-t[first]
    avg=(totals-totals[first])/np.maximum(span,1.e-8)[:,None]
    resid=c.mass*(x.velocity-x.velocity[first])/np.maximum(span,1.e-8)[:,None]-avg[:,:3]
    direction=avg[:,3:6]
    b_raw=(resid*direction).sum(axis=1)/np.maximum(.1,(direction**2).sum(axis=1))
    a_raw=-resid[:,2]/np.maximum(.25,-direction[:,2])
    # Fixed before evaluation. Separate state for each replay, no labels or fit on motor thrust.
    ok=(t[first]>=0)&(span>=.04)&(span<=.1)
    alpha=-np.expm1(-np.r_[0.,step]/.15)
    forget=np.exp(-np.r_[0.,step]/.55)
    A=B=0.
    s00=s01=s11=g0=g1=0.
    result=np.zeros((len(t),3))
    for n in range(len(t)):
        # Output first, update second. No estimate benefits from this sample's new residual.
        x0,x1=features[n]
        a=s00+.035; b=s01; d=s11+.035
        coeff0=(d*g0-b*g1)/(a*d-b*b)
        coeff1=(a*g1-b*g0)/(a*d-b*b)
        result[n]=A,B,x0*coeff0+x1*coeff1
        if not ok[n]:continue
        if -direction[n,2]>.25:
            A+=alpha[n]*(max(-120.,min(120.,a_raw[n]))-A)
        target=max(-120.,min(120.,b_raw[n]))
        B+=alpha[n]*(target-B)
        f=forget[n]
        r0,r1=avg[n,6:8]
        s00=f*s00+r0*r0; s01=f*s01+r0*r1; s11=f*s11+r1*r1
        g0=f*g0+r0*target; g1=f*g1+r1*target
    cap=.65*static
    thrust=np.maximum(0,base[:,None]+np.clip(result,-cap[:,None],cap[:,None]))
    assert np.isfinite(thrust).all()
    # Exploratory post-hoc guard after the first three-way comparison. No extra training cases.
    corr=thrust[:,2]-base
    alpha=np.clip((abs(corr)-3.)/3.,0.,1.)
    guarded=base+corr*(alpha**2*(3.-2.*alpha))
    return dict(t=t,u=u,axial=axial,cos_up=-axis[:,2],LUT=base,A=thrust[:,0],B=thrust[:,1],C=thrust[:,2],G=guarded,capped_G=abs(result[:,2])>cap,
        raw_z=np.where(ok,-resid[:,2]/c.mass,0.),raw_projection=np.where(ok,b_raw,0.),
        capped_A=abs(result[:,0])>cap,capped_B=abs(result[:,1])>cap,capped_C=abs(result[:,2])>cap)

