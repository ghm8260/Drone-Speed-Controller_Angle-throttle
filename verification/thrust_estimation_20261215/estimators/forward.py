"""Pure forward-time replay. Inputs contain no per-case constants, event times, or simulator truth."""
import numpy as np
from dataclasses import dataclass

@dataclass(frozen=True)
class Sensors:
    ts: np.ndarray          # position publication timestamps relative to Offboard [s]
    velocity: np.ndarray    # NED
    tq: np.ndarray
    quaternion: np.ndarray  # body FRD to NED
    tu: np.ndarray
    command: np.ndarray

@dataclass(frozen=True)
class Settings:
    mass: float
    g: float
    table: np.ndarray
    motor_tau: float=.025
    wind: tuple=(0.,0.,0.)
    drag_gain: float=1.

def past(source, t):
    ix=np.searchsorted(source,t,side='right')-1
    assert np.all(ix>=0)
    return ix

def lut(table,u,v):
    a=100*np.clip(u,0,1); b=np.clip(v,0,100)
    i=np.minimum(99,a.astype(int));j=np.minimum(99,b.astype(int))
    def row(k):return table[k,i]*(1-(a-i))+table[k,i+1]*(a-i)
    return row(j)*(1-(b-j))+row(j+1)*(b-j)

def model(x,c):
    t=x.ts
    q=x.quaternion[past(x.tq,t)]
    w,i,j,k=(q/np.linalg.norm(q,axis=1,keepdims=True)).T
    axis=-np.c_[2*(i*k+w*j),2*(j*k-w*i),1-2*(i*i+j*j)]
    v=x.velocity-np.array(c.wind)
    dot=lambda a,b:(a*b).sum(axis=1)
    signed=dot(v,axis)
    axial=np.maximum(0,signed)
    # Exact solution of the 25 ms first-order input model with the last known command held.
    cmd=x.command
    mem=cmd.copy()
    for n,decay in enumerate(np.exp(-np.diff(x.tu)/c.motor_tau),1):
        mem[n]=cmd[n-1]+(mem[n-1]-cmd[n-1])*decay
    idx=past(x.tu,t)
    u=cmd[idx]+(mem[idx]-cmd[idx])*np.exp(-(t-x.tu[idx])/c.motor_tau)
    base=lut(c.table,u,axial)
    static=lut(c.table,u,np.zeros_like(u))
    # Replicate only the controller's existing nominal drag calculation. No shaft speed observations.
    om=np.minimum(1915.85,np.sqrt(np.maximum(u,0)*5*9.81/(4*.188*1.781e-5)))
    ratio=np.interp(axial*2*np.pi/(.23*np.maximum(om,1.)),
        [0,.1,.2,.3,.4,.5,.6,.7,.8,.9,1,1.1,1.2,1.3,1.4,1.5,1.6,1.75,1.9,2.2,3,5],
        [1,.974,.946,.917,.886,.853,.819,.781,.740,.695,.645,.587,.517,.427,.283,.202,.150,.110,.090,.080,.080,.080],right=0.)
    om*=np.sqrt(np.where((axial>.5)&(om>=2*np.pi),ratio,1.))
    across=v-axis*signed[:,None]
    drag=-across*(.5*1.21*.19*np.linalg.norm(across,axis=1)+4*8.06428e-5*om)[:,None]
    drag-=axis*(.5*1.21*.0215*np.abs(signed)*signed)[:,None]
    parallel=v*(dot(v,drag)/np.maximum(dot(v,v),1.e-12))[:,None]
    drag=c.drag_gain*(.25*drag+.75*parallel)
    return axis,drag,u,axial,base,static

def estimate(x,c):
    t=x.ts
    assert np.all(np.diff(t)>0) and np.all(np.diff(x.tu)>=0) and np.all(np.diff(x.tq)>=0)
    axis,drag,u,axial,base,static=model(x,c)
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

