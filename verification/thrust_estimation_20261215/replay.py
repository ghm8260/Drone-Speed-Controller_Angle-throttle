"""Reproduce phases 1–4 offline. Run python3 -B replay.py in this directory."""
import csv,sys,time
from dataclasses import replace
from analysis.inputs import *
from estimators.forward import estimate,past
from validation.checks import causal,perturb
OUT=HERE/'results'
METHODS=['LUT','A','B','C','G']
TESTS=['standard','noise_1','noise_2','noise_3','v_delay_40ms','q_delay_40ms','motor_65ms','drag_080','drag_120','wind_east_5','wind_east_minus5']
def write(name,rows):
    with (OUT/name).open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
def truth(d,on,off):
    motor=[np.loadtxt(d/f'dynamics/T022_0_motor{i}.csv',delimiter=',',skiprows=1,usecols=[0,8]) for i in range(4)]
    assert all(np.array_equal(m[:,0],motor[0][:,0]) for m in motor)
    t=np.round(motor[0][:,0]-on,6)
    select=(t>=0)&(t<off)
    assert np.allclose(np.diff(t[select]),.02)
    return t[select],sum(m[:,1] for m in motor)[select]
def metrics(truth,pred,cap):
    err=pred-truth
    ae=abs(err)
    return dict(n=len(err),mae=np.mean(ae),rmse=np.sqrt(np.mean(err**2)),peak=np.max(ae),p95=np.percentile(ae,95),bias=err.mean(),cap_share=cap.mean())
def sustained(v,n=6):
    if len(v)<n:return None
    i=np.flatnonzero(np.convolve(v.astype(int),np.ones(n),mode='valid')>=n)
    return i[0] if len(i) else None
def replay(r,tests):
    d=RUNS/r['run'];key=r['id']
    x,on,off=inputs(d,d/r['log'])
    assert abs(off-r['hold_s'])<1.e-5
    c=config()
    y=estimate(x,c)
    check=causal(x,c,y)
    # Projection from measured angular motion. No future velocity, command or attitude interpolation.
    qi=past(x.tq,x.ts)
    q=x.quaternion[qi]
    omega=np.r_[0,np.degrees(2*np.arccos(np.clip(np.abs((q[1:]*q[:-1]).sum(axis=1))/(np.linalg.norm(q[1:],axis=1)*np.linalg.norm(q[:-1],axis=1)),0,1)))/np.diff(x.ts)]
    # Save all outputs before opening labels.
    predictions={'standard':y}
    for test in tests[1:]:
        xx,cc=perturb(x,c,test)
        predictions[test]=estimate(xx,cc)
    t,tg=truth(d,on,off)
    ids=past(np.round(x.ts,6),t)
    assert np.all(np.round(x.ts[ids],6)<=t) and max(t-x.ts[ids])<.03
    act=t<r['recovery_s']; priority=r['priority_s']
    prio=act&(t>=priority) if priority!=None else np.zeros(len(act),bool)
    groups={'active':act,'transition':act&~prio,'priority':prio,'recovery':~act,'rapid':act&(omega[ids]>=15),'all':t>=0}
    sums=[];stress=[];timing=[];diagnostics=[];trace=[]
    for test,yy in predictions.items():
        for method in METHODS:
            jx=past(np.round(yy['t'],6),t)
            u=yy[method][jx]
            cap=yy.get('capped_'+method,np.zeros(len(x.ts)))[jx]
            for phase,sel in groups.items():
                if test!='standard' and phase!='active':continue
                if not sel.any():continue
                row=dict(case=key,test=test,phase=phase,model=method,**metrics(tg[sel],u[sel],cap[sel]))
                (sums if test=='standard' else stress).append(row)
            if test=='standard':
                err=tg[act]-y['LUT'][ids][act]
                for sign in [-1,1]:
                    a=sustained(sign*err>=5.)
                    if a is None:continue
                    reached=sign*(u[act]-y['LUT'][ids][act])>=5.
                    b=sustained(reached[a:])
                    if b is not None:b+=a
                    timing.append(dict(case=key,method=method,sign=sign,onset_s=t[a],response_s=t[b] if b!=None else None,
                       lag_s=round(float(t[b]-t[a]),4) if b!=None else None))
    # DOB and scenario data are evaluation-only, never used to build estimates.
    diag=read_dob(d)
    for stamp,dob,frozen in diag:
        if not 0<=stamp<min(t[-1],r['recovery_s']):continue
        j=past(x.ts,stamp)
        diagnostics.append(dict(case=key,t=stamp,dob=dob,frozen=frozen,
           **{m+'_vertical':(y[m][j]-y['LUT'][j])*y['cos_up'][j]/c.mass for m in METHODS[1:]}))
    for i,j in enumerate(ids):
        trace.append(dict(case=key,t=t[i],phase='recovery' if not act[i] else 'priority' if prio[i] else 'transition',actual_N=tg[i],
            **{m:y[m][j] for m in METHODS},cmd_filtered=y['u'][j],axial=y['axial'][j],vertical_projection=y['cos_up'][j],angular_dps=omega[j]))
    check.update(case=key,run=r['run'],pts=len(t),max_age_ms=max(t-x.ts[ids])*1000,position_ms=np.median(np.diff(x.ts))*1000,attitude_ms=np.median(np.diff(x.tq))*1000,command_ms=np.median(np.diff(x.tu))*1000,
        max_command_ms=max(np.diff(x.tu))*1000,max_position_ms=max(np.diff(x.ts))*1000,
        min_projection=min(y['cos_up'][ids][act]),steady=priority is not None)
    return sums,stress,timing,diagnostics,trace,[check]
def read_dob(d):
    lines=(d/'controller.log').read_text().splitlines()
    def ts(l):return float(re.search(r'\[(\d+\.\d+)\]',l)[1])
    def val(l,k):return float(re.search(' '+k+'=([-0-9.e+]+)',l)[1])
    t0=next(ts(l) for l in lines if 'RC Offboard entry confirmed' in l)
    return [(ts(l)-t0,val(l,'vertical_disturbance'),val(l,'dob_frozen')) for l in lines if 'stage=3 ' in l]
if __name__=='__main__':
    sets=[[] for _ in range(6)]
    src=jsonfile(OLD/'summary.json')
    tests=TESTS
    for r in src['results']:
        if r['classification']=='blocked':continue
        data=replay(r,tests)
        print(r['id'],*['%s %.3f'%(row['model'],row['mae']) for row in data[0] if row['phase']=='active'],flush=True)
        for s,a in zip(sets,data):s.extend(a)
    for name,rows in zip(['metrics','stress','lag','dob_overlap','trace','checks'],sets):
        write(name+'.csv',rows)
    (OUT/'manifest.json').write_text(json.dumps(dict(sha256={f:files[f] for f in ['controller','controller.yaml','aero_thrust_altitude_controller.hpp','node.cpp','propulsion_lut.hpp']},
        source_summary=digest(OLD/'summary.json'),skipped=[r['id'] for r in src['results'] if r['classification']=='blocked'],scripts={str(f.relative_to(HERE)):digest(f) for f in [Path(__file__).resolve(),HERE/'analysis/inputs.py',HERE/'estimators/forward.py',HERE/'validation/checks.py']},tests=tests),indent=2))

