"""Offline drag/thrust observability experiment. No control outputs. Run python3 -B separation/run.py."""
from pathlib import Path
import sys,csv,json
import numpy as np
from dataclasses import replace
HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parent))
from analysis.inputs import config,inputs,OLD,RUNS,jsonfile,digest
from estimators.forward import model,estimate,past,Sensors
from validation.checks import perturb
def dot(v,w):return np.einsum('ij,ij->i',v,w)
def norm(v):return np.linalg.norm(v,axis=1)
def project(v,n):return v-n*dot(v,n)[:,None]
def avg(x,t,ix):
    total=np.vstack([np.zeros((1,x.shape[1])),np.cumsum(.5*(x[1:]+x[:-1])*np.diff(t)[:,None],axis=0)])
    return (total-total[ix])/np.maximum(t-t[ix],1.e-8)[:,None]

def separate(x,c):
    # Known nominal force direction. A single unknown multiplier applies to the WHOLE drag vector.
    a,d,u,v,b,static=model(x,c)
    t=x.ts
    ix=np.maximum(0,np.arange(len(t))-8)
    h=t-t[ix]
    nd=avg(a,t,ix)
    n=nd/np.maximum(1.e-9,norm(nd))[:,None]
    force=c.mass*(x.velocity-x.velocity[ix])/np.maximum(1.e-8,h)[:,None]
    force[:,2]-=c.mass*c.g
    residual=force-avg(a*b[:,None],t,ix)
    lateral=project(residual,n)
    drag_perp=project(avg(d,t,ix),n)
    valid=(t[ix]>=0)&(h>=.04)&(h<=.1)
    wt=np.exp(-np.r_[0.,np.diff(t)]/.55)
    info=dot(drag_perp,drag_perp)
    xy=dot(drag_perp,lateral-drag_perp)
    g=np.ones(len(t));q=z=0.
    # Prior regularization equivalent to a 3 N cross-axis signal. Output before updating.
    for j in range(len(t)):
        g[j]=1+max(-.5,min(.5,z/(q+9.)))
        if valid[j]:
            w=wt[j]
            q=w*q+(1-w)*info[j]
            z=w*z+(1-w)*xy[j]
    new=replace(c,drag_gain=g[:,None]*c.drag_gain)
    old_pred=estimate(x,c)['G']
    new_pred=estimate(x,new)['G']
    assert np.all(np.isfinite(new_pred))
    return dict(n=a,raw=d,corrected=d*g[:,None],g=g,perp=norm(project(d,a)),sine=norm(project(d,a))/np.maximum(1.e-9,norm(d)),orig=old_pred,new=new_pred,lut=b,
                residual=dot(residual,n),flow=v)

def check_prefix(x,c,y):
    worst=0.
    for f in [.17,.51,.89]:
        stamp=x.ts[int(f*(len(x.ts)-1))]
        a=x.ts<=stamp;b=x.tq<=stamp;d=x.tu<=stamp
        sub=Sensors(x.ts[a],x.velocity[a],x.tq[b],x.quaternion[b],x.tu[d],x.command[d])
        v=separate(sub,c)
        worst=max(worst,*[float(np.max(abs(y[k][a]-v[k]))) for k in ('g','new','corrected')])
    assert worst<1e-9
    return worst

def labels(d,on,off):
    # Force records are Gazebo ENU. Combine four rotor drag records with the body force.
    def readlog(k,cols):
        return np.loadtxt(d/f'dynamics/T022_0_{k}.csv',delimiter=',',skiprows=1,usecols=cols)
    motor=[readlog('motor'+str(i),[0,8,9,10,11,12,13,14]) for i in range(4)]
    body=readlog('body_drag',[0,10,11,12])
    tm=motor[0][:,0]
    assert all(np.array_equal(tm,m[:,0]) for m in motor)
    t=np.round(tm-on,6);valid=(t>=0)&(t<off)
    tm=tm[valid]
    assert tm.min()>=body[0,0] and tm.max()<=body[-1,0]
    body_at=np.stack([np.interp(tm,body[:,0],a) for a in body[:,1:].T],axis=1)
    def ned(a):return a[:,[1,0,2]]*[1.,1.,-1.]
    total=sum(m[valid,1:] for m in motor)
    truth=total[:,0]
    axis=ned(total[:,1:4])/np.maximum(truth,1.e-8)[:,None]
    assert np.allclose(norm(axis),1.,atol=.01)
    return t[valid],truth,ned(body_at+total[:,4:7]),axis,ned(body_at),ned(total[:,4:7])

def metrics(sel,truth,actual,y):
    m=lambda v:float(np.mean(v[sel]))
    n=y['n']
    out=dict(points=int(sum(sel)),perp_N=m(y['perp']),sine=m(y['sine']),weak_share=m(y['perp']<3.),gain=m(y['g']),gain_clipped_share=m(abs(y['g']-1)>.49999))
    for k in ('orig','new','lut'):
        e=(y[k]-truth)[sel];out[k+'_mae']=np.abs(e).mean();out[k+'_peak']=np.abs(e).max()
        out[k+'_rmse']=np.sqrt(np.mean(e**2));out[k+'_bias']=e.mean()
    for k in ('raw','corrected'):
        delta=y[k]-actual
        out[k+'_drag_vector_mae']=m(norm(delta))
        out[k+'_drag_axial_mae']=m(abs(dot(delta,n)))
        out[k+'_drag_cross_mae']=m(norm(project(delta,n)))
    return out

def test_geometry(y,idx):
    # Best possible scalar if the exact non-thrust component were available. For scoring only.
    a=y['n'][idx];d=y['raw'][idx];u=project(d,a)
    true=y['true_drag'][idx]
    ratio=dot(u,project(true,a))/np.maximum(1.e-10,dot(u,u))
    leftover=dot(true-d*ratio[:,None],a)
    angle=np.degrees(np.arcsin(np.minimum(y['sine'][idx],1.)))
    return dict(n=int(idx.sum()),angle_deg=np.median(angle),perp_N=np.median(norm(u)),scalar=np.median(ratio),
        cross_after_N=np.mean(norm(project(true-d*ratio[:,None],a))),axial_before_N=np.mean(abs(dot(true-d,a))),axial_after_N=np.mean(abs(leftover)),
        amplification=np.median(1/np.maximum(y['sine'][idx],1.e-8)))

def save(name,rows):
    with (HERE/name).open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
def run(r,extra=False):
    d=RUNS/r['run'];name=r['id']
    x,on,off=inputs(d,d/r['log']);c=config()
    stop=r['recovery_s'];priority=r['priority_s']
    tests=['standard','drag_080','drag_120','wind_east_5','wind_east_minus5','noise_1','noise_2','noise_3','q_delay_40ms','v_delay_40ms']
    options={}
    for test in tests:
        xx,cc=(x,c) if test=='standard' else perturb(x,c,test)
        yy=separate(xx,cc)
        if test=='standard':prefix=check_prefix(xx,cc,yy)
        options[test]=(xx.ts,yy)
    t,truth,actual,axis,body,rotor=labels(d,on,off)
    active=t<stop
    rows=[];geom=[];times=[];perf={}
    for test,(st,pred) in options.items():
        ids=past(np.round(st,6),t)
        y={k:a[ids] for k,a in pred.items()}
        y['true_drag']=actual
        groups={'active':active}
        if test=='standard':
            prio=active&(t>=priority) if priority is not None else np.zeros(len(t),bool)
            groups.update(dict(transition=active&~prio,priority=prio,recovery=~active,
                weak=active&(y['perp']<3),strong=active&(y['perp']>=3),fast=active&(y['flow']>=40)))
            axis_diff=np.degrees(np.arccos(np.clip(dot(y['n'],axis),-1,1)))
            for g,mask in groups.items():
                good=mask&(y['perp']>=3)
                if good.any():geom.append(dict(case=name,phase=g,**test_geometry(y,good)))
            for i in range(len(t)):
                times.append(dict(case=name,t=t[i],phase='recovery' if not active[i] else 'priority' if prio[i] else 'transition',
                    truth_N=truth[i],old_N=y['orig'][i],new_N=y['new'][i],lut_N=y['lut'][i],
                    cross_N=y['perp'][i],angle_deg=np.degrees(np.arcsin(min(1,y['sine'][i]))),gain=y['g'][i],
                    drag_N=norm(actual[i:i+1])[0],model_N=norm(y['raw'][i:i+1])[0],corrected_N=norm(y['corrected'][i:i+1])[0],
                    body_N=np.linalg.norm(body[i]),rotor_N=np.linalg.norm(rotor[i])))
            checks.append(dict(case=name,prefix_N=prefix,alignment_deg=np.median(axis_diff[active]),p95_deg=np.percentile(axis_diff[active],95),run=r['run']))
        for g,mask in groups.items():
            if not mask.any():continue
            row=dict(case=name,test=test,phase=g,**metrics(mask,truth,actual,y));rows.append(row)
            if g=='active':perf[test]=row
    print(name,' '.join('%s %.2f→%.2f'%(k,perf[k]['orig_mae'],perf[k]['new_mae']) for k in ['standard','drag_080','drag_120','wind_east_5','wind_east_minus5']),flush=True)
    return rows,geom,times
checks=[]
def main():
    result=[];geo=[];ts=[]
    for r in jsonfile(OLD/'summary.json')['results']:
        if r['classification']=='blocked':continue
        a,b,c=run(r);result.extend(a);geo.extend(b);ts.extend(c)
    save('metrics.csv',result);save('geometry.csv',geo);save('trace.csv',ts)
    more=[]
    for i,dirname in enumerate(['lut_amax2826_hj814_tu','lut_amax2826_l21ah4i9']):
        d=RUNS/dirname;lines=(d/'controller.log').read_text().splitlines()
        def when(k):return float(next(l for l in lines if k in l).split('[')[2].split(']')[0])
        origin=when('RC Offboard entry confirmed')
        a,_,_=run(dict(id='check'+str(i+1),run=dirname,log=str(next(d.rglob('*.ulg')).relative_to(d)),recovery_s=when('Controlled recovery:')-origin,priority_s=when('speed_priority=1')-origin),True)
        more+=a
    save('checks.csv',checks);save('extra.csv',more)
if __name__=='__main__':main()

