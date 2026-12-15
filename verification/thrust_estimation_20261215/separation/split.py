"""Diagnostic variants. No simulator force inputs in fit() or predict()."""
from run import *
from given import estimate_given
import pandas as pd
def fit(x,c,body_factor,rotor_factor):
    a,d,u,ax,b,s=model(x,c)
    v=x.velocity-np.array(c.wind)
    va=dot(v,a)
    cross=v-a*va[:,None]
    body=-.5*1.21*(.19*norm(cross)[:,None]*cross+.0215*(va*abs(va))[:,None]*a)
    par=v*(dot(v,body)/np.maximum(dot(v,v),1e-12))[:,None]
    body=.25*body+.75*par
    rotor=(d-body)*rotor_factor;body*=body_factor
    t=x.ts
    ix=np.maximum(0,np.arange(len(t))-8)
    h=t-t[ix]
    n=avg(a,t,ix)
    n=n/np.maximum(1.e-9,norm(n))[:,None]
    force=c.mass*(x.velocity-x.velocity[ix])/np.maximum(1.e-8,h)[:,None]
    force[:,2]-=c.mass*c.g
    lateral=project(force-avg(a*b[:,None],t,ix),n)
    l=project(avg(body,t,ix),n)
    r=project(avg(rotor,t,ix),n)
    e=lateral-l-r
    valid=(t[ix]>=0)&(h>=.04)&(h<=.1)
    # Single common gain, only rotor gain, or 2 coefficients shared across history.
    h00,h01,h11,y0,y1=dot(l,l),dot(l,r),dot(r,r),dot(l,e),dot(r,e)
    decay=np.exp(-np.r_[0.,np.diff(t)]/1.5)
    slow=np.exp(-np.r_[0.,np.diff(t)]/.55)
    xx=xy=yy=ex=ey=co=cy=ro=ry=0.
    gain=np.zeros((len(t),4))
    for i in range(len(t)):
        det=(xx+1)*(yy+1)-xy*xy
        gain[i]=cy/(co+9),ry/(ro+1),((yy+1)*ex-xy*ey)/det,((xx+1)*ey-xy*ex)/det
        if not valid[i]:continue
        w=decay[i]
        xx=w*xx+(1-w)*h00[i];xy=w*xy+(1-w)*h01[i];yy=w*yy+(1-w)*h11[i]
        ex=w*ex+(1-w)*y0[i];ey=w*ey+(1-w)*y1[i]
        w=slow[i]
        co=w*co+(1-w)*(h00[i]+2*h01[i]+h11[i]);cy=w*cy+(1-w)*(y0[i]+y1[i])
        ro=w*ro+(1-w)*h11[i];ry=w*ry+(1-w)*y1[i]
    g=1+np.clip(gain,-.5,.5)
    forces={'original':body+rotor,'common':g[:,0,None]*(body+rotor),
            'rotor':body+g[:,1,None]*rotor,'joint':g[:,2,None]*body+g[:,3,None]*rotor}
    return forces,(a,d,u,ax,b,s),g
def predict(x,c,k1,k2):
    f,aux,g=fit(x,c,k1,k2)
    a,d,u,ax,b,s=aux
    preds={key:estimate_given(x,c,(a,force,u,ax,b,s))['G'] for key,force in f.items()}
    return preds,f,g
def run_case(d,r):
    x,on,off=inputs(d,d/r['log']);c=config();outputs={}
    for k,k1,k2 in [('standard',1,1),('body80',.8,1),('body120',1.2,1),('rotor80',1,.8),('rotor120',1,1.2),
                     ('drag_080',.8,.8),('drag_120',1.2,1.2),('wind_east_5',1,1),('wind_east_minus5',1,1),('noise_1',1,1),('noise_2',1,1),('noise_3',1,1)]:
        xx,cc=perturb(x,c,k) if k.startswith(('wind','noise')) else (x,c)
        pred,f,g=predict(xx,cc,k1,k2)
        if k=='standard':
            assert np.max(abs(pred['original']-estimate(x,c)['G']))<1.e-8
            for frac in (.17,.51,.89):
                stamp=x.ts[int(frac*(len(x.ts)-1))]
                cut=x.ts<=stamp;qs=x.tq<=stamp;us=x.tu<=stamp
                short=Sensors(x.ts[cut],x.velocity[cut],x.tq[qs],x.quaternion[qs],x.tu[us],x.command[us])
                sp,sf,sg=predict(short,c,1,1)
                for z in pred:assert np.max(abs(pred[z][cut]-sp[z]))<1e-8
        outputs[k]=(pred,f,g)
    t,T,D,axis,body,rotor=labels(d,on,off)
    ii=past(np.round(x.ts,6),t)
    out=[];plots=[]
    for k,(pred,f,g) in outputs.items():
        active=t<r['recovery_s']
        for key,raw in pred.items():
            values=raw[ii]
            assert np.all(np.isfinite(values))
            for phase,select in [('active',active),('recovery',~active)]:
                err=values[select]-T[select]
                err_d=(f[key][ii]-D)[select]
                out.append(dict(case=r['id'],test=k,method=key,phase=phase,mae_N=abs(err).mean(),peak_N=abs(err).max(),
                    drag_N=norm(err_d).mean(),drag_axial_N=abs(dot(err_d,axis[select])).mean(),
                    drag_perp_N=norm(project(err_d,axis[select])).mean()))
        if k=='standard':
            for i,j in enumerate(ii):
                plots.append(dict(case=r['id'],t=t[i],rotor=pred['rotor'][j],joint=pred['joint'][j],
                    rotor_gain=g[j,1],joint_body=g[j,2],joint_rotor=g[j,3]))
    return out,plots

if __name__=='__main__':
    result=[];traces=[]
    for r in jsonfile(OLD/'summary.json')['results']:
        if r['classification']=='blocked':continue
        a,b=run_case(RUNS/r['run'],r)
        result+=a;traces+=b
    extras=[]
    for i,dirname in enumerate(['lut_amax2826_hj814_tu','lut_amax2826_l21ah4i9']):
        d=RUNS/dirname;lines=(d/'controller.log').read_text().splitlines()
        def when(k):return float(next(l for l in lines if k in l).split('[')[2].split(']')[0])
        a,_=run_case(d,dict(id='check'+str(i+1),log=str(next(d.rglob('*.ulg')).relative_to(d)),recovery_s=when('Controlled recovery:')-when('RC Offboard entry confirmed')))
        extras.extend(a)
    save('split.csv',result);save('split_trace.csv',traces);save('split_extra.csv',extras)
    z=pd.DataFrame(result).query("phase=='active'")
    print(z.groupby(['test','method']).mae_N.mean().unstack().round(3))
    print(z[z.test=='standard'].pivot(index='case',columns='method',values='mae_N').round(3))

