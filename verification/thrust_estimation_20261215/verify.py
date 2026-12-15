"""Additional recorded nominal trials, metrics QA, timing sensitivity. Run from project with python3 -B verify.py."""
from replay import *
import pandas as pd
from pathlib import Path

def extra():
    rows=[]
    for i,name in enumerate(('lut_amax2826_hj814_tu','lut_amax2826_l21ah4i9')):
        d=RUNS/name
        log=next(d.rglob('*.ulg'))
        lines=(d/'controller.log').read_text().splitlines()
        def when(k):return float(re.search(r'\[(\d+\.\d+)\]',next(l for l in lines if k in l))[1])
        start=when('RC Offboard entry confirmed')
        x,on,off=inputs(d,log)
        case=dict(id=f'check{i+1}',run=name,log=str(log.relative_to(d)),hold_s=off,recovery_s=when('Controlled recovery:')-start,priority_s=when('speed_priority=1')-start)
        res=replay(case,['standard'])
        for r in res[0]:
            if r['phase']=='active':rows.append(dict(**r,run=name,prefix_error=res[5][0]['max_error_N']))
    write('additional_nominal.csv',rows)

def verify():
    def rd(k):return pd.read_csv(OUT/(k+'.csv'))
    a=rd('metrics').query('phase=="active"')
    c=rd('checks')
    s=rd('stress')
    t=rd('trace')
    q=rd('lag')
    d=rd('dob_overlap')
    extra=rd('additional_nominal')
    assert len(c)==11 and len(a)==55 and len(s)==550
    assert c.max_error_N.max()==0 and extra.prefix_error.max()==0
    assert np.isfinite(t[METHODS].values).all() and (t[METHODS]>=0).all().all()
    assert {r for r in c.case}==set(a.case) and set(a.model)==set(METHODS)
    ma=a.pivot(index='case',columns='model',values='mae')
    pk=a.pivot(index='case',columns='model',values='peak')
    ma0=ma.drop('REF');pk0=pk.drop('REF')
    lag=q.groupby('method').lag_s.agg(['median','max','count'])
    ss=pd.concat([s,a]).groupby(['test','model']).mae.mean().unstack()
    print('additional',extra.pivot(index='case',columns='model',values='mae').round(4))
    print('lag',lag)
    print('mean reduction, worst case, max peak',1-ma0.G.mean()/ma0.LUT.mean(),(1-ma0.G/ma0.LUT).min(),pk0.G.max(),pk0.LUT.max())
    near=d[(abs(d.dob)>.3)&(abs(d.G_vertical)>.3)]
    print('same sign',sum(near.dob*near.G_vertical>0),len(near),'n',len(t),len(d),'clipped',a.groupby('model').cap_share.max().to_dict())
    out=[]
    for key,z in t[t.phase!='recovery'].groupby('case'):
        for k in METHODS:
            for i in [-1,0,1]:
                delta=(z[k]-z.actual_N.shift(i)).dropna()
                out.append(dict(case=key,model=k,label_time_offset_ms=-20*i,mae_N=delta.abs().mean()))
                if not i:assert abs(ma.loc[key,k]-delta.abs().mean())<1.e-7
    write('alignment.csv',out)
    print(pd.DataFrame(out).groupby(['label_time_offset_ms','model']).mae_N.mean().unstack().round(3))
    agg=[]
    for m in METHODS:
        agg.append(dict(method=m,nominal_mae=ma.loc['REF',m],mismatch_mean_mae=ma0[m].mean(),mismatch_reduction=1-ma0[m].mean()/ma0.LUT.mean(),
            cases_below_half=int((ma0[m]<=ma0.LUT*.5).sum()),worst_peak=pk0[m].max(),cases_peak_lower=int((pk0[m]<pk0.LUT).sum()),
            average_all=ma[m].mean(),pooled_all=(t.loc[t.phase!='recovery',m]-t.loc[t.phase!='recovery','actual_N']).abs().mean()))
    write('scorecard.csv',agg)
    sources=[ROOT/'config/controller.yaml',ROOT/'ros2/velocity_offboard/src/node.cpp',ROOT/'verification/aero_support25/controller/aero_thrust_altitude_controller.hpp',ROOT/'verification/aero_support25/controller/propulsion_lut.hpp']
    from sys import path
    path.insert(0,str(OLD))
    from matrix import check_base
    check_base()
    print('same fixture, settings and headers')
    for k in sources:print(k.name,digest(k)[:12])
if __name__=='__main__':
    extra();verify()

