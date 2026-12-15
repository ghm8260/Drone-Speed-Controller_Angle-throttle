"""Stage 4. Compare runs that differ only in transition planning. Run after score.py per stage."""
import json,hashlib
from pathlib import Path
import pandas as pd,numpy as np
HERE=Path(__file__).resolve().parent
R=HERE/'results'
FB=HERE.parent/'force_feedback_20261216'
ROOT=HERE.parents[1]
RUNS=ROOT/'sitl/runs'
def read(p):return json.loads(p.read_text())
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
groups=read(R/'S1/serial_plan.json')['conditions']
cases=list(groups)
steps=['S0','S1','S2','S3']
labels=['S0 보정 기준','S1 예측 확대','S2 가용 추력','S3 연속 조절']
def combine():
    arr=[];times=[];trials=[]
    for name in steps[1:]:
        path=R/name
        meta=read(path/'serial_plan.json')
        assert meta['conditions']==groups
        attempts=[json.loads(l) for l in (path/'runs.jsonl').read_text().splitlines()]
        trials.extend(attempts)
        for key in cases:assert len([r for r in attempts if not r['issue'] and r['case']==key])==1
        arr.append(pd.read_csv(path/'metrics.csv'))
        times.append(pd.read_csv(path/'traces.csv'))
    v=pd.concat(arr,ignore_index=True)
    t=pd.concat(times,ignore_index=True)
    assert len(v)==52 and v.run.nunique()==52 and len(v.groupby(['variant','case']))==52
    assert len(t.groupby(['variant','case']))==52
    assert v.checks.eq(12).all()
    source=pd.read_csv(FB/'results/metrics.csv').query("variant=='feedback'").set_index('case').loc[cases]
    ref=v[v.variant=='S0'].set_index('case').loc[cases]
    for col in ['target_s','first10_abs','first10_rms','full_abs','peak_kmh','stop_m','dob_rms','locked_rms','priority_exact_s']:
        assert np.allclose(ref[col],source[col],rtol=0,atol=1.e-6,equal_nan=True),col
    assert ref.run.tolist()==source.run.tolist()
    # Verify controller source, aircraft, YAML and plugins per flight against the matching S0 flight.
    for k in cases:
        a=read(RUNS/ref.loc[k,'run']/'manifest.json')
        for row in v[v.case==k].itertuples():
            d=RUNS/row.run
            m=read(d/'manifest.json')
            allowed={'controller','aero_thrust_altitude_controller.hpp','transition.inc'}
            assert {key:h for key,h in m['files'].items() if key not in allowed}=={key:h for key,h in a['files'].items() if key not in allowed}
            assert m['parameters']==a['parameters'] and m['px4_binary_sha256']==a['px4_binary_sha256']
            if row.variant!='S0':
                assert (m['transition_stage']==int(row.variant[1]))
                assert sha(d/'controller')==read(R/row.variant/'serial_plan.json')['new']['controller']
    # Fixed high-speed common window for this batch, chosen from transition completion.
    low=max(12,int(np.ceil(v.priority_exact_s.max()+.2)))
    high=min(25,int(np.floor(v.brake_s.min()-.1)))
    assert low+3<=high,(low,high)
    for i,row in v.iterrows():
        z=t[(t.variant==row.variant)&(t.case==row['case'])]
        assert len(z)>500
        part=z[z.time_s.between(low,high,inclusive='left')]
        assert len(part)==(high-low)*50
        v.loc[i,'steady_rms']=np.sqrt(np.mean(part.h_m**2))
        v.loc[i,'steady_peak']=max(abs(part.h_m))
        v.loc[i,'steady_error_pp']=max(abs(part.collective-.85))*100
        v.loc[i,'steady_gt_rms']=np.sqrt(np.mean(part.gt_h_m**2))
        # Diagnostics for a direct 20 ms-grid comparison around peak descent.
        for l,r in [(4.9,5.7),(5.7,5.9)]:
            z0=z[z.time_s.between(l,r,inclusive='left')]
            for key in ['h_m','pitch','pitch_sp','collective','vup']:
                v.loc[i,key+'_'+str(int(10*l))]=z0[key].mean()
    v.to_csv(R/'metrics.csv',index=False,encoding='utf-8-sig')
    t.to_csv(R/'traces.csv',index=False,float_format='%.7f',encoding='utf-8-sig')
    summary=[];delta=[]
    for name,keys in [('all',cases),('drag',[k for k in cases if not k.startswith('X')]),('mixed',[k for k in cases if k.startswith('X')]),('X2_X4',['X2','X4'])]:
        prev=None
        for stage in steps:
            f=v[v.variant==stage].set_index('case').loc[keys]
            if prev is None:prev=f;first=f
            summary.append(dict(group=name,stage=stage,n=len(f),
                check_pass=int(f.passed.sum()),normal_hold=int(f.normal_hold.sum()),settled=int(f.recover_s.notna().sum()),
                worst=f.first10_abs.max(),worst_case=f.first10_abs.idxmax(),worst_gt=f.gt_abs.max(),worst_all=f.full_abs.max(),
                better_prior=int((f.first10_abs<prev.first10_abs).sum()),better_ref=int((f.first10_abs<first.first10_abs).sum()),
                **{k:f[k].mean() for k in ['first10_abs','first10_min','first10_max','first10_rms','first10_vz','gt_abs','gt_rms','gt_v_peak','recover_s','tr_finish','target_s','tgt_sust_s','priority_exact_s','steady_rms','steady_gt_rms','steady_peak','pitch_ripple','pitch_sp_ripple','u_ripple_pp','dob10_rms','dob_rms','peak_kmh','full_abs','stop_m','last_speed','cap_s','fractional_s','nose_up_s','median_us','p99_us']}))
            if name=='all' and stage!='S0':
                for k in keys:
                    for tag,base in [('reference',first),('previous',prev)]:
                        delta.append(dict(case=k,stage=stage,compare=tag,**{col:f.loc[k,col]-base.loc[k,col] for col in ['first10_abs','first10_rms','gt_abs','recover_s','target_s','priority_exact_s','steady_rms','peak_kmh','stop_m','full_abs','pitch_ripple','u_ripple_pp']}))
            prev=f
    ag=pd.DataFrame(summary)
    ag.to_csv(R/'summary.csv',index=False,encoding='utf-8-sig')
    pd.DataFrame(delta).to_csv(R/'changes.csv',index=False,encoding='utf-8-sig')
    audit=dict(window=[low,high],paired_cases=13,runs=len(v),new_trials=len(trials),
               excluded=[dict(stage=row['stage'],case=row['case'],run=row['run'],issue=row['issue']) for row in trials if row['issue']],
               yaml=meta['yaml'],harness=meta['harness'],controller={name:sha(RUNS/v[v.variant==name].run.iloc[0]/'controller') for name in steps},
               scripts={p.name:sha(p) for p in [HERE/'prepare.py',HERE/'transition.inc',HERE/'launch.py',HERE/'score.py',HERE/'aggregate.py']})
    (R/'audit.json').write_text(json.dumps(audit,indent=2))
    print(ag[ag.group=='all'].drop(columns='group').set_index('stage').T.round(5).to_string())
    print('window',low,high,'excluded',len(audit['excluded']))
    print(v.pivot(index='case',columns='variant',values='first10_abs').loc[cases].round(4).to_string())
if __name__=='__main__':combine()

