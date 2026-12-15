"""Read-only completion checks and comparison against the archived baseline summary."""
from launch import *
import pandas as pd, numpy as np, re
freeze()
v=pd.read_csv(R/'metrics.csv')
a=v.query("variant=='baseline'").set_index('case')
b=v.query("variant=='feedback'").set_index('case')
ref=pd.read_csv(D/'flights.csv').set_index('case')
assert list(a.index)==list(b.index)==list(ref.index) and len(b)==13
assert len(set(v.run))==26 and v.checks.eq(12).all()
assert len([r for r in history() if not r['issue']])==13
for name,p in [('max_kmh','peak_kmh'),('min_h','full_min'),('max_h','full_max'),('stop_m','stop_m'),('target_s','target_s')]:
    assert np.max(abs(ref[name]-a[p]))<1e-5,(name,np.max(abs(ref[name]-a[p])))
raw=(R/'report.html').read_text()
assert all((R/r).is_file() for r in re.findall('href="([^"]*)"',raw))
obj=json.loads(raw.split('const data=')[1].split(';\n')[0])
assert set(obj)==set(cases)
for k,group in obj.items():
    for variant in ('baseline','feedback'):
        f=np.array(group[variant]);assert np.isfinite(f).all() and f.shape[0]>600 and f.shape[1]==5
    for folder in (a.loc[k,'run'],b.loc[k,'run']):
        assert (RUNS/folder/'automated_result.json').is_file()
print('verified 13 pairs, links, traces, archived metrics and hashes')
print('Summary')
print('n',len(v),'failed',v[~v.passed].run.tolist(),'failsafes',v[v.failsafe].run.tolist())
print('time max speed-priority',v.priority_s.max(),'min braking',v.brake_s.min(),'max delta speed',abs(b.peak_kmh-a.peak_kmh).max())
print('max forward',b.max_forward.max(),'max rpm',b.rpm.max(),'above warning',int((b.above_s>0).sum()))
print('update min',b.update_pct.min(),'priority throttle max diff pp',b.priority_max_error_pp.max())
print('early and 10-25 residual RMS',b[['early_nominal_res','early_corrected_res','early_joint_res','fast_nominal_res','fast_corrected_res','fast_joint_res']].mean().round(4).to_dict())
for phase in ['early','fast']:
    print(phase,'instances of higher residual after DOB',b.index[b[phase+'_joint_res']>b[phase+'_corrected_res']].tolist())
print('recovery missing',a.index[a.recover_s.isna()].tolist(),b.index[b.recover_s.isna()].tolist())
print('max hold speed final',b.last_speed.max(),'max abs height final',b.last_h.abs().max())
print('max first10 cases',a.first10_abs.idxmax(),b.first10_abs.idxmax(),a.first10_abs.max(),b.first10_abs.max())
print('max abs 10-25',a.h_priority_abs.max(),b.h_priority_abs.max())
print('10-25 baseline vs feedback, first10 max vs feedback, settling')
print(pd.concat([a.h_priority_rms,b.h_priority_rms,a.first10_abs,b.first10_abs,a.recover_s,b.recover_s],axis=1).round(3).to_string())

