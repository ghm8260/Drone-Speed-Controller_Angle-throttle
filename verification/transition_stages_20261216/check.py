"""Read-only consistency check for the generated reports plus diagnostics for interrupted runs."""
from aggregate import *
import re
v=pd.read_csv(R/'metrics.csv'); a=pd.read_csv(R/'summary.csv'); audit=read(R/'audit.json')
def txt(p):return p.read_text(errors='replace') if p.is_file() else ''
extra=[]
for tr in audit['excluded']:
    d=RUNS/tr['run']
    log=txt(d/'controller.log')
    q=[line.split('Disabled:')[-1].split('. Confirm Hold')[0] for line in log.splitlines() if 'Disabled:' in line]
    msg=next((line for line in q if any(s in line for s in ['feedback','fault','lost'])),tr['issue'])
    ff=d/'feedback.csv';dc=d/'transition.csv'
    meta=read(d/'automated_result.json') if (d/'automated_result.json').exists() else {}
    def frame(p):return pd.read_csv(p) if p.exists() and p.stat().st_size else pd.DataFrame()
    y=frame(ff);f=frame(dc)
    phase='before entry' if 'RC Offboard entry confirmed' not in log else 'during offboard'
    if len(y) and y.recovery.iloc[-1]:phase='braking'
    elif len(y) and y.priority.iloc[-1]:phase='speed priority'
    elif len(y):phase='transition'
    extra.append(dict(**tr,detail=msg,phase=phase,logged_s=(y.t.max() if len(y) else None),max_planner_us=f.us.max() if len(f) else None,
        checks_failed=' / '.join(q['name'] for q in meta.get('checks',[]) if not q['passed']),failsafe='Failsafe activated' in txt(d/'px4_console.log')))
pd.DataFrame(extra).to_csv(R/'interruptions.csv',index=False,encoding='utf-8-sig')
if extra:print(pd.DataFrame(extra)[['stage','case','phase','detail']].to_string(index=False))
assert np.all(v.update_pct>90) and v.run.nunique()==52
assert len(set(audit['controller'].values()))==4
for k in ['first10_abs','first10_rms','gt_abs','peak_kmh','priority_exact_s','target_s','steady_rms','full_abs']:
    assert np.allclose(a[a.group=='all'].set_index('stage').loc[steps,k],v.groupby('variant')[k].mean().loc[steps])
print('screen',v.groupby('variant')[['checks','rpm','above_s','max_forward','last_speed','steady_error_pp','max_step_pct','max_us','p99_us','max_paths','cap_count','fractional_count','nose_up_count','constrained']].max().round(6).to_string())
print('passes',v.groupby('variant')[['passed','normal_hold','failsafe']].sum())
print('checks / reached',v.groupby('variant')[['target_s','tr_finish','priority_exact_s','recover_s']].count())
print('stage3',v[v.variant=='S3'][['case','cap_count','constrained','fractional_count','nose_up_count','peak_pred_h','peak_pred_v','max_us']].round(3).to_string(index=False))
print('X2 and X4',v[v.case.isin(['X2','X4'])][['case','variant','first10_min','first10_max','gt_abs','target_s','priority_exact_s','steady_rms','peak_kmh','pitch_49','collective_49','pitch_57','collective_57']].round(4).to_string(index=False))
page=txt(R/'report.html')
assert all((R/h).is_file() for h in re.findall('href="([^"]+)"',page))
obj=json.loads(page.split('const series=')[1].split(';')[0])
assert set(obj)==set(cases)
for k,s in obj.items():
    assert len(s)==4
    for run in s:assert np.isfinite(run).all() and len(run)>500
print('Verified hashes, raw trial count, matched metrics, links, chart data')

