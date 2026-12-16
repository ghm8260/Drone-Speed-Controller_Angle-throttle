from score import *
f=pd.read_csv(R/'metrics.csv');t=pd.read_csv(R/'traces.csv')
hist=history()
p=read(R/'plan.json')
assert len(hist)==27 and f.active_end_s.min()>7 and (f.hold_s>10).all()
raw=[]
for row in hist:
    d=RUNS/row['run']
    a=read(d/'automated_result.json')
    if row['issue']:
        v,trace=score(row,p)
    else:
        v=f[f.run==d.name].iloc[0].to_dict()
    raw.append({k:v[k] for k in ['case','variant','run','passed','checks_pass','failed','normal_hold','first10_abs','first10_rms','gt_abs','target_s','peak_kmh','max_forward','full_abs','rpm','ulg_sha256']}|dict(excluded=bool(row['issue']),issue=row['issue']))
trials=pd.DataFrame(raw)
trials.to_csv(R/'attempts.csv',index=False,encoding='utf-8-sig')
print('first attempts',trials.drop_duplicates(['case','variant']).groupby('variant').agg({'passed':'sum','first10_abs':'mean','normal_hold':'sum'}))
print('all attempts',trials.groupby('variant').passed.agg(['count','sum']))
a=t[t.time_s<7].groupby(['case','variant'])
b=a.agg(n=('time_s','size'),peak=('h_m',lambda x:x.abs().max()),gt_peak=('gt_h_m',lambda x:x.abs().max()),rms=('h_m',rms),max_v=('vup',lambda x:x.abs().max()),v_end=('kmh','last')).reset_index()
assert b.n.eq(350).all()
print(b.groupby('variant').mean(numeric_only=True))
b.to_csv(R/'common7.csv',index=False,encoding='utf-8-sig')
print('modes',f.groupby(['variant','planned','normal_hold']).size())
print('max hold abs',f.groupby('variant').last_h.apply(lambda x:x.abs().max()))
print('time out and envelope',f.disabled.str.extract(r'(controller fault 5|height/vertical-speed envelope|Hold/mode change confirmed)')[0].value_counts())
assert f[f.variant=='v261215'].last_h.abs().gt(.3).all() and f.last_v.lt(.1).all()
assert (trials.groupby('variant').size()==[14,13]).all()
