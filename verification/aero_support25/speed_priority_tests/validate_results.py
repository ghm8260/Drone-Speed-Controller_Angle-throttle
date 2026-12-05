from pathlib import Path
import csv,json
p=Path(__file__).resolve().parent
rows=list(csv.DictReader((p/'results.csv').open()))
assert len(rows)==14 and all(r['control_pass']=='1' for r in rows)
metrics=[]
for f in sorted(p.glob('*_lag*.csv')):
 r=list(csv.DictReader(f.open()))
 assert all(0.05-1e-6<=float(x['u'])<=.80+1e-6 for x in r), f
 ref=float(f.stem.split('_h')[1].split('_')[0])
 assert max(abs(float(x['h'])-ref) for x in r)<10, f
 assert max(abs(float(x['vup'])) for x in r)<3, f
 assert abs(float(r[-1]['h'])-ref)<.3, f
 assert float(r[-1]['speed'])<.5 and abs(float(r[-1]['vup']))<.2, f
 if f.name.startswith('priority'):
  assert any(x['priority']=='1' for x in r), f
  assert min(float(x['h']) for x in r)<ref-5, f
 metrics.append({'case':f.stem,'min_height':min(float(x['h']) for x in r),
  'final_height':float(r[-1]['h']),'max_collective':max(float(x['u']) for x in r)})
(p/'summary.json').write_text(json.dumps({'scope':'offline translational model with attitude/motor lag; no actual PX4 Hold acknowledgement',
 'passed':True,'cases':14,'metrics':metrics,'results':rows},indent=2))
print('PASS: 14 flight cases; cap80, height corridor, speed-priority activation, return to captured altitude and handover readiness.')
