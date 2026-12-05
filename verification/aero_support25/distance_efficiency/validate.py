from pathlib import Path
import csv,json
P=Path(__file__).resolve().parent
rows=list(csv.DictReader((P/'adaptive.csv').open()))
assert len(rows)==21
for r in rows:
 assert r['pass']=='1',r
 assert float(r['total_m'])<1500
 assert float(r['max_h_error'])<5
 assert float(r['min_forward'])>=-1e-6
 assert r['reason']=='distance'
nom=[r for r in rows if r['lag'] in ['0.25','0.5'] and r['drag']=='1' and r['support']=='0.25' and r['delay']=='0']
old=list(csv.DictReader((P/'comparison.csv').open()))
comparison=[]
for r in nom:
 b=next(x for x in old if x['budget']=='4.5' and x['lag']==r['lag'] and x['drag']=='1' and x['support']=='0.25')
 comparison.append({'lag_s':float(r['lag']),'old_speed_kmh':float(b['max_kmh']),'new_speed_kmh':float(r['max_kmh']),
  'old_handover_distance_m':float(b['total_m']),'new_handover_distance_m':float(r['total_m']),
  'distance_gain_m':float(r['total_m'])-float(b['total_m']),
  'speed_gain_kmh':float(r['max_kmh'])-float(b['max_kmh']),
  'extra_acceleration_time_s':float(r['recovery_s'])-float(b['recovery_s'])})
report={'scope':'offline translational/attitude/motor model; no actual PX4 Hold acknowledgement',
 'passed':True,'conditions':21,'max_handover_distance_m':max(float(r['total_m']) for r in rows),
 'max_height_error_m':max(float(r['max_h_error']) for r in rows),
 'max_step_ms_on_host':max(float(r['max_step_ms']) for r in rows),
 'nominal_comparison':comparison,
 'fixed_budget_stress_failures':sum(r['pass']=='0' for r in csv.DictReader((P/'stress.csv').open())),
 'actual_new_gazebo_flight':False}
(P/'summary.json').write_text(json.dumps(report,indent=2))
print(json.dumps(report,indent=2))
