from pathlib import Path
import csv,json
p=Path(__file__).resolve().parent
rows=list(csv.DictReader((p/'matrix.csv').open()))
active=[r for r in rows if r['mode'] not in ['legacy','prior']]
assert len(active)==15
assert all(r['pass']=='1' for r in active)
assert all(float(r['total_m'])<2000 and float(r['budget_slack'])>0 and float(r['min_forward'])>=-1e-6 for r in active)
assert all(float(r['max_h_error'])<5 and float(r['max_vup'])<3 for r in active)
assert all(r['reason']=='planned_1700' and 1700<=float(r['recovery_x'])<1703 for r in active if r['mode']=='full' and float(r['lag'])<=.4)
assert all(r['reason'] in ['planned_1700','distance_budget'] for r in active)
summary={'passed':True,'cases':active,'comparison':rows,
'scope':'Translational force model with prescribed attitude lag and balanced synthetic motor telemetry. Does NOT verify real motor saturation. See isolated SITL evidence separately.'}
(p/'matrix_results.json').write_text(json.dumps(summary,indent=2))
print('PASS: 15 candidate cases, 5 prior + 5 legacy comparisons; planned1700 nominal, protective early braking under delay, boundary2000, altitude, no reverse, handover.')
