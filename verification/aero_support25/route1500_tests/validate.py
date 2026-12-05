from pathlib import Path
import csv,json
p=Path(__file__).resolve().parent
rows=list(csv.DictReader((p/'robustness.csv').open()))
assert len(rows)==13 and all(r['pass']=='1' for r in rows)
assert all(float(r['total_m'])<1500 and float(r['max_h_error'])<5 and float(r['min_forward'])>=-.05 for r in rows)
assert all(r['eq_limited']=='0' and r['reason']=='distance' for r in rows)
assert all(float(r['descent_s'])==0 for r in rows)
summary={'scope':'offline translational+attitude/motor lag model; no Gazebo/PX4 Hold acknowledgement',
 'passed':True,'cases':len(rows),'max_distance_m':max(float(r['total_m']) for r in rows),
 'max_height_error_m':max(float(r['max_h_error']) for r in rows),
 'max_step_ms_on_WSL':max(float(r['max_step_ms']) for r in rows),
 'speed_range_kmh':[min(float(r['max_kmh']) for r in rows),max(float(r['max_kmh']) for r in rows)],
 'results':rows}
(p/'summary.json').write_text(json.dumps(summary,indent=2))
print('PASS: 13/13 uncertainty cases, below1500m and5m height envelope; no reverse or equilibrium clipping; unnecessary descent rejected.')
print('Worst distance:',summary['max_distance_m'],'height error:',summary['max_height_error_m'])
