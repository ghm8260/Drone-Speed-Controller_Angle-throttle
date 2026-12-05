from pathlib import Path
import csv,json
ROOT=Path(__file__).resolve().parent
rows=list(csv.DictReader((ROOT/'comparison.csv').open()))
assert len(rows)==41
assert all(r['pass']=='1' for r in rows)
full=[r for r in rows if r['mode']=='full']
assert all(r['reason']=='planned_1500' and 1500<=float(r['recovery_x'])<1503 for r in full)
assert all(float(r['min_forward'])>=-1e-6 and float(r['total_m'])<2000 and float(r['budget_slack'])>0 for r in full)
assert all(float(r['final_speed'])<.5 and abs(float(r['final_vup']))<.2 and abs(float(r['final_height_error']))<.3 for r in full)
def select(mode,lag=.5,d=0):
 return next(r for r in rows if r['mode']==mode and float(r['lag'])==lag and int(r['disturbance'])==d and float(r['noise'])==0)
comparison=[]
for lag in [.25,.5,.75]:
 old,new=select('baseline',lag),select('full',lag)
 assert float(new['first280_s'])<float(old['first280_s'])
 assert float(new['max_h_error'])<float(old['max_h_error'])
 comparison.append({'lag_s':lag,'baseline':old,'candidate':new})
for d in [1,2]:
 assert float(select('full',d=d)['dob_error'])<.02
# A disturbance during braking: isolate DOB benefit against identical fast coordinated transition.
assert float(select('full',d=4)['maxh_recovery'])<float(select('coord_only',d=4)['maxh_recovery'])
summary={'passed':True,'case_count':len(rows),
 'scope':'Offline translational force model with prescribed attitude/motor lag; actual runtime C++ core and YAML. No PX4/Gazebo flight or final Hold dynamics.',
 'physical_model':'unchanged T022 surrogate, CT(J), motor and drag; collective cap .8, perpendicular aero scale .25',
 'comparison':comparison,'cases':rows}
(ROOT/'results.json').write_text(json.dumps(summary,indent=2))
for x in comparison:
 print('lag',x['lag_s'],'t280',x['baseline']['first280_s'],'->',x['candidate']['first280_s'],
       'max altitude error',x['baseline']['max_h_error'],'->',x['candidate']['max_h_error'])
print('PASS:',len(rows),'comparison, force disturbance and noise cases')
print('Braking vertical disturbance, coord_only/full height:',
 select('coord_only',d=4)['maxh_recovery'],select('full',d=4)['maxh_recovery'])
