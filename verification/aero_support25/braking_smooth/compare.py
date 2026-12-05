from pathlib import Path
import sys,subprocess,os,json,hashlib,shutil
ROOT=Path(__file__).resolve().parents[3]
HERE=Path(__file__).resolve().parent
baseline='20261205T123209725985Z'
ids=['20261205T124426083070Z','20261205T124719940112Z','20261205T125242094622Z','20261205T125813281569Z','20261205T130335856539Z','20261205T130632150065Z',sys.argv[1],sys.argv[2]]
results=[]
env=dict(os.environ,VELOCITY_ANALYSIS_DIR='analysis_braking_smooth')
for ident in [baseline]+ids:
 run=ROOT/'sitl/runs'/ident
 subprocess.run(['python3',str(HERE.parent/'braking_authority/analyze_sitl.py'),str(run)],env=env,stdout=subprocess.DEVNULL,check=True)
 d=json.loads((run/'analysis_braking_smooth/summary.json').read_text())
 d['ulog_sha256']=hashlib.sha256(next(run.rglob('*.ulg')).read_bytes()).hexdigest()
 results.append(d)
before=results[0];final=results[-2:]
assert all(x['passed'] for x in final)
assert all(x['early_thrust_rebound']['rise']<before['early_thrust_rebound']['rise']*.6 for x in final)
assert all(x['brake_height_error_m']['max']<before['brake_height_error_m']['max']*.7 for x in final)
assert all(1695<x['brake_distance_m']<1705 for x in final)
physical={}
for d in final:
 run=Path(d['run']);base=ROOT/'sitl/runs'/baseline
 physical[run.name]={name:hashlib.sha256((run/name).read_bytes()).hexdigest()==hashlib.sha256((base/name).read_bytes()).hexdigest() for name in ['simulation/t022/model.sdf','plugins/libAnisotropicDrag.so','plugins/libT022MulticopterMotorModel.so','plugins/libThrottleSchedulerPX4.so']}
 assert all(physical[run.name].values())
out={'physical_files_unchanged':physical,'baseline':before,'candidates':results[1:],'final_runs':ids[-2:],'improvement_verified':True}
(HERE/'sitl_comparison.json').write_text(json.dumps(out,indent=2))
e=HERE/'evidence';e.mkdir(exist_ok=True)
for label,d in [('baseline',before),('final_50m',final[0]),('final_20m',final[1])]:
 run=Path(d['run'])
 for src,dst in [('analysis_braking_smooth/flight.png',label+'.png'),('controller.yaml',label+'.yaml'),('manifest.json',label+'_manifest.json'),('controller.log',label+'_controller.txt')]:
  shutil.copy2(run/src,e/dst)
for d in final:
 print(json.dumps({k:d[k] for k in ['run','peak_kmh','brake_height_error_m','brake_vertical_up_mps','early_thrust_rebound','brake_attitude_error_deg','brake_motor_min','brake_distance_m','maximum_distance_m','hold_max_backward_excursion_m','hold_observed_s']},indent=2))
