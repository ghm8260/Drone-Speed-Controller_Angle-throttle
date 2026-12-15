from pathlib import Path
import os,subprocess,time,json,sys
HERE=Path(__file__).resolve().parent;ROOT=HERE.parents[1]
# Reuse the audited software-only RC flight procedure; retain failed flight data.
source=(ROOT/'verification/scheduler_px4_only/sitl_test.py').read_text()
source=source.replace("print(label,ok,flush=True);assert ok,label", "print(label,ok,flush=True)")
source=source.replace("result['passed']=True", "result['passed']=all(c['passed'] for c in result['checks'])")
source=source.replace("('sitl_results_'+os.environ.get('SCHEDULER_REDISTRIBUTION','off')+'.json')", "('result_'+os.environ['MISMATCH_CASE']+'.json')")
source=source.replace('commands=[];setpoints=[];heartbeats=[]','commands=[];setpoints=[];heartbeats=[];sent_collectives=[]')
source=source.replace('lambda m:setpoints.append(time.monotonic())','lambda m:(setpoints.append(time.monotonic()),sent_collectives.append(-float(m.thrust_body[2])))')
source=source.replace("result['passed']=all(c['passed'] for c in result['checks'])","initial=float(re.search(r'Entry collective captured: initial=([0-9.]+)',text)[1]);result['captured_initial_collective']=initial;result['first_sent_collective']=sent_collectives[0]\n check('bumpless_entry_collective',abs(sent_collectives[0]-initial)<.005)\n result['passed']=all(c['passed'] for c in result['checks'])")
(HERE/'sitl_test.py').write_text(source)
from prepare import CASES
selected=sys.argv[1:] or list(CASES)
records=json.loads((HERE/'matrix_execution.json').read_text()) if (HERE/'matrix_execution.json').exists() else []
for case in selected:
 assert case in CASES
 env=os.environ.copy();env['MISMATCH_CASE']=case;env['SCHEDULER_REDISTRIBUTION']='off';env['VELOCITY_TEST_TAKEOFF_M']='50'
 started=time.time();print('START',case,flush=True)
 with (HERE/f'{case}.log').open('w') as log:
  ret=subprocess.run([sys.executable,'-u',str(HERE/'sitl_test.py')],env=env,stdout=log,stderr=subprocess.STDOUT).returncode
 record={'case':case,'returncode':ret,'elapsed_s':time.time()-started};records.append(record)
 (HERE/'matrix_execution.json').write_text(json.dumps(records,indent=2))
 print('END',json.dumps(record),flush=True)
