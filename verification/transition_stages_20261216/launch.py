"""13 pre-existing drag fixtures. Reuse the immutable baseline, run the adaptive controller in isolation."""
import os,sys,csv,tempfile,json,time,subprocess,threading,shutil
from pathlib import Path
from prepare import STAGE,FB,HERE,ROOT,BUILD,CTRL,ROS,sha
D=HERE.parent/'drag_holdout_20261215'
RUNS=ROOT/'sitl/runs'
R=HERE/'results'/f'S{STAGE}'
R.mkdir(exist_ok=True)
ISO=HERE.parent/'amax_robustness_20261215/isolated.sh'
HARNESS=HERE.parent/'amax_closed_loop_20261215/closed_loop.py'
def read(p):return json.loads(p.read_text())
def log(p):return p.read_text(errors='replace') if p.exists() else ''
def history():return [json.loads(line) for line in log(R/'runs.jsonl').splitlines()]
cases={r['case']:r['run'] for r in csv.DictReader((FB/'results/metrics.csv').open(encoding='utf-8-sig')) if r['variant']=='feedback'}
source=read(FB/'results/serial_plan.json')
plan=read(D/'plan.json')
assert len(cases)==13 and set(cases)==set(plan['cases'])
writers=threading.Lock()
replacements={'transition.inc':CTRL/'transition.inc','controller':BUILD/'controller','node.cpp':ROS/'src/node.cpp','aero_thrust_altitude_controller.hpp':CTRL/'aero_thrust_altitude_controller.hpp','feedback.hpp':CTRL/'feedback.hpp','adaptive_force_estimator.hpp':CTRL/'adaptive_force_estimator.hpp'}
def freeze():
    subprocess.run(['sha256sum','--check','--quiet',str(BUILD/'hash.txt')],check=True)
    for k,h in plan['files'].items():assert sha(ROOT/k)==h,k
    rec=dict(baselines=cases,conditions=plan['cases'],stage=STAGE,baseline_hash=source['new']['controller'],yaml=plan['yaml'],harness=sha(HARNESS),isolator=sha(ISO),
             new={k:sha(p) for k,p in replacements.items()},scripts={p:sha(HERE/p) for p in ['prepare.py','transition.inc','build.sh',f'stage{STAGE}.diff']},
             rule='First complete flight per condition; repeat only infrastructure failures. Preserve all attempts. No change to flight gates.')
    path=R/'serial_plan.json'
    if not path.exists():path.write_text(json.dumps(rec,indent=2))
    assert read(path)==rec
def make(k):
    src=RUNS/cases[k];m=read(src/'manifest.json')
    assert m['automated_validation']['software_only'] and m['automated_validation']['default_mavlink_disabled']
    assert m['drag_validation']['case']==k and m['drag_validation']['plan']==sha(D/'plan.json')
    assert m['files']['controller']==source['new']['controller'] and m['files']['controller.yaml']==plan['yaml']
    assert all(m['files'][name]==h for name,h in source['new'].items())
    assert sha(HARNESS)==source['harness'] and sha(ISO)==source['isolator']
    assert all(sha(src/p)==h for p,h in m['files'].items())
    d=Path(tempfile.mkdtemp(dir=RUNS,prefix=f'transition16_S{STAGE}_'+k+'_'))
    for name in ('tmp','shm','home','dynamics','ros_logs','runtime'):(d/name).mkdir(mode=0o700)
    shutil.copytree(src/'etc',d/'etc')
    for name in list(m['files'])+['transition.inc']:
        if name.startswith('etc/'):continue
        p=replacements.get(name,src/name)
        (d/name).parent.mkdir(exist_ok=True,parents=True)
        shutil.copy2(p,d/name)
        assert (d/name).resolve().is_relative_to(d)
        if name in replacements:m['files'][name]=sha(p)
    m['run']=str(d);m['transition_stage']=STAGE;m['force_feedback']=dict(baseline=src.name,plan=sha(R/'serial_plan.json'),enabled=True)
    m['controller_config']['controller_unchanged']=False
    (d/'manifest.json').write_text(json.dumps(m,indent=2))
    for name in ['ISOLATED_SOFTWARE_TEST','FORCE_FEEDBACK_SITL_ONLY']:(d/name).write_text('Software test only\n')
    return d
def trial(k):
    slot=0;n=1
    d=make(k);start=time.time()
    def echo(*s):print(time.strftime('%T'),k,d.name,*s,flush=True)
    echo('start',slot,n)
    cpu=24//n
    argv=['taskset','-c',f'{cpu*slot}-{cpu*(slot+1)-1}','bash',str(ISO),str(d)]
    with (d/'launcher.log').open('w') as f:
        code=subprocess.run(argv,stdout=f,stderr=subprocess.STDOUT,cwd=ROOT).returncode
    r=read(d/'automated_result.json') if (d/'automated_result.json').is_file() else {}
    cl=log(d/'controller.log');px=log(d/'px4_console.log')
    active=cl.partition('RC Offboard entry confirmed')[2]
    metrics=r.get('full_flight_metrics',{})
    issue=''
    if not active:issue='no entry: '+str(r.get('error','no offboard'))
    elif any(q in active for q in ['controller fault 3','RC feedback lost','feedback stale:']):issue='clock or transport fault'
    elif 'TIMEOUT!' in px and 'Failsafe activated' in px:issue='sensor timeout'
    elif not metrics:issue='incomplete: '+str(r.get('error','no metrics'))
    row=dict(stage=STAGE,case=k,run=d.name,baseline=cases[k],workers=n,issue=issue,code=code,passed=r.get('passed',False),duration_s=round(time.time()-start,1),checks_failed=[q['name'] for q in r.get('checks',[]) if not q['passed']],reason=r.get('brake_reason'),metrics=metrics)
    (d/'feedback_result.json').write_text(json.dumps(row,indent=2))
    with writers:
        with (R/'runs.jsonl').open('a') as f:print(json.dumps(row),file=f)
        echo(issue or 'scored',row['passed'],row['checks_failed'],row['reason'],[round(metrics.get(p) or 0,3) for p in ['max_speed_kmh','height_min_delta_m','height_max_delta_m','stopped_forward_m']])
    return row
def main():
    freeze()
    order=['REF','X2','X3','X1','X4','B80','B120','R80','R120','LL','HH','HL','LH']
    args=sys.argv[1:] or order
    assert set(args)<=set(cases)
    for cycle in range(5):
        records=history()
        todo=[k for k in args if not any(r['case']==k and not r['issue'] for r in records) and sum(r['case']==k and r['workers']==1 for r in records)<=cycle]
        if not todo:continue
        for k in todo:
            freeze()
            row=trial(k)
            if not row['issue']:
                d=RUNS/row['run']
                with (d/'feedback.csv').open() as stream: logged=list(csv.DictReader(stream))
                assert logged and sum(int(j['updated']) for j in logged)>.9*len(logged), 'missing 8 ms updates'
                with (d/'transition.csv').open() as stream: path=list(csv.DictReader(stream))
                assert path and all(float(q['du_angle'])<=float(q['tilt_rate_limit'])+1.e-6 for q in path)
                print(f"S{STAGE} {k} N={len(path)} cap={sum(int(q['cap']) for q in path)} recovery={sum(int(q['back']) for q in path)} min_scale={min(float(q['scale']) for q in path):.3f}",flush=True)
    assert all(sum(r['case']==k and not r['issue'] for r in history())==1 for k in args)
    print(f'S{STAGE} complete',flush=True)
if __name__=='__main__':main()

