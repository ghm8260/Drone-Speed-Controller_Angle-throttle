"""New independent plant perturbations. Unmodified PX4 + AMAX LUT controller, no external network."""
from pathlib import Path
import re,sys,json,time,shutil,tempfile,subprocess,os
HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[1]
OLD=HERE.parent/'amax_robustness_20261215'
EST=HERE.parent/'thrust_estimation_20261215'
sys.path.insert(0,str(OLD))
import matrix as base
from matrix import sha,SDF,BASE,SRC
# Body CdA in three axes; each motor drag; KJ (Ct axis only). Unchanged mass, thrust scale, Cp.
CASES=dict(REF=(1.,1.,1.), B80=(.8,1.,1.), B120=(1.2,1.,1.), R80=(1.,.8,1.), R120=(1.,1.2,1.),
           LL=(.8,.8,1.), HH=(1.2,1.2,1.), LH=(.8,1.2,1.), HL=(1.2,.8,1.),
           X1=(.85,1.15,.93), X2=(.85,1.15,1.07), X3=(1.15,.85,.93), X4=(1.15,.85,1.07))
SCRIPTS=[EST/k for k in ['analysis/inputs.py','estimators/forward.py','validation/checks.py','separation/run.py','separation/split.py','separation/given.py']]+[OLD/'matrix.py',OLD/'isolated.sh',HERE.parent/'amax_closed_loop_20261215/closed_loop.py',Path(__file__).resolve()]
def read(p):return json.loads(p.read_text())
def pack(x):return json.dumps(x,indent=2,ensure_ascii=False)+'\n'
def freeze():
    base.check_base()
    m=dict(cases=CASES,estimation='Frozen after definition, before new flights. No parameter refits. Same sensor whitelist, score after prediction.',
           metric='equal-case mean thrust MAE before recovery; report load-specific drag vector error and nominal and mixed groups separately',
           group='first 9 drag only incl. reference, last 4 joint drag and previously untested J scale',
           exclude='Preflight harness/clock/sensor transport failures only; keep flight, envelope and estimator failures. All attempts saved.',
           orig=BASE['files'][SDF],px4=BASE['px4_binary_sha256'],controller=BASE['files']['controller'],yaml=BASE['files']['controller.yaml'],
           files={str(p.relative_to(ROOT)):sha(p) for p in SCRIPTS})
    plan=HERE/'plan.json'
    if not plan.exists():plan.write_text(pack(m))
    assert read(plan)==json.loads(pack(m))
def render(case):
    kb,kr,kj=CASES[case]
    text=base.render(1.,kj)
    for tag,sz,amount in [('cda_x',kb,1),('cda_y',kb,1),('cda_z',kb,1),('rotorDragCoefficient',kr,4)]:
        expr='<'+tag+'>([^<]+)</'+tag+'>'
        assert len(re.findall(expr,text))==amount
        if sz!=1.:
            text=re.sub(expr,lambda m:'<'+tag+'>'+format(float(m[1])*sz,'.13g')+'</'+tag+'>',text)
    return text
def prepare(case):
    d=Path(tempfile.mkdtemp(dir=ROOT/'sitl/runs',prefix='dragtest_'+case+'_'))
    for name in ('tmp','shm','home','dynamics','ros_logs','runtime'):(d/name).mkdir(mode=0o700)
    shutil.copytree(SRC/'etc',d/'etc')
    m=read(SRC/'manifest.json')
    for k in m['files']:
        if k.startswith('etc/'):continue
        (d/k).parent.mkdir(parents=True,exist_ok=True)
        if k==SDF:(d/k).write_text(render(case))
        else:shutil.copy2(SRC/k,d/k)
    m['run']=str(d)
    m['files'][SDF]=sha(d/SDF)
    m['drag_validation']=dict(case=case,factors=CASES[case],plan=sha(HERE/'plan.json'),source=str(SRC))
    (d/'manifest.json').write_text(pack(m))
    (d/'ISOLATED_SOFTWARE_TEST').write_text('Loopback only. Independent drag test '+case+'\n')
    return d
def log(s):
    line=time.strftime('%T')+' '+s
    print(line,flush=True)
    with (HERE/'progress.log').open('a') as stream:print(line,file=stream)
def readlog(p):return p.read_text(errors='replace') if p.exists() else ''
def execute(key,n):
    freeze()
    d=prepare(key)
    start=time.time()
    log(f'{key} attempt={n} {d.name} start')
    with (d/'launcher.log').open('w') as out:
        code=subprocess.run(['bash',str(OLD/'isolated.sh'),str(d)],cwd=ROOT,stdout=out,stderr=subprocess.STDOUT).returncode
    data=read(d/'automated_result.json') if (d/'automated_result.json').exists() else {}
    cl=readlog(d/'controller.log');px=readlog(d/'px4_console.log')
    metrics=data.get('full_flight_metrics',{})
    issue=None
    if 'controller fault 3' in cl or 'feedback stale' in cl or 'RC feedback lost' in cl:issue='transport or clock error'
    elif 'TIMEOUT!' in px and 'Failsafe activated' in px:issue='sensor timeout'
    elif not metrics:issue=data.get('error','missing flight metrics')
    done=dict(case=key,index=n,folder=d.name,seconds=time.time()-start,exit_code=code,issue=issue,checks=data.get('passed',False),brake=data.get('brake_reason'),metrics=metrics)
    (d/'drag_result.json').write_text(pack(done))
    with (HERE/'attempts.jsonl').open('a') as stream:print(json.dumps(done),file=stream)
    vals=[round(metrics[k],2) for k in ('max_speed_kmh','height_min_delta_m','height_max_delta_m','max_forward_m') if k in metrics]
    log(f"{key} {d.name} valid={issue is None} checks={done['checks']} {done['brake']} {vals} {issue or ''}")
def history():
    return [json.loads(l) for l in readlog(HERE/'attempts.jsonl').splitlines() if l.strip()]
def main():
    freeze()
    assert render('REF')==(SRC/SDF).read_text()
    for round in range(3):
        for key in CASES:
            trials=[i for i in history() if i['case']==key]
            if any(not i['issue'] for i in trials) or len(trials)>round:continue
            execute(key,len(trials)+1)
    log('Queue complete.')
if __name__=='__main__':main()

