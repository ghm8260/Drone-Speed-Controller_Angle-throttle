"""Matched, isolated PX4 SITL trials from unmodified Git trees."""
from pathlib import Path
import csv,hashlib,json,os,re,shutil,subprocess,tempfile,time,yaml
HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[1]
R=HERE/'results'
B=ROOT/'sitl/generated/compare15s2'
PX=B/'PX4-Autopilot'
AGENT=B/'aginstall/bin/MicroXRCEAgent'
BIN=PX/'build/px4_sitl_default/bin/px4'
RUNS=ROOT/'sitl/runs'
V=ROOT/'verification'
ISO=V/'amax_robustness_20261215/isolated.sh'
HARNESS=V/'amax_closed_loop_20261215/closed_loop.py'
refs={'v261215':'71ee410ff7a1a54d8861ad31e92d93f211da2560','S2':'f3ec3e2a96255f23be539718d49f4c2e920cdb06'}
def read(p):return json.loads(p.read_text())
def text(p):return p.read_text(errors='replace') if p.is_file() else ''
def sha(p):
    h=hashlib.sha256()
    with p.open('rb') as stream:
        for chunk in iter(lambda:stream.read(2**20),b''):h.update(chunk)
    return h.hexdigest()
def git(p,*args):return subprocess.check_output(['git','-C',str(p),*args]).decode().strip()
plan=read(V/'drag_holdout_20261215/plan.json')
cases=read(V/'force_feedback_20261216/results/serial_plan.json')['baselines']
order=['REF','X2','X4','X1','X3','LH','HL','LL','HH','B80','B120','R80','R120']
assert set(cases)==set(plan['cases'])==set(order) and len(cases)==13
queue=[(k,v) for i,k in enumerate(order) for v in (list(refs)[::1 if i%2==0 else -1])]
def history():return [json.loads(x) for x in text(R/'runs.jsonl').splitlines()]
def files(v):
    src=B/v/'src/verification/aero_support25'
    return {'controller':B/v/'build/controller','node.cpp':src/'ros2/velocity_offboard/src/node.cpp',**{p.name:p for p in sorted((src/'controller').glob('*.hpp'))}}
def etc_hash(d):
    return hashlib.sha256(json.dumps([(str(p.relative_to(d)),sha(p)) for p in sorted((d/'etc').rglob('*')) if p.is_file()]).encode()).hexdigest()
def freeze():
    versions=read(ROOT/'baselines/sitl-2026-12-05/dependencies/versions.json')
    for path,k in [(PX,'px4_head'),(PX/'Tools/simulation/gz','gz_submodule_head'),(B/'agent','agent_head')]:
        assert git(path,'rev-parse','HEAD')==versions[k]
    data=dict(refs=refs,queue=[list(x) for x in queue],conditions=plan['cases'],fixtures=cases,px4=sha(BIN),agent=sha(AGENT),
              px4_commit=versions['px4_head'],agent_commit=versions['agent_head'],harness=sha(HARNESS),isolator=sha(ISO),launcher=sha(Path(__file__)),build=sha(HERE/'build.sh'),
              files={},sdfs={},rule='Serial alternating order. Keep first complete trial including failed performance checks. Log all attempts. Retry startup, transport and timing interruptions only.')
    for v in refs:
        src=B/v/'src'
        assert (B/v/'commit').read_text().strip()==refs[v]
        for p in src.rglob('*'):
            if p.is_file():
                assert subprocess.check_output(['git','-C',str(ROOT),'show',refs[v]+':'+str(p.relative_to(src))])==(os.readlink(p).encode() if p.is_symlink() else p.read_bytes()),p
        data['files'][v]={name:sha(path) for name,path in files(v).items()}
    a=read(RUNS/cases['REF']/'manifest.json')
    assert a['test_plant']=='amax2826' and a['automated_validation']['takeoff_m']==50
    assert a['automated_validation']['software_only'] and a['automated_validation']['default_mavlink_disabled']
    assert a['files']['dds_topics.yaml']==sha(PX/'src/modules/uxrce_dds_client/dds_topics.yaml')
    data['original_px4']=a['px4_binary_sha256']
    data['etc']=etc_hash(RUNS/cases['REF'])
    for v in refs:
        for name in ['controller.yaml','simulation.yaml']:
            assert yaml.safe_load((B/v/'src/config'/name).read_text())==yaml.safe_load((RUNS/cases['REF']/name).read_text())
    for k,code in cases.items():
        d=RUNS/code;m=read(d/'manifest.json')
        assert d.parent==RUNS and d.resolve()==d
        assert m['drag_validation']['case']==k and m['drag_validation']['factors']==plan['cases'][k]
        assert all(m[x]==a[x] for x in a if x not in ['run','files','drag_validation'])
        assert {x for x in a['files'] if a['files'][x]!=m['files'][x]}<= {'simulation/t022/model.sdf'}
        assert m['files']['controller.yaml']==plan['yaml'] and etc_hash(d)==data['etc']
        data['sdfs'][k]=m['files']['simulation/t022/model.sdf']
    data['yaml']=plan['yaml']
    assert len(set(data['sdfs'].values()))==13
    path=R/'plan.json'
    if not path.exists():path.write_text(json.dumps(data,indent=2))
    assert read(path)==data
    return data
def make(k,v,frozen):
    src=RUNS/cases[k]
    m=read(src/'manifest.json')
    d=Path(tempfile.mkdtemp(dir=RUNS,prefix='paired16_'+v+'_'+k+'_'))
    for name in ('tmp','shm','home','dynamics','ros_logs','runtime'):(d/name).mkdir(mode=0o700)
    shutil.copytree(src/'etc',d/'etc')
    for name in list(m['files']):
        if name.endswith('.hpp') or name in ['node.cpp','controller']:
            m['files'].pop(name)
            continue
        if name.startswith('etc/'):continue
        assert (d/name).resolve().is_relative_to(d) and (src/name).resolve().is_relative_to(src)
        (d/name).parent.mkdir(parents=True,exist_ok=True)
        shutil.copy2(src/name,d/name)
    for name,p in files(v).items():
        shutil.copy2(p,d/name)
        m['files'][name]=frozen['files'][v][name]
    for name in ('original_controller_sha256','compared_to','test_fixture'):m.pop(name,None)
    m.update(px4_binary=str(BIN),px4_binary_sha256=frozen['px4'],run=str(d),
             thrust_predictor='AMAX_2D_LUT_adaptive' if v=='S2' else 'original_CT_J',
             paired_trial=dict(variant=v,commit=refs[v],case=k,source=src.name,plan=sha(R/'plan.json')))
    assert sha(AGENT)==frozen['agent'] and sha(ISO)==frozen['isolator'] and sha(HARNESS)==frozen['harness']
    assert etc_hash(d)==frozen['etc'] and sha(d/'simulation/t022/model.sdf')==frozen['sdfs'][k]
    (d/'manifest.json').write_text(json.dumps(m,indent=2))
    (d/'ISOLATED_SOFTWARE_TEST').write_text('Software test only, loopback namespace required.\n')
    return d
def trial(k,v,frozen):
    d=make(k,v,frozen)
    env=dict(os.environ,VELOCITY_PX4=str(PX),VELOCITY_AGENT=str(AGENT),LD_LIBRARY_PATH=str(B/'aginstall/lib')+':'+os.environ.get('LD_LIBRARY_PATH',''))
    print(time.strftime('%T'),d.name,'start',flush=True)
    start=time.monotonic()
    with (d/'launcher.log').open('w') as f:
        ret=subprocess.run(['bash',str(ISO),str(d)],cwd=ROOT,env=env,stdout=f,stderr=subprocess.STDOUT)
    p=d/'automated_result.json'
    r=read(p) if p.exists() else {}
    raw=text(d/'controller.log'); active=raw.partition('RC Offboard entry confirmed')[2]
    metrics=r.get('full_flight_metrics',{})
    issue=''
    if not active:issue='before entry '+str(r.get('error',text(d/'launcher.log')[-220:]))
    elif any(s in active for s in ('controller fault 3','feedback stale:','RC feedback lost')):
        issue='timing/transport '+next((q[-170:] for q in active.splitlines() if any(s in q for s in ('controller fault 3','feedback stale:','RC feedback lost'))),'')
    elif not metrics and 'TIMEOUT!' in text(d/'px4_console.log'):issue='sensor timeout'
    elif not metrics:issue='incomplete '+str(r.get('error','unknown'))
    row=dict(case=k,variant=v,run=d.name,issue=issue,exit=ret.returncode,duration_s=round(time.monotonic()-start,1),passed=r.get('passed',False),checks_failed=[q['name'] for q in r.get('checks',[]) if not q['passed']],reason=r.get('brake_reason'),metrics=metrics)
    with (R/'runs.jsonl').open('a') as f:print(json.dumps(row),file=f)
    print(time.strftime('%T'),v,k,issue or 'complete',row['passed'],row['checks_failed'],row['reason'],[round(metrics.get(x) or 0,3) for x in ('max_speed_kmh','height_min_delta_m','height_max_delta_m','max_forward_m')],flush=True)
    if not p.is_file() or issue.startswith('incomplete') or 'AssertionError' in issue:raise RuntimeError(d)
    return row
if __name__=='__main__':
    frozen=freeze()
    print('Verified 13 fixtures and both revisions',flush=True)
    for k,v in queue:
        for i in range(5):
            done=[x for x in history() if x['case']==k and x['variant']==v]
            if any(not x['issue'] for x in done):break
            if not trial(k,v,frozen)['issue']:break
        else:raise RuntimeError((k,v))
    print('26 paired trials complete',flush=True)
