"""New isolated flights with the exact controller, configuration and SDF of the pinned comparison cases."""
from pathlib import Path
import subprocess,sys,json,hashlib,csv,time,tempfile,shutil,re
HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[1]
OUT=HERE/'results'
BUILD=ROOT/'sitl/generated/shadow_build'
RUNS=ROOT/'sitl/runs'
DRAG=HERE.parent/'drag_holdout_20261215'
CASES={'OFF':('REF','disabled'),'REF':('REF','shadow'),'B80':('B80','shadow'),'X2':('X2','shadow'),'X3':('X3','shadow')}
SOURCES={r['case']:r['run'] for r in csv.DictReader((DRAG/'flights.csv').open(encoding='utf-8-sig'))}
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def read(p):return json.loads(p.read_text())
def content(p):return p.read_text(errors='replace') if p.exists() else ''
def runs():return [json.loads(l) for l in content(OUT/'attempts.jsonl').splitlines()]
def lock():
    ref=read(DRAG/'plan.json')
    assert sha(ROOT/'sitl/generated/amax_lut_build/controller')==ref['controller']
    for k,h in ref['files'].items():assert sha(ROOT/k)==h
    assert sha(ROOT/'verification/aero_support25/controller/aero_thrust_altitude_controller.hpp')==read(RUNS/SOURCES['REF']/'manifest.json')['files']['aero_thrust_altitude_controller.hpp']
    subprocess.run(['sha256sum','--check',str(BUILD/'diagnostic.sha256')],check=True,stdout=subprocess.DEVNULL)
    return ref
def make(key):
    ref=lock();case,mode=CASES[key]
    src=RUNS/SOURCES[case]
    m=read(src/'manifest.json')
    assert m['automated_validation']['software_only'] and m['automated_validation']['default_mavlink_disabled']
    assert m['files']['controller']==ref['controller'] and m['files']['controller.yaml']==ref['yaml']
    assert all(sha(src/p)==h for p,h in m['files'].items())
    d=Path(tempfile.mkdtemp(dir=RUNS,prefix='shadowcheck_'+key+'_'))
    for name in ('tmp','shm','home','dynamics','ros_logs','runtime'):(d/name).mkdir(mode=0o700)
    shutil.copytree(src/'etc',d/'etc')
    for k in m['files']:
        if k.startswith('etc/'):continue
        (d/k).parent.mkdir(exist_ok=True,parents=True)
        shutil.copy2(src/k,d/k)
    meta=dict(key=key,source=src.name,mode=mode,binary=sha(BUILD/'shadow'),harness=sha(HERE.parent/'amax_closed_loop_20261215/closed_loop.py'))
    if mode=='shadow':
        shutil.copy2(BUILD/'shadow',d/'shadow')
        (d/'SHADOW_SITL_ONLY').write_text('Read-only diagnosis\n')
    m.update(run=str(d),shadow_mode=mode)
    (d/'manifest.json').write_text(json.dumps(m,indent=2))
    (d/'shadow_fixture.json').write_text(json.dumps(meta,indent=2))
    (d/'ISOLATED_SOFTWARE_TEST').write_text('Loopback-only isolated flight\n')
    return d
def trial(key):
    d=make(key)
    print(time.strftime('%T'),key,d.name,'start',flush=True)
    with (d/'launcher.log').open('w') as s:
        code=subprocess.run(['bash',str(HERE/'isolated.sh'),str(d)],cwd=ROOT,stdout=s,stderr=subprocess.STDOUT).returncode
    data=read(d/'automated_result.json') if (d/'automated_result.json').is_file() else {}
    cl=content(d/'controller.log')
    px=content(d/'px4_console.log')
    f=data.get('full_flight_metrics',{})
    issue=''
    if not f:issue=data.get('error','no flight data')
    elif 'controller fault 3' in cl or 'RC feedback lost' in cl:issue='clock or transport failure'
    elif 'TIMEOUT!' in px and 'Failsafe activated' in px:issue='sensor timeout'
    sh=read(d/'shadow_exit.json') if (d/'shadow_exit.json').is_file() else {}
    events=content(d/'shadow_events.csv')
    diag=key=='OFF' or (sh.get('alive_at_shutdown',False) and sh.get('returncode')==0 and ',entry,' in events and ',exit,' in events and bool(content(d/'shadow_samples.csv')))
    row=dict(case=key,run=d.name,issue=issue,harness=code,passed=data.get('passed',False),diagnostic=diag,gaps=events.count(',gap,'),metrics=f)
    with (OUT/'attempts.jsonl').open('a') as s:print(json.dumps(row),file=s)
    print(time.strftime('%T'),key,issue or 'complete',row['passed'],'monitor',diag,events.count(',gap,'),*[round(f.get(k,0),2) for k in ['max_speed_kmh','height_min_delta_m','height_max_delta_m','max_forward_m']],flush=True)
    if not diag and not issue:raise RuntimeError('Check diagnostic startup before next trial')
if __name__=='__main__':
    keys=sys.argv[1:] or ['REF','OFF','B80','X2','X3']
    for x in keys:assert x in CASES
    for i in range(3):
        for k in keys:
            past=[r for r in runs() if r['case']==k]
            if any(not r['issue'] and r['diagnostic'] for r in past) or len(past)>i:continue
            trial(k)

