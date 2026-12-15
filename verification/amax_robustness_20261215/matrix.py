"""Run the 13 predeclared one-factor SITL cases with the same frozen AMAX/LUT fixture."""
import sys, time, json, hashlib, re, shutil, tempfile, subprocess, threading, queue
from pathlib import Path
import numpy as np
import yaml
HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[1]
SRC=ROOT/'sitl/runs/lut_amax2826_hj814_tu'
BASE=json.loads((SRC/'manifest.json').read_text())
SDF='simulation/t022/model.sdf'
CASES={'REF':(1.,1.)}
for flag in ['T','J']:
    for i,k in enumerate([.7,.8,.9,1.,1.1,1.2,1.3],1):
        if k!=1:
            CASES[flag+'0'+str(i)]=(k,1.) if flag=='T' else (1.,k)
PAT=r'<apcPolar>([^<]+)</apcPolar>'
def sha(f):
    return hashlib.sha256(f.read_bytes()).hexdigest()
def original():
    tables=re.findall(PAT,(SRC/SDF).read_text())
    assert len(tables)==4 and len(set(tables))==1
    return np.fromstring(tables[0],sep=' ').reshape(-1,3)
def polar(kt,kj):
    # Both curves share SDF knots. Use the union to keep Cp(J) EXACTLY unchanged.
    j,ct,cp=original().T
    x=np.unique(np.r_[j,j*kj])
    t=kt*np.interp(x/kj,j,ct,right=0.)
    t[x>=j[-1]*kj]=0.
    q=np.interp(x,j,cp)
    grid=np.unique(np.r_[np.linspace(0,2,10001),x])
    assert np.allclose(np.interp(grid,x,t),kt*np.interp(grid/kj,j,ct),rtol=0,atol=1e-12)
    assert np.allclose(np.interp(grid,x,q),np.interp(grid,j,cp),rtol=0,atol=1e-12)
    return np.column_stack([x,t,q])
def render(kt,kj):
    raw=(SRC/SDF).read_text()
    if kt==kj==1: return raw
    curve=polar(kt,kj)
    polar_text=' '.join(format(v,'.17g') for v in curve.ravel())
    new,n=re.subn(PAT,'<apcPolar>'+polar_text+'</apcPolar>',raw)
    assert n==4
    return new
def check_base():
    m=BASE
    assert m['test_plant']=='amax2826' and m['thrust_predictor']=='AMAX_2D_LUT'
    assert m['automated_validation']['software_only'] and m['automated_validation']['default_mavlink_disabled']
    assert m['automated_validation']['takeoff_m']==50
    assert sha(Path(m['px4_binary']))==m['px4_binary_sha256']
    assert all(sha(SRC/k)==v for k,v in m['files'].items())
    assert sha(ROOT/'sitl/generated/amax_lut_build/controller')==m['files']['controller']
    assert yaml.safe_load((ROOT/'config/controller.yaml').read_text())==yaml.safe_load((SRC/'controller.yaml').read_text())
    for name in ['aero_thrust_altitude_controller.hpp','propulsion_lut.hpp']:
        assert sha(ROOT/'verification/aero_support25/controller'/name)==m['files'][name]
    for kt,kj in CASES.values():polar(kt,kj)
def prepare(case):
    kt,kj=CASES[case]
    run=Path(tempfile.mkdtemp(dir=ROOT/'sitl/runs',prefix='robust_'+case+'_'))
    for name in ('tmp','shm','home','dynamics','ros_logs','runtime'):
        (run/name).mkdir(mode=0o700)
    m=json.loads((SRC/'manifest.json').read_text())
    shutil.copytree(SRC/'etc',run/'etc')
    for k in m['files']:
        if k.startswith('etc/'):continue
        (run/k).parent.mkdir(parents=True,exist_ok=True)
        if k==SDF:(run/k).write_text(render(kt,kj))
        else:shutil.copy2(SRC/k,run/k)
    m['run']=str(run)
    m['files'][SDF]=sha(run/SDF)
    m['robustness']=dict(case=case,KT=kt,KJ=kj,source=str(SRC),ct='KT*Ct0(J/KJ)',cp='unchanged',base_sdf_sha256=BASE['files'][SDF])
    (run/'manifest.json').write_text(json.dumps(m,indent=2))
    (run/'ISOLATED_SOFTWARE_TEST').write_text('Loopback-only AMAX robustness: '+case+'\n')
    return run
def execute(cases,workers):
    check_base()
    assert len(cases)==len(set(cases)) and set(cases)<=set(CASES)
    tasks=queue.Queue()
    for case in cases: tasks.put(case)
    def worker(i):
        time.sleep(3*i)
        while True:
            try: case=tasks.get_nowait()
            except queue.Empty: return
            run=prepare(case)
            print(time.strftime('%T'),case,run.name,'started',flush=True)
            n=24//workers
            start=time.time()
            with (run/'launcher.log').open('w') as log:
                ret=subprocess.run(['taskset','-c',f'{i*n}-{(i+1)*n-1}','bash',str(HERE/'isolated.sh'),str(run)],
                     cwd=ROOT,stdout=log,stderr=subprocess.STDOUT)
            meta=dict(case=case,run=run.name,exit_code=ret.returncode,seconds=time.time()-start,workers=workers)
            (run/'execution.json').write_text(json.dumps(meta,indent=2))
            print(time.strftime('%T'),case,run.name,ret.returncode,flush=True)
    threads=[threading.Thread(target=worker,args=(i,)) for i in range(workers)]
    for t in threads:t.start()
    for t in threads:t.join()
if __name__=='__main__':
    execute(sys.argv[2:] or list(CASES),int(sys.argv[1]))
