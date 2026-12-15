"""Assemble a fresh isolated case from the verified nominal SITL fixture."""
import hashlib, json, sys, tempfile, shutil, yaml
from pathlib import Path
root=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(root/'sitl'))
import field_plant as plant
case=sys.argv[1]
assert case in ('amax2826','baseline')
src=root/'sitl/runs/20261206T053204330442Z'
m=json.loads((src/'manifest.json').read_text())
def digest(f):
    return hashlib.sha256(f.read_bytes()).hexdigest()
assert m['model_mismatch']['case']=='nominal'
assert m['automated_validation']['software_only'] and m['automated_validation']['default_mavlink_disabled']
assert digest(Path(m['px4_binary']))==m['px4_binary_sha256']
assert digest(root/'verification/aero_support25/install/velocity_offboard/lib/velocity_offboard/controller') == m['files']['controller']
assert yaml.safe_load((root/'config/controller.yaml').read_text())==yaml.safe_load((src/'controller.yaml').read_text())
assert yaml.safe_load((root/'config/simulation.yaml').read_text())==yaml.safe_load((src/'simulation.yaml').read_text())
assert all(digest(src/k)==v for k,v in m['files'].items())
run=Path(tempfile.mkdtemp(dir=root/'sitl/runs',prefix='isolated_'+case+'_'))
for folder in ('tmp','shm','home','dynamics','ros_logs','runtime'):
    (run/folder).mkdir(mode=0o700)
shutil.copytree(src/'etc',run/'etc')
for k in m['files']:
    if k.startswith('etc/'): continue
    (run/k).parent.mkdir(exist_ok=True,parents=True)
    shutil.copy2(src/k,run/k)
m['run']=str(run)
m['test_fixture']=str(src)
m['test_plant']=case
m.pop('model_mismatch')
if case=='amax2826':
    plant.apply_to_run(run,m)
    assert m['files']['plugins/'+plant.LIBRARY] == json.loads((plant.OUT/'plant.json').read_text())['plugin_sha256']
assert all(digest(run/k)==v for k,v in m['files'].items())
(run/'manifest.json').write_text(json.dumps(m,indent=2))
(run/'ISOLATED_SOFTWARE_TEST').write_text('Network and PID namespace, loopback only, isolated PX4 SITL workspace\n')
print(run)
