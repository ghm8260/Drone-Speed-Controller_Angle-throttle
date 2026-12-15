"""Clone only the verified inputs of the earlier AMAX run. Do not reuse runtime state."""
import hashlib, json, shutil, subprocess, tempfile
from pathlib import Path
import yaml

root = Path(__file__).resolve().parents[2]
src = root/'sitl/runs/isolated_amax2826_uwb5b0xm'
support = root/'verification/aero_support25'
build = root/'sitl/generated/amax_lut_build'
manifest = json.loads((src/'manifest.json').read_text())
def sha(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()

assert manifest['test_plant']=='amax2826'
assert manifest['automated_validation']['software_only']
assert manifest['automated_validation']['default_mavlink_disabled']
assert manifest['automated_validation']['takeoff_m']==50
assert sha(Path(manifest['px4_binary']))==manifest['px4_binary_sha256']
assert all(sha(src/k)==h for k,h in manifest['files'].items())
assert sha(support/'ros2/velocity_offboard/src/node.cpp')==manifest['files']['node.cpp']
for header in ['thrust_altitude_controller.hpp','hover_capture.hpp']:
    assert sha(support/'controller'/header)==manifest['files'][header]
for name in ['controller.yaml','simulation.yaml']:
    assert yaml.safe_load((root/'config'/name).read_text())==yaml.safe_load((src/name).read_text())
subprocess.run(['sha256sum','-c',str(build/'lut.sha256')],check=True,stdout=subprocess.DEVNULL)
assert sha(build/'controller')!=manifest['files']['controller']
run = Path(tempfile.mkdtemp(dir=root/'sitl/runs',prefix='lut_amax2826_'))
for name in ('tmp','shm','home','dynamics','ros_logs','runtime'):
    (run/name).mkdir(mode=0o700)
shutil.copytree(src/'etc',run/'etc')
files = manifest['files']
changes = {'controller':build/'controller',
           'aero_thrust_altitude_controller.hpp':support/'controller/aero_thrust_altitude_controller.hpp',
           'propulsion_lut.hpp':support/'controller/propulsion_lut.hpp'}
for k in sorted(set(files)|set(changes)):
    if k.startswith('etc/'): continue
    (run/k).parent.mkdir(exist_ok=True,parents=True)
    shutil.copy2(changes.get(k,src/k),run/k)
manifest.update(run=str(run),thrust_predictor='AMAX_2D_LUT',compared_to=str(src),
                original_controller_sha256=files['controller'])
for name in changes:
    files[name]=sha(run/name)
assert all(sha(run/k)==h for k,h in files.items())
(run/'manifest.json').write_text(json.dumps(manifest,indent=2))
(run/'ISOLATED_SOFTWARE_TEST').write_text('Local-only AMAX 2D LUT, isolated PID and network namespaces\n')
print(run)
