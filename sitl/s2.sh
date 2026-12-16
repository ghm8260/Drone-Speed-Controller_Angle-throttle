#!/usr/bin/env bash
# Local manual SITL for the S2 REF comparison. No launch, arm or takeoff in prepare/check.
set -eo pipefail
cd "$(dirname "$0")/.."
export PYTHONDONTWRITEBYTECODE=1
B="$PWD/sitl/generated/compare15s2"
export VELOCITY_PX4="$B/PX4-Autopilot"
export VELOCITY_AGENT="$B/aginstall/bin/MicroXRCEAgent"
export LD_LIBRARY_PATH="$B/aginstall/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
case "${1:-}" in
  gazebo|px4|rc|controller|status)
    run="$(cat sitl/latest_run.txt)"
    [[ "$run" == "$PWD"/sitl/runs/manual_s2_* && -f "$run/manual_s2" ]] || {
      echo "Run bash sitl/s2.sh prepare first." >&2; exit 1; }
    exec bash sitl/run.sh "$1" ;;
  agent) exec bash sitl/run.sh agent ;;
  check|prepare) ;;
  *) echo "Usage: bash sitl/s2.sh {check|prepare|agent|gazebo|px4|rc|controller|status}"; exit 2 ;;
esac
source sitl/env.sh
command -v gz ros2
python3 -B - "$1" <<'PY'
from pathlib import Path
import hashlib, json, os, shutil, subprocess, sys, tempfile, yaml, pymavlink
root = Path.cwd()
sitl = root/'sitl'
runs = sitl/'runs'
plan = json.loads((root/'verification/v261215_vs_s2_20261216/results/plan.json').read_text())
ref = runs/'paired16_S2_REF_wkk9ndpk'
manual = runs/'20261206T040055395548Z'
px = Path(os.environ['VELOCITY_PX4'])/'build/px4_sitl_default'
agent = Path(os.environ['VELOCITY_AGENT'])
def require(ok, msg):
    if not ok:
        raise SystemExit(str(msg))
def check(path, digest):
    require(path.is_file() and hashlib.sha256(path.read_bytes()).hexdigest() == digest,
            f'Missing or different from verified inputs: {path}')
def runtime(path):
    require(os.access(path, os.X_OK), path)
    output = subprocess.check_output(['ldd',str(path)],text=True)
    require('not found' not in output, output)
if sys.argv[1] == 'prepare':
    names = subprocess.check_output(['ps','-eo','comm='],text=True).splitlines()
    require(not any(p in ('px4','controller') or p.startswith(('gz sim','gz-sim-server')) for p in names),
            'Stop the previous SITL before preparing a new run.')
for path,key in [(px/'bin/px4','px4'),(agent,'agent')]:
    check(path, plan[key])
    runtime(path)
m = json.loads((ref/'manifest.json').read_text())
s2 = root/'verification/aero_support25'
for name,digest in plan['files']['S2'].items():
    check(ref/name,digest)
    if name != 'controller':
        check(s2/('ros2/velocity_offboard/src' if name=='node.cpp' else 'controller')/name,digest)
check(ref/'simulation/t022/model.sdf',plan['sdfs']['REF'])
check(sitl/'fastdds_udp.xml',m['files']['fastdds_udp.xml'])
for name in ('controller.yaml','simulation.yaml'):
    require(yaml.safe_load((root/'config'/name).read_text()) == yaml.safe_load((ref/name).read_text()),
            f'{name} differs from the S2 REF trial. Do not reuse this snapshot.')
# Use the original manual PX4 startup and RC mapping, never the automated test startup.
startup = {'etc/init.d-posix/px4-rc.mavlink':'8c1399fda796a131af0f6006c5de9865c2b6f1486a9b78fb9c08a39ef9a1b6a2',
           'etc/init.d-posix/airframes/4071_gz_velocity_t022':'c38cf23842a621db62ebda93cb8e6c52dffb6b0f5673cbf3faa874f1ade9000b'}
def prepare(dest):
    shutil.copytree(px/'etc',dest/'etc')
    (dest/'dynamics').mkdir()
    files = {n:h for n,h in m['files'].items() if not n.startswith('etc/')}
    files.update(startup)
    for n,h in files.items():
        src = (manual if n in startup else ref)/n
        require((dest/n).resolve().is_relative_to(dest) and src.resolve().is_relative_to(runs), n)
        check(src,h)
        (dest/n).parent.mkdir(parents=True,exist_ok=True)
        shutil.copy2(src,dest/n)
        check(dest/n,h)
    runtime(dest/'controller')
    for lib in (dest/'plugins').glob('*.so'):
        runtime(lib)
    report = {k:m[k] for k in ('parameters','field_plant','mass_kg','hover_collective','motor_constant','thrust_predictor')}
    report.update(run=str(dest), files=files, px4_binary=str(px/'bin/px4'), px4_binary_sha256=plan['px4'],
                  scope='Manual SITL only', test_plant='amax2826', reference=ref.name, manual_startup=manual.name)
    (dest/'manifest.json').write_text(json.dumps(report,indent=2))
    (dest/'manual_s2').write_text('S2 REF manual SITL\n')
if sys.argv[1]=='check':
    with tempfile.TemporaryDirectory(dir=runs,prefix='check_s2_') as tmp:
        prepare(Path(tmp))
        # Validate with the same function run.sh uses, without changing the active pointer.
        sys.path.insert(0,str(sitl))
        import prepare as verifier
        verifier.SITL=Path(tmp)
        (Path(tmp)/'latest_run.txt').write_text(tmp+'\n')
        verifier.verify()
    print('S2 REF manual SITL inputs OK. No launch or change to latest_run.txt.')
else:
    dest=Path(tempfile.mkdtemp(dir=runs,prefix='manual_s2_'))
    prepare(dest)
    marker=dest/'latest_run.tmp'
    marker.write_text(str(dest)+'\n')
    marker.replace(sitl/'latest_run.txt')
    print('Prepared manual S2 REF SITL:',dest)
PY
