"""Fixed-base or vertical-rail, isolated Gazebo propulsion test. No PX4, ROS, sensors or FC."""
import argparse
import csv
import json
import math
import os
from pathlib import Path
import subprocess
import tempfile
import time
import threading
import xml.etree.ElementTree as ET

parser = argparse.ArgumentParser()
parser.add_argument('--advisory', type=float, help='Test-only warning threshold in rpm')
parser.add_argument('--rail', action='store_true', help='Measure axial CT(J) on a vertical sliding fixture')
args = parser.parse_args()
rail = args.rail
sitl = Path(__file__).resolve().parents[2]
out = sitl / 'generated/amax2826'
plugins = sitl.parent / 'verification'
work = Path(tempfile.mkdtemp(dir=out, prefix='bench-'))
print(work, flush=True)
for key in ('HOME', 'TMPDIR', 'GZ_HOMEDIR', 'XDG_CACHE_HOME', 'XDG_CONFIG_HOME', 'T022_DYNAMICS_LOG_DIR'):
    os.environ[key] = str(work)
os.environ.update(GZ_IP='127.0.0.1', GZ_PARTITION=work.name,
                  GZ_SIM_SYSTEM_PLUGIN_PATH=str(out / 'build')+os.pathsep+os.pathsep.join(str(plugins / p) for p in
                  ('scheduler_px4_only/build/off', 'aero_support25/plugin_build')))
from gz.transport13 import Node
from gz.msgs10.actuators_pb2 import Actuators

info = json.loads((out / 'plant.json').read_text())
model = ET.parse(out / 'simulation/t022/model.sdf').find('model')
model.set('name', 'propeller_bench')
threshold = args.advisory or info['advisory_rpm']
for item in model.findall('plugin/advisoryRpm'):
    item.text = str(threshold)
for link in model.findall('link'):
    for child in list(link):
        if child.tag in ('visual', 'sensor', 'collision'):
            link.remove(child)
mount = ET.SubElement(model, 'joint', name='mount', type='prismatic' if rail else 'fixed')
ET.SubElement(mount, 'parent').text = 'world'
ET.SubElement(mount, 'child').text = 'base_link'
if rail:
    mount.append(ET.fromstring('<axis><xyz>0 0 1</xyz></axis>'))
root = ET.fromstring('''<sdf version="1.9"><world name="bench">
<physics name="physics" type="ignored"><max_step_size>0.004</max_step_size>
<real_time_factor>1</real_time_factor></physics>
<plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
</world></sdf>''')
root.find('world').append(ET.parse(out / 'simulation/world.sdf').find('world/gravity'))
root.find('world').append(model)
ET.ElementTree(root).write(work / 'bench.sdf', encoding='utf-8')
node = Node()
pub = node.advertise('/propeller_bench/command/motor_speed', Actuators)
ready = threading.Event()
node.subscribe(Actuators, '/propeller_bench/command/motor_speed_scheduled', lambda msg: ready.set())
commands = [.35] if rail else [info['hover_collective'], .30, .35, .38, .85, .20, 0.]
with (work / 'gazebo.log').open('w') as log:
    with subprocess.Popen(['gz','sim','-s','-r','--iterations','2450','bench.sdf'],
                          cwd=work, stdout=log, stderr=subprocess.STDOUT) as sim:
        start = time.monotonic()
        initial = Actuators()
        initial.velocity.extend([0.0]*4)
        while sim.poll() is None and not ready.wait(.02) and time.monotonic()-start < 10:
            pub.publish(initial)
        if not ready.is_set():
            raise RuntimeError('No Gazebo scheduler output')
        for u in commands:
            msg = Actuators()
            msg.velocity.extend([u*info['px4_raw_max']]*4)
            until = time.monotonic()+1.05
            while sim.poll() is None and time.monotonic() < until:
                pub.publish(msg)
                time.sleep(.02)
        if sim.wait(timeout=18):
            raise RuntimeError(work / 'gazebo.log')


def rows(suffix):
    with (work / f'propeller_bench_{suffix}.csv').open() as stream:
        return {int(r['iteration']): r for r in csv.DictReader(stream)}


sched = rows('scheduler')
motors = [rows('motor'+str(i)) for i in range(4)]
results = []
prop = info['profile']['propeller']
curve = prop['j_ct']
cp = prop['cp_at_j_knots']
diameter = prop['diameter_in'] * .0254
rho = info['air_density_kg_m3']
ke = 60 / (math.tau * info['profile']['motor']['kv_rpm_per_v'])
resistance = info['effective_loss_ohm']
for motor in motors:
    for row in motor.values():
        rpm = float(row['shaft_rpm'])
        if bool(int(row['above_advisory'])) != (rpm > threshold):
            raise ValueError('Wrong threshold indication')
        if abs(float(row['excess_rpm'])-max(0, rpm-threshold)) > 1e-6:
            raise ValueError('Wrong excess speed')
if rail:
    for r in motors[0].values():
        v, w = float(r['axial_m_s']), abs(float(r['force_omega_rad_s']))
        if v < 1.0 or w <= 0:
            continue
        j = v * math.tau / (w * diameter)
        ct, power = 0., cp[-1]
        for i, ((x, y), (x2, y2)) in enumerate(zip(curve, curve[1:])):
            if x <= j < x2:
                t = (j-x)/(x2-x)
                ct = y + (y2-y)*t
                power = cp[i] + (cp[i+1]-cp[i])*t
                break
        thrust = rho * ct * (w/math.tau)**2 * diameter**4
        torque = rho * power * (w/math.tau)**2 * diameter**5 / math.tau
        if abs(float(r['thrust_N'])-thrust) > 1e-6 or abs(float(r['load_Nm'])-torque) > 1e-6:
            raise ValueError('Inconsistent axial load')
        results.append(dict(axial_m_s=v, j=j, ct=ct, cp=power))
    if len(results) < 50 or max(r['j'] for r in results) < .2:
        raise ValueError('Insufficient range of advance ratios')
    print('Validated',len(results),'axial samples.',results[0],results[-1])
    commands = []
for u in commands:
    times = [t for t,r in sched.items() if abs(float(r['raw0'])-u*info['px4_raw_max']) < 1e-4]
    if len(times) < 20:
        raise ValueError(f'Insufficient settled data at {u}')
    readings = [m[max(i for i in m if i <= times[-1])] for m in motors]
    thrust = sum(float(r['thrust_N']) for r in readings)
    rpm = max(float(r['shaft_rpm']) for r in readings)
    # Closed-form static equilibrium, independent of the plugin's bisection.
    a = resistance * rho * cp[0] * diameter**5 / (ke*math.tau**3)
    w = (math.sqrt(ke**2 + 4*a*info['nominal_v']*math.sqrt(u))-ke)/(2*a)
    expected = 4*info['motor_constant']*w*w
    if u == info['hover_collective']:
        assert abs(expected - info['mass_kg']*info['gravity_m_s2']) < .001
    print(f'u={u:.6f}  {rpm:.1f} rpm  {thrust:.3f} N  expected {expected:.3f} N')
    if abs(thrust - expected) > .05 or any(abs(float(r['shaft_rpm'])-w*60/math.tau) > 1 for r in readings):
        raise ValueError('Unexpected steady motor response')
    results.append(dict(command=u, rpm=rpm, thrust_n=thrust, expected_n=expected,
                        above_advisory=rpm > threshold))
if not rail:
    assert results[4]['rpm'] > results[3]['rpm']
    if args.advisory is None:
        assert results[4]['above_advisory'] and not results[5]['above_advisory']
        log = (work / 'gazebo.log').read_text()
        assert log.count('above=1') >= 4 and log.count('above=0') >= 4, log[-900:]
(work / 'results.json').write_text(json.dumps(results, indent=2)+'\n')
