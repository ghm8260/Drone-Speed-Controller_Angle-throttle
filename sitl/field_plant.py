"""Generate the optional AMAX/APC Gazebo plant. No PX4 or controller writes."""
import hashlib
import json
import math
import os
import subprocess
from pathlib import Path
import shutil
import statistics
import tarfile
import xml.etree.ElementTree as ET

SITL = Path(__file__).resolve().parent
PROFILE = SITL / 'plants/amax2826/profile.json'
ARCHIVE = SITL.parent / 'baselines/sitl-2026-12-05/tracking-model.tar.gz'
MODEL = 'simulation/t022/model.sdf'
WORLD = 'simulation/world.sdf'
BASE_SHA = '2ba58ed701bfabcde84528214b5badee26f2319dad8bc43f6a09b266dfe7bc08'


def sha(data):
    return hashlib.sha256(data).hexdigest()


LIBRARY = 'libAmaxLoadedMotor.so'
OUT = SITL / 'generated/amax2826'


def build_plugin():
    build = OUT / 'build'
    build.mkdir(exist_ok=True, parents=True)
    env = dict(os.environ, TMPDIR=str(build), HOME=str(build), XDG_CACHE_HOME=str(build))
    subprocess.run(['cmake', '-S', str(PROFILE.parent), '-B', str(build),
                    '-DCMAKE_BUILD_TYPE=Release'], env=env, check=True, stdout=subprocess.DEVNULL)
    subprocess.run(['cmake', '--build', str(build), '-j2'], env=env, check=True)
    return build / LIBRARY


def render(source, world, raw_max):
    if sha(source) != BASE_SHA:
        raise ValueError('Unexpected T022 SDF. Recheck the scheduler and rotor mapping.')
    profile = json.loads(PROFILE.read_text())
    prop = profile['propeller']
    pack = profile['battery']
    root = ET.fromstring(source)
    model = root.find('model')
    sched = model.find("plugin[@filename='libThrottleSchedulerPX4.so']")
    motors = model.findall("plugin[@filename='libT022MulticopterMotorModel.so']")
    mass = math.fsum(float(link.findtext('inertial/mass')) for link in model.findall('link'))
    if not math.isclose(mass, profile['assumed_total_mass_kg']):
        raise ValueError('Check link masses, CG and inertia before changing total mass.')
    gx, gy, gz = map(float, ET.fromstring(world).findtext('world/gravity').split())
    if gx or gy or gz >= 0 or raw_max <= 0:
        raise ValueError('Expected vertical gravity and a positive input range.')
    rho = float(model.findtext("plugin[@filename='libAnisotropicDrag.so']/air_density"))
    cells = pack['series_packs'] * pack['cells_per_pack']
    volts = round(cells * pack['assumed_nominal_v_per_cell'], 6)
    unloaded = volts * profile['motor']['kv_rpm_per_v']
    prop_limit = prop['rpm_limit_times_diameter_in'] / prop['diameter_in']
    omega = unloaded * math.tau / 60
    diameter = prop['diameter_in'] * 0.0254
    curve = prop['j_ct']
    if (curve[0][0] != 0 or curve[-1][1] != 0 or
            not all(a < b and c > d for (a, c), (b, d) in zip(curve, curve[1:]))):
        raise ValueError('Invalid positive-thrust APC curve')
    ct0 = curve[0][1]
    kt = rho * ct0 * diameter**4 / math.tau**2
    cp = prop['cp_at_j_knots']
    if len(cp) != len(curve) or not all(math.isfinite(c) and c > 0 for c in cp):
        raise ValueError('Invalid power coefficient data')
    km = diameter * cp[0] / (math.tau * ct0)
    weight = mass * -gz
    hover = statistics.mean(profile['hold_collective_before_offboard_2s'].values())
    hover_omega = math.sqrt(weight / (len(motors) * kt))
    if not 0 < hover < 1 or hover_omega >= omega:
        raise ValueError('Infeasible hover reference')
    # Fit a lumped voltage loss to the observed hover command, not a winding resistance.
    ke = 60 / (math.tau * profile['motor']['kv_rpm_per_v'])
    hover_torque = km * weight / len(motors)
    effective_r = (volts * math.sqrt(hover) - ke*hover_omega) * ke / hover_torque
    if not math.isfinite(effective_r) or effective_r <= 0:
        raise ValueError('Hover does not identify a positive load loss with this input model')
    # Unmodified scheduler transports raw_max*sqrt(c). Only the motor plugin solves
    # shaft speed and applies axial CT and CP, after the existing actuator slew limit.
    transport_k = weight / (len(motors) * hover * raw_max**2)
    for name, value in dict(gravity=-gz, max_rot_velocity=raw_max,
                            motor_constant=transport_k, hover_thrust=hover,
                            prop_diameter=diameter).items():
        sched.find(name).text = f'{value:.15g}'
    sched.find('enable_advance_ratio_correction').text = 'false'
    for name in ('zero_thrust_advance_ratio', 'ct_j_table'):
        sched.remove(sched.find(name))
    polar = ' '.join(f'{j} {ct} {c}' for (j, ct), c in zip(curve, cp))
    for motor in motors:
        motor.set('filename', LIBRARY)
        for name, value in dict(maxRotVelocity=omega, motorConstant=kt, momentConstant=km).items():
            motor.find(name).text = f'{value:.15g}'
        for name, value in dict(inputScale=raw_max, busVoltage=volts, airDensity=rho,
                                kvRpmPerVolt=profile['motor']['kv_rpm_per_v'],
                                effectiveLossOhm=effective_r, propDiameter=diameter,
                                advisoryRpm=prop_limit).items():
            ET.SubElement(motor, name).text = f'{value:.15g}'
        ET.SubElement(motor, 'apcPolar').text = polar
    info = dict(profile=profile, source_sdf_sha256=BASE_SHA, cells_series=cells,
                nominal_v=volts, capacity_ah=pack['pack_capacity_ah'],
                nominal_no_load_rpm=unloaded, advisory_rpm=prop_limit,
                mass_kg=mass, gravity_m_s2=-gz, air_density_kg_m3=rho,
                motor_constant=kt, torque_per_thrust_m=km, px4_raw_max=raw_max,
                hover_collective=hover, scheduler_transport_constant=transport_k,
                static_hover_rpm=hover_omega * 60 / math.tau,
                effective_loss_ohm=effective_r, advisory_action='log_only',
                scope='Hover-fitted effective voltage loss, fixed nominal bus, single RPM polar. Unverified outside hover.')
    return ET.tostring(root, encoding='utf-8', xml_declaration=True), info


def apply_to_run(run, report):
    """Overlay only the newly prepared plant, after baseline PX4 setup."""
    params = report['parameters']
    raw_max = params['SIM_GZ_EC_MAX1']
    if params['THR_MDL_FAC'] != 0 or any(
            params[f'SIM_GZ_EC_MIN{i}'] != 0 or params[f'SIM_GZ_EC_MAX{i}'] != raw_max
            for i in range(1, 5)):
        raise ValueError('Incompatible simulation actuator mapping')
    path = run / MODEL
    sdf, info = render(path.read_bytes(), (run / WORLD).read_bytes(), raw_max)
    if report['files'][MODEL] != BASE_SHA or report['experiment']['original_t022_sdf_sha256'] != BASE_SHA:
        raise ValueError('Expected a fresh, verified baseline snapshot')
    lib = build_plugin()
    relative = 'plugins/' + LIBRARY
    shutil.copy2(lib, run / relative)
    report['files'][relative] = sha((run / relative).read_bytes())
    path.write_bytes(sdf)
    report['files'][MODEL] = sha(sdf)
    report['field_plant'] = info
    report['experiment']['controller_model_matches_plant'] = False
    report['motor_constant'] = info['motor_constant']
    report['hover_collective'] = info['hover_collective']
    report['experiment']['propulsion_scheduler'] = 'AMAX 2826 / APC 9x6E plant with original scheduler code'
    allocation = report['scheduler_allocation_test']
    allocation['physical_model_unchanged'] = False
    allocation['retained'] = ['motor time constants', 'scheduler slew limit', 'collective cap']
    print('AMAX plant, APC advisory %.1f rpm (logging only)' % info['advisory_rpm'])


def build_offline():
    """Use only the repository archive, without creating or selecting a SITL run."""
    out = OUT
    lib = build_plugin()
    (out / MODEL).parent.mkdir(exist_ok=True, parents=True)
    with tarfile.open(ARCHIVE) as archive:
        base = archive.extractfile(MODEL).read()
        world = archive.extractfile(WORLD).read()
        raw_max = math.ceil(float(ET.fromstring(base).findtext('model/plugin/max_rot_velocity')))
        sdf, info = render(base, world, raw_max)
        for name in ('model.config', 'Prop_ccw.stl', 'Prop_cw.stl', 'T022-Body.stl'):
            relative = 'simulation/t022/' + name
            with archive.extractfile(relative) as src, (out / relative).open('wb') as dst:
                shutil.copyfileobj(src, dst)
    info['plugin_sha256'] = sha(lib.read_bytes())
    (out / MODEL).write_bytes(sdf)
    (out / WORLD).write_bytes(world)
    (out / 'plant.json').write_text(json.dumps(info, indent=2) + '\n')
    print(out / MODEL)
    print(json.dumps({k: v for k, v in info.items() if k != 'profile'}, indent=2))


if __name__ == '__main__':
    build_offline()
