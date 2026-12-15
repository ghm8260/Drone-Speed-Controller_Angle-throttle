#!/usr/bin/env python3
"""Offline preparation only. Never launch PX4, Gazebo, agent or arm a vehicle."""
import argparse
import datetime
import hashlib
import json
import math
import os
from pathlib import Path
import re
import shutil
import subprocess
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
SITL = ROOT / 'sitl'
PX4 = Path(os.environ.get('VELOCITY_PX4', Path.home() / 'PX4-Autopilot'))
TRACKING = Path(os.environ.get('VELOCITY_TRACKING', Path.home() / 'tracking/project'))
NAMES = ['VehicleAttitude', 'VehicleLocalPosition', 'VehicleStatus', 'VehicleLandDetected',
         'VehicleAttitudeSetpoint', 'OffboardControlMode', 'VehicleCommand', 'VehicleCommandAck',
         'ActuatorMotors','ControlAllocatorStatus','VehicleAngularVelocity','InputRc']

def sha(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()

def copy_checked(source, target):
    target.parent.mkdir(parents=True, exist_ok=True)
    if not target.exists() or sha(source) != sha(target):
        shutil.copy2(source, target)

def interfaces():
    # Generate interfaces from THIS firmware, not another workspace's px4_msgs.
    package = SITL / 'generated/px4_msgs'
    files = []
    versions = {}
    for name in NAMES:
        source = PX4 / 'msg/versioned' / (name + '.msg')
        if not source.exists():
            source = PX4 / 'msg' / (name + '.msg')
        text = source.read_text()
        for line in text.splitlines():
            line = line.split('#')[0].strip()
            if line and '=' not in line:
                typ = line.split()[0].split('[')[0]
                if not re.fullmatch(r'(u?int(8|16|32|64)|float(32|64)|bool|string|char|byte)', typ):
                    raise RuntimeError(f'New nested type {typ}: review interface generation')
        copy_checked(source, package / 'msg' / source.name)
        files.append('msg/' + source.name)
        match = re.search(r'MESSAGE_VERSION\s*=\s*(\d+)', text)
        versions[name] = dict(version=int(match[1]) if match else 0, source=str(source), sha256=sha(source))
    (package / 'package.xml').write_text('''<?xml version="1.0"?>
<package format="3"><name>px4_msgs</name><version>0.0.1</version>
<description>Local PX4 source matched SITL interfaces</description>
<maintainer email="local@example.invalid">Local</maintainer><license>BSD-3-Clause</license>
<buildtool_depend>ament_cmake</buildtool_depend><build_depend>rosidl_default_generators</build_depend>
<exec_depend>rosidl_default_runtime</exec_depend><member_of_group>rosidl_interface_packages</member_of_group>
<export><build_type>ament_cmake</build_type></export></package>
''')
    (package / 'CMakeLists.txt').write_text('cmake_minimum_required(VERSION 3.8)\nproject(px4_msgs)\n'
        'find_package(ament_cmake REQUIRED)\nfind_package(rosidl_default_generators REQUIRED)\n'
        'rosidl_generate_interfaces(${PROJECT_NAME}\n' + ''.join(f'  "{f}"\n' for f in files)
        + ')\nament_export_dependencies(rosidl_default_runtime)\nament_package()\n')
    (SITL / 'generated/interface_manifest.json').write_text(json.dumps(versions, indent=2))
    # Separate plugin build; existing tracking cache remains untouched.
    for p in (TRACKING / 'simulation/plugins').iterdir():
        if p.is_file() and p.suffix in ('.cc', '.hh', '.txt', '.json'):
            copy_checked(p, SITL / 'vendor/plugins' / p.name)
    print('Interfaces and tracking plugin sources prepared offline.')

def prepare():
    if subprocess.run(['pgrep', '-x', 'px4'], stdout=subprocess.DEVNULL).returncode == 0:
        raise RuntimeError('Stop the existing PX4 trial before preparing a new one')
    manifest = json.loads((SITL / 'generated/interface_manifest.json').read_text())
    for item in manifest.values():
        assert sha(Path(item['source'])) == item['sha256'], 'PX4 messages changed: rebuild first'
    binary = PX4 / 'build/px4_sitl_default/bin/px4'
    assert binary.is_file(), 'Build PX4 SITL first'
    sim = TRACKING / 'simulation'
    from validate_aero_profile import validate
    validate(sim/'t022/model.sdf',ROOT/'ros2/velocity_offboard/config/t022.yaml')
    model = ET.parse(sim / 't022/model.sdf').getroot().find('model')
    scheduler = model.find("plugin[@name='throttle_scheduler_px4::ThrottleSchedulerPX4']")
    motors = sorted((p for p in model.findall('plugin') if p.find('motorNumber') is not None),
                    key=lambda p: int(p.findtext('motorNumber')))
    assert len(motors) == 4
    assert all(abs(float(p.findtext('motorConstant')) - 0.00001781) < 1e-12 for p in motors)
    assert abs(float(scheduler.findtext('motor_constant')) - 0.00001781) < 1e-12
    assert float(scheduler.findtext('thrust_model_factor')) == 0
    assert float(scheduler.findtext('feedforward_gain')) == 0
    assert float(scheduler.findtext('hover_thrust')) == .188
    for p in (SITL / 'vendor/plugins').iterdir():
        assert sha(p) == sha(sim / 'plugins' / p.name), 'Tracking plugins changed: rebuild first'
    stamp = datetime.datetime.now(datetime.timezone.utc).strftime('%Y%m%dT%H%M%S%fZ')
    run = SITL / 'runs' / stamp
    run.mkdir(parents=True)
    # Snapshot the complete model, meshes, world and loaded binaries for this run.
    shutil.copytree(sim / 't022', run / 'simulation/t022')
    shutil.copy2(sim / 'world.sdf', run / 'simulation/world.sdf')
    (run / 'plugins').mkdir()
    for name in ('AnisotropicDrag', 'ThrottleSchedulerPX4', 'T022MulticopterMotorModel'):
        shutil.copy2(SITL / 'plugin_build' / f'lib{name}.so', run / 'plugins')
    shutil.copytree(PX4 / 'build/px4_sitl_default/etc', run / 'etc', symlinks=False)
    links = list(model.findall('link'))
    masses = [float(link.findtext('inertial/mass')) for link in links]
    positions = [[float(x) for x in link.findtext('pose', '0 0 0 0 0 0').split()[:3]] for link in links]
    offsets = [[float(x) for x in link.findtext('inertial/pose', '0 0 0 0 0 0').split()[:3]] for link in links]
    cg = [sum(m*(p[i]+o[i]) for m,p,o in zip(masses,positions,offsets))/sum(masses) for i in range(3)]
    ct = float(scheduler.findtext('mass')) * float(scheduler.findtext('gravity')) / (4*.188)
    values = dict(SIM_GZ_EN=1, MAV_TYPE=2, CA_AIRFRAME=0, CA_ROTOR_COUNT=4,
        MPC_THR_HOVER=.188, THR_MDL_FAC=0, SENS_GPS0_DELAY=0,
        MIS_TAKEOFF_ALT=20, MPC_TKO_SPEED=1, MPC_LAND_SPEED=.6,
        COM_OF_LOSS_T=.5, COM_OBL_RC_ACT=5, UXRCE_DDS_DOM_ID=86, UXRCE_DDS_PTCFG=2)
    for motor in motors:
        i = int(motor.findtext('motorNumber'))
        link = model.find(f"link[@name='{motor.findtext('linkName')}']")
        p = [float(x) for x in link.findtext('pose').split()[:3]]
        pos = [(p[j]-cg[j])*[1,-1,-1][j] for j in range(3)]
        km = float(motor.findtext('momentConstant')) * (1 if motor.findtext('turningDirection') == 'ccw' else -1)
        for key,v in zip(('PX','PY','PZ'), pos): values[f'CA_ROTOR{i}_{key}'] = v
        for key,v in dict(AX=0,AY=0,AZ=-1,CT=ct,KM=km).items(): values[f'CA_ROTOR{i}_{key}'] = v
        for key,v in dict(FUNC=101+i,DIS=0,MIN=0,MAX=math.ceil(float(scheduler.findtext('max_rot_velocity'))),FAIL=0).items():
            values[f'SIM_GZ_EC_{key}{i+1}'] = v
    metadata = {p['name']:p for p in json.loads((PX4/'build/px4_sitl_default/parameters.json').read_text())['parameters']}
    assert all(k in metadata for k in values), 'PX4 parameter schema changed'
    assert {str(v['value']):v['description'] for v in metadata['COM_OBL_RC_ACT']['values']}['5'] == 'Hold mode', 'Review loss action enum'
    frame = '#!/bin/sh\n. ${R}etc/init.d/rc.mc_defaults\nPX4_SIMULATOR=gz\nPX4_GZ_WORLD=default\n'
    frame += ''.join(f'param set-default {k} {v:.12g}\n' for k,v in values.items())
    (run / 'etc/init.d-posix/airframes/4071_gz_velocity_t022').write_text(frame)
    # Keep copies of the controller and settings alongside the physical model.
    shutil.copy2(ROOT/'controller/thrust_altitude_controller.hpp', run)
    shutil.copy2(ROOT/'controller/aero_thrust_altitude_controller.hpp', run)
    shutil.copy2(ROOT/'ros2/velocity_offboard/src/node.cpp', run)
    shutil.copy2(ROOT/'ros2/velocity_offboard/config/t022.yaml', run/'controller.yaml')
    shutil.copy2(SITL/'install/velocity_offboard/lib/velocity_offboard/controller', run/'controller')
    shutil.copy2(SITL/'fastdds_udp.xml', run/'fastdds_udp.xml')
    (run/'dynamics').mkdir()
    tracked = [p for p in run.rglob('*') if p.is_file() and 'etc' not in p.relative_to(run).parts]
    report = dict(run=str(run), source_model=str(sim/'t022/model.sdf'), motor_constant=.00001781,
        mass_kg=sum(masses), hover_collective=.188, px4_binary=str(binary), px4_binary_sha256=sha(binary),
        parameters=values, files={str(p.relative_to(run)):sha(p) for p in tracked}, scope='offline preparation, no flight')
    (run/'manifest.json').write_text(json.dumps(report, indent=2))
    (SITL/'latest_run.txt').write_text(str(run)+'\n')
    print(json.dumps(dict(run=str(run), motor_constant=.00001781, hover_collective=.188), indent=2))

def verify():
    run=Path((SITL/'latest_run.txt').read_text().strip())
    report=json.loads((run/'manifest.json').read_text())
    assert sha(Path(report['px4_binary'])) == report['px4_binary_sha256'], 'PX4 binary changed: prepare a new run'
    for relative, expected in report['files'].items():
        assert sha(run/relative) == expected, f'Run snapshot changed: {relative}'
    print('Verified run model, plugins and controller snapshot.')

if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('action', choices=['interfaces', 'prepare', 'verify'])
    parser.add_argument('--distance-m', type=float, default=None,
                        help='Optional distance override; default comes from config/controller.yaml (prepare only)')
    parser.add_argument('--config', type=Path, default=None, help='Controller YAML (default: config/controller.yaml; prepare only)')
    parser.add_argument('--scheduler-redistribution', choices=['on','off'], default=None,
                        help='One-run override; default from config/simulation.yaml')
    parser.add_argument('--plant', choices=['baseline', 'amax2826'], default='baseline',
                        help='Gazebo propulsion model for a new run only (default: baseline)')
    args = parser.parse_args()
    if args.plant != 'baseline' and args.action != 'prepare':
        parser.error('--plant amax2826 requires prepare')
    if (args.distance_m is not None or args.config is not None or args.scheduler_redistribution is not None) and args.action != 'prepare':
        parser.error('--distance-m/--config are only valid with prepare')
    if args.action == 'prepare':
        # User-selected default: original T022 with conservative support25 overlay.
        import runpy
        module = runpy.run_path(str(ROOT/'verification/aero_support25/prepare.py'))
        import yaml
        sim_config_path=ROOT/'config/simulation.yaml'
        sim_document=yaml.safe_load(sim_config_path.read_text())
        assert set(sim_document)=={'simulation'} and set(sim_document['simulation'])=={'scheduler_redistribution_enabled'}, 'Invalid simulation YAML schema'
        enabled=sim_document['simulation']['scheduler_redistribution_enabled']
        assert type(enabled) is bool, 'scheduler_redistribution_enabled must be boolean'
        scheduler_mode=args.scheduler_redistribution or ('on' if enabled else 'off')
        allocation_module=runpy.run_path(str(ROOT/'verification/scheduler_px4_only/prepare.py'))
        # Check prerequisites before creating a new run.
        allocation_lib=ROOT/'verification/scheduler_px4_only/build'/scheduler_mode/'libThrottleSchedulerPX4.so'
        assert allocation_lib.is_file(), 'Run python3 verification/scheduler_px4_only/build.py first'
        module['main'](args.distance_m,args.config)
        run=Path((SITL/'latest_run.txt').read_text().strip())
        allocation_module['apply_to_run'](run,scheduler_mode)
        shutil.copy2(sim_config_path,run/'simulation.yaml')
        report=json.loads((run/'manifest.json').read_text())
        report['files']['simulation.yaml']=sha(run/'simulation.yaml')
        report['simulation_config']={'source':str(sim_config_path),'scheduler_cli_override':args.scheduler_redistribution,'effective_redistribution_enabled':scheduler_mode=='on'}
        if args.plant == 'amax2826':
            from field_plant import apply_to_run
            apply_to_run(run, report)
        (run/'manifest.json').write_text(json.dumps(report,indent=2))
        verify()

    else:
        {'interfaces':interfaces, 'verify':verify}[args.action]()
