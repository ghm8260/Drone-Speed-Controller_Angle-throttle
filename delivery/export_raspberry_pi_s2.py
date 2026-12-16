#!/usr/bin/env python3
"""Sync committed S2 sources into the Raspberry Pi package, or verify/archive them."""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import tarfile

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
OUT = HERE / 'raspberry_pi_s2'
S2 = Path('verification/aero_support25')
ROS = Path('ros2/velocity_offboard')
VERSION = 'VERSION.json'
PROFILE = 'config/controller.yaml'


def git(*args):
    return subprocess.check_output(['git', '-C', str(ROOT), *map(str, args)])


def sha(data):
    return hashlib.sha256(data).hexdigest()


def source_files():
    mapping = {f'controller/{name}.hpp': S2 / f'controller/{name}.hpp' for name in (
        'adaptive_force_estimator', 'aero_forces', 'aero_thrust_altitude_controller',
        'feedback', 'hover_capture', 'propulsion_lut', 'thrust_altitude_controller')}
    mapping.update({str(ROS / f): S2 / ROS / f for f in ('CMakeLists.txt', 'package.xml', 'src/node.cpp')})
    mapping.update({PROFILE: Path(PROFILE), 'tests/check_s2.cpp': S2 / 'check_s2.cpp',
                    'scripts/check_config.py': Path('sitl/controller_config.py')})
    result = {}
    for name, src in mapping.items():
        raw = git('show', f'HEAD:{src}')
        if raw != (ROOT / src).read_bytes():
            raise SystemExit(f'Uncommitted input: {src}. Commit the chosen source revision before export.')
        result[name] = raw
    transforms = {
        str(ROS / 'CMakeLists.txt'): (b'../../../../config/controller.yaml', b'../../config/controller.yaml'),
        'scripts/check_config.py': (b'verification/aero_support25/ros2/', b'ros2/'),
        str(ROS / 'package.xml'): (b'Thrust and altitude attitude Offboard SITL prototype',
                                   b'S2 attitude and thrust Offboard controller source package'),
    }
    for name, (before, after) in transforms.items():
        if result[name].count(before) != 1:
            raise SystemExit(f'Review layout change: {name}')
        result[name] = result[name].replace(before, after)
    result[PROFILE] = (b'# S2 simulation reference only. Keep aircraft settings in a separate *.local.yaml file.\n'
                       + result[PROFILE].split(b'\n', 1)[1])
    revision = git('log', '-1', '--format=%H', 'HEAD', '--', *mapping.values()).decode().strip()
    return result, revision


def target(name):
    path = OUT / name
    if OUT.is_symlink() or path.resolve() != path or not path.is_relative_to(OUT):
        raise SystemExit(f'Unexpected package path: {name}')
    return path


def support_files():
    names = ['.gitignore', 'README.md', 'INSTALL_KO.md', 'RUN_AFTER_REBOOT_KO.md',
             'THIRD_PARTY.txt', 'tests/check_s2.sh', 'interfaces/LICENSE-PX4',
             'interfaces/interface_manifest.json', 'interfaces/dds_topics.reference.yaml',
             'interfaces/px4_msgs/CMakeLists.txt', 'interfaces/px4_msgs/package.xml']
    names += ['scripts/' + n for n in ('build_controller.sh', 'build_agent.sh', 'env.sh',
                                        'run_controller.sh', 'check_interfaces.py', 'verify_package.py')]
    messages = json.loads(target('interfaces/interface_manifest.json').read_text())
    for name, item in messages.items():
        path = f'interfaces/px4_msgs/msg/{name}.msg'
        if sha(target(path).read_bytes()) != item['sha256']:
            raise SystemExit(f'Bundled PX4 message changed: {name}')
        names.append(path)
    return {name: target(name).read_bytes() for name in names}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--check', action='store_true', help='Compare without updating the package')
    parser.add_argument('--archive', action='store_true', help='Verify and create a source-only archive in delivery/staging')
    args = parser.parse_args()
    files, revision = source_files()
    files.update(support_files())
    meta = dict(package='raspberry_pi_s2', controller_stage='S2', source_commit=revision,
                source_directory=str(S2), target='Ubuntu 22.04 ARM64 / ROS 2 Humble',
                px4_reference='f051a9d4e75fb0abf2babc309a977c814f44fb37',
                agent_reference='57d086216d01ec43121845d385894a25987f8a2c',
                hardware_flight_validated=False, config_role='simulation_reference',
                sha256={k: sha(v) for k,v in sorted(files.items())})
    files[VERSION] = (json.dumps(meta, indent=2) + '\n').encode()
    changed = [n for n,v in files.items() if not target(n).is_file() or target(n).read_bytes() != v]
    if changed and (args.check or args.archive):
        raise SystemExit('Package differs: ' + ', '.join(changed))
    if PROFILE in changed and target(PROFILE).exists():
        raise SystemExit('Reference YAML differs. Keep the aircraft profile separate and review the reference manually.')
    for name in changed:
        path = target(name)
        path.parent.mkdir(exist_ok=True,parents=True)
        path.write_bytes(files[name])
        path.chmod(0o644)
    print(f'{len(files)} package files, {len(changed)} updated, controller source {revision}')
    if args.archive:
        staging = HERE / 'staging'
        staging.mkdir(exist_ok=True)
        if staging.resolve() != staging:
            raise SystemExit('Unexpected staging path')
        archive = staging / f'raspberry_pi_s2-{sha(files[VERSION])[:12]}.tar.gz'
        if archive.is_symlink():
            raise SystemExit('Refusing symlink archive')
        with tarfile.open(archive, 'w:gz') as tar:
            for name in sorted(files):
                tar.add(target(name), arcname=f'{OUT.name}/{name}', recursive=False)
        print(archive, sha(archive.read_bytes()))


if __name__ == '__main__':
    main()
