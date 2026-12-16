"""Check bundled PX4 message hashes and the node's DDS topics, optionally against FC sources."""
from pathlib import Path
import argparse, hashlib, json, re, yaml

root = Path(__file__).resolve().parents[1]
interfaces = root / 'interfaces'
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('px4', nargs='?', type=Path, help='PX4 source corresponding to the target firmware')
parser.add_argument('--dds', type=Path, help='DDS topic configuration used to build the target firmware')
args = parser.parse_args()
manifest = json.loads((interfaces / 'interface_manifest.json').read_text())
node = (root / 'ros2/velocity_offboard/src/node.cpp').read_text()
# A single type can be both an input and an output.
required = {name: typ for typ, name in re.findall(
    r'create_(?:publisher|subscription)<pm::(\w+)>[^\n]*?"(/fmu/[^"]+)"', node)}
if set(required.values()) != set(manifest) or len(required) != len(re.findall(r'"/fmu/(?:in|out)/',node)):
    raise SystemExit("Unexpected ROS interface set. Review node.cpp and interface_manifest.json.")
for name, item in manifest.items():
    files = [interfaces / 'px4_msgs/msg' / (name+'.msg')]
    if args.px4:
        files.append(args.px4 / item['source'])
    for path in files:
        if not path.is_file() or hashlib.sha256(path.read_bytes()).hexdigest() != item['sha256']:
            raise SystemExit(f'Missing or mismatched definition: {path}')
dds = args.dds or (args.px4 / 'src/modules/uxrce_dds_client/dds_topics.yaml' if args.px4
                   else interfaces / 'dds_topics.reference.yaml')
cfg = yaml.safe_load(dds.read_text())
for name, typ in required.items():
    key = 'publications' if name.startswith('/fmu/out/') else 'subscriptions'
    if not any(entry.get('topic') == name and entry.get('type') == 'px4_msgs::msg::'+typ
               for entry in cfg.get(key, [])):
        raise SystemExit(f'{dds}: missing {key} {name} ({typ})')
print(f'OK: {len(manifest)} message types, {len(required)} DDS topics. Checked {dds}')
print('Source checks only. Live firmware and transport not tested.')
