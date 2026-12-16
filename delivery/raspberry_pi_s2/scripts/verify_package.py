"""Offline integrity check. Does not start ROS or contact a vehicle."""
import hashlib
import json
from pathlib import Path

root = Path(__file__).resolve().parents[1]
version = json.loads((root / 'VERSION.json').read_text())
for name, expected in version['sha256'].items():
    path = root / name
    if path.resolve() != path or not path.is_relative_to(root) or not path.is_file():
        raise SystemExit(f'Missing or non-local file: {name}')
    if hashlib.sha256(path.read_bytes()).hexdigest() != expected:
        raise SystemExit(f'Changed file: {name}')
print(f"Verified {len(version['sha256'])} files for S2 source {version['source_commit']}.")
