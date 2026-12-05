#!/usr/bin/env python3
"""One-time, verified copy to the user-selected native WSL project directory.

Does not delete the Windows source. Deletion follows separate verification.
"""
import hashlib
import json
from pathlib import Path
import shutil

source = Path('/mnt/c/Users/ninano-131/Documents/PX4_velocity')
target = Path('/home/ghm8260/Px4_velocity')
assert source.resolve() == source and source.is_dir() and not source.is_symlink()
assert target.resolve() == target and target.is_dir() and not target.is_symlink()
assert not any(target.iterdir()), 'Destination must be empty; never overwrite existing work'

def digest(path):
    result = hashlib.sha256()
    with path.open('rb') as stream:
        for data in iter(lambda: stream.read(1024 * 1024), b''):
            result.update(data)
    return result.hexdigest()

shutil.copytree(source, target, dirs_exist_ok=True, symlinks=True)
files, links, total = {}, {}, 0
for original in sorted(source.rglob('*')):
    relative = str(original.relative_to(source))
    copied = target / relative
    if original.is_symlink():
        assert copied.is_symlink() and original.readlink() == copied.readlink(), relative
        links[relative] = str(original.readlink())
    elif original.is_file():
        expected = digest(original)
        assert copied.is_file() and digest(copied) == expected, relative
        files[relative] = expected
        total += original.stat().st_size
assert {str(p.relative_to(source)) for p in source.rglob('*')} == {str(p.relative_to(target)) for p in target.rglob('*')}
report = dict(passed=True, source=str(source), target=str(target), file_count=len(files),
              byte_count=total, sha256=files, symlinks=links)
(target / '.migration').mkdir()
(target / '.migration/copy_verification.json').write_text(json.dumps(report, indent=2))
print(json.dumps({k: v for k, v in report.items() if k not in ('sha256', 'symlinks')}, indent=2))
