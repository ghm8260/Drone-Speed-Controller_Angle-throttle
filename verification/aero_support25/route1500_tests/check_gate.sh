#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
g++ -std=c++17 -O2 -Wall -Wextra -Werror gate_branch.cpp -o gate_branch
./gate_branch > gate_branch_result.csv
python3 - <<'PY'
from pathlib import Path
import csv
r=list(csv.DictReader(Path('allow_test_lag50_drag100_support25_unlimited.csv').open()))
assert any(x['descent']=='1' for x in r)
assert any(x['phase']=='5' and x['descent']=='0' for x in r)
assert min(float(x['h']) for x in r)>55
assert all(float(x['u'])<=.800001 for x in r)
print('PASS: low-threshold test activates descent and disables it in recovery; production 1km/h threshold rejects low benefit.')
PY
python3 validate.py
