#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
python3 generate_profile.py
g++ -std=c++17 -O2 -Wall -Wextra -Werror check_guards.cpp -o check_guards
./check_guards
g++ -std=c++17 -O2 -Wall -Wextra -Werror production_matrix.cpp -o production_matrix
./production_matrix > production_matrix.csv
python3 - <<'PY'
import csv,json
from pathlib import Path
rows=list(csv.DictReader(Path('production_matrix.csv').open()))
assert len(rows)==24
assert all(r['pass']=='1' and r['reason'] in ['planned_1500','distance_budget'] for r in rows)
assert all(float(r['budget_slack'])>0 for r in rows)
assert all(1500<=float(r['recovery_x'])<1503 for r in rows if r['reason']=='planned_1500')
assert all(float(r['recovery_x'])<1500 for r in rows if r['reason']=='distance_budget')
assert all(r['reason']=='planned_1500' for r in rows if float(r['delay'])==0 and float(r['drag'])==1 and float(r['support'])==.25)
assert all(abs(float(r['final_height_error']))<.3 and abs(float(r['final_vup']))<.2 and float(r['final_speed'])<.5 for r in rows)
summary={'scope':'production core and YAML; force/translation model with prescribed attitude/motor lag; no PX4 allocator or Gazebo flight','passed':24,'cases':rows}
Path('production_results.json').write_text(json.dumps(summary,indent=2))
print('PASS: 24 production-profile cases: planned1500 or protective early braking / boundary2000 / height / no reverse / handover readiness / conservative stopping budget / thrust+attitude slew and tilt caps')
PY
