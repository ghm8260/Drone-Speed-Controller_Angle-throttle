#!/usr/bin/env bash
set -euo pipefail
experiment="$(cd "$(dirname "$0")" && pwd)"
g++ -std=c++17 -O2 -Wall -Wextra -Werror "$experiment/sweep_cap85.cpp" -o "$experiment/sweep_cap85"
g++ -std=c++17 -O2 -Wall -Wextra -Werror "$experiment/check_cap85.cpp" -o "$experiment/check_cap85"
"$experiment/check_cap85"
mkdir -p "$experiment/cap85_traces"
(cd "$experiment/cap85_traces" && ../sweep_cap85 > ../cap85_results.csv)
python3 - "$experiment/cap85_results.csv" <<'PY'
import csv,sys
rows=list(csv.DictReader(open(sys.argv[1])))
assert len(rows)==10
assert all(r['control_pass']=='1' for r in rows),rows
print('PASS: 10/10 offline control cases; actual PX4 Hold acknowledgement is not simulated.')
print('Speed range km/h:',min(float(r['active_max_kmh']) for r in rows),max(float(r['active_max_kmh']) for r in rows))
PY
