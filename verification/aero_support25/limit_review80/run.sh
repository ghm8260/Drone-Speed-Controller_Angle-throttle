#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
g++ -std=c++17 -O2 -Wall -Wextra -Werror compare.cpp -o compare
./compare > results.csv
python3 - <<'PY'
import csv
for r in csv.DictReader(open('results.csv')):
 print(' '.join(k+'='+r[k] for k in ['test','lag_s','control_pass','active_max_kmh','max_h_error','max_vup','max_tilt','first_fixed','handover_s','reason']))
PY
