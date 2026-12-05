#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
g++ -std=c++17 -O2 -Wall -Wextra -Werror compare.cpp -o compare
./compare > comparison.csv
python3 - <<'PY'
import csv,collections
g=collections.defaultdict(list)
for r in csv.DictReader(open('comparison.csv')):g[r['budget']].append(r)
for k,rows in g.items():
 nominal=[r for r in rows if r['drag']=='1' and r['support']=='0.25']
 print(k,'pass',sum(r['pass']=='1' for r in rows),'/',len(rows),'worst_m',max(float(r['total_m']) for r in rows),
       'nominal',[(r['lag'],r['max_kmh'],r['total_m'],r['recovery_s']) for r in nominal])
PY
