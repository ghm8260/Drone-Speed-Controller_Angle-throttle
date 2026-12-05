#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
g++ -std=c++17 -O2 -Wall -Wextra -Werror stress.cpp -o stress
./stress > stress.csv
python3 - <<'PY'
import csv,collections
g=collections.defaultdict(list)
for r in csv.DictReader(open('stress.csv')):g[r['budget']].append(r)
for k,rows in g.items():
 print(k,'passed',sum(r['pass']=='1' for r in rows),'/',len(rows),'worst_m',max(float(r['total_m']) for r in rows))
 for r in rows:
  print(' lag',r['lag'],'delay',r['delay'],'drag',r['drag'],'pass',r['pass'],'distance',r['total_m'],'reason',r['reason'])
PY
