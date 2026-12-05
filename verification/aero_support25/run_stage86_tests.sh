#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
g++ -std=c++17 -O2 -Wall -Wextra -Werror sweep_stage86.cpp -o sweep_stage86
./sweep_stage86 > stage86_results.csv
python3 -c 'import csv; r=list(csv.DictReader(open("stage86_results.csv"))); assert len(r)==16 and all(x["control_pass"]=="1" for x in r); n=[x for x in r if x["target"]=="0.86" and x["drag_scale"]=="1" and x["factor"]=="0.25"]; assert len(n)==2 and all(x["goal_300_pass"]=="1" for x in n); print("16/16 control cases passed; nominal 86% reached 300 km/h. Inspect CSV for expected speed misses under higher drag.")'
