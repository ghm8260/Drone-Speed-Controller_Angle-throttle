#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
g++ -std=c++17 -O2 -Wall -Wextra -Werror sweep_stage88.cpp -o sweep_stage88
./sweep_stage88 > stage88_results.csv
python3 -c 'import csv; r=list(csv.DictReader(open("stage88_results.csv"))); assert len(r)==10 and all(x["control_pass"]=="1" for x in r); print("10/10 altitude/recovery control cases passed; inspect speed misses separately.")'
g++ -std=c++17 -O2 -Wall -Wextra -Werror check_speed_margin.cpp -o check_speed_margin
./check_speed_margin > speed_margin.csv
