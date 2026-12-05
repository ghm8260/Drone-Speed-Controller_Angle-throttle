#!/usr/bin/env bash
set -euo pipefail
test_dir=$(cd -- "$(dirname -- "$0")" && pwd)
mkdir -p "$test_dir/thrust50_results"
g++ -std=c++17 -O2 -Wall -Wextra -Werror -pedantic "$test_dir/sweep_thrust50.cpp" -o "$test_dir/thrust50_results/sweep"
cd "$test_dir/thrust50_results"
./sweep | tee results.csv
python3 - <<'PY'
import csv
rows=list(csv.DictReader(open("results.csv")))
selected=[x for x in rows if x["tilt_limit"]=="75"]
assert len(selected)==6 and all(x["pass"]=="1" for x in selected), "50% / 75 degree verification failed"
assert all(x["pass"]=="0" for x in rows if x["tilt_limit"]=="70"), "Negative control changed; review 70 degree behavior"
print("50% MODEL TESTS PASSED (6); 70 degree negative controls reproduced (6)")
PY
