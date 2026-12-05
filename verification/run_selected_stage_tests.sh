#!/usr/bin/env bash
set -euo pipefail
test_dir=$(cd -- "$(dirname -- "$0")" && pwd)
cd "$test_dir/.."
python3 - <<'PY'
import yaml
p=yaml.safe_load(open("ros2/velocity_offboard/config/t022.yaml"))["velocity_offboard"]["ros__parameters"]
expected={"target_collective":.65,"transition_duration_s":15.,"tilt_max_deg":77.,
"recovery_timeout_s":70.,"recovery_stop_time_s":3.,"target_height_m":20.,
"hover_thrust":.188,"initial_collective":.188,"recovery_deceleration_mps2":2.,
"recovery_velocity_p":.6,"maximum_height_error_m":3.,"recovery_height_trigger_m":1.5}
for k,v in expected.items(): assert abs(p[k]-v)<1e-9, f"Profile changed: {k}; update test scenarios"
PY
mkdir -p "$test_dir/next_stage_results/selected65"
g++ -std=c++17 -O2 -Wall -Wextra -Werror -pedantic "$test_dir/sweep_selected_stage.cpp" -o "$test_dir/next_stage_results/selected65/sweep"
cd "$test_dir/next_stage_results/selected65"
./sweep | tee results.csv
python3 - <<'PY'
import csv
rows=list(csv.DictReader(open("results.csv")))
assert len(rows)==8 and all(x["pass"]=="1" for x in rows), "Selected 65% validation failed"
print("65% MODEL TESTS PASSED (8); slew, altitude, fixed thrust, reverse velocity and handover checked")
PY
