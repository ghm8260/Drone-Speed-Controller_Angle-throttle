#!/usr/bin/env bash
set -euo pipefail
test_dir=$(cd -- "$(dirname -- "$0")" && pwd)
cd "$test_dir/.."
python3 - <<'PY'
import yaml
p=yaml.safe_load(open("ros2/velocity_offboard/config/t022.yaml"))["velocity_offboard"]["ros__parameters"]
expected={"target_collective":.83,"transition_duration_s":20.,"trial_duration_s":40.,
"tilt_max_deg":78.5,"measured_tilt_max_deg":80.,"recovery_timeout_s":70.,"recovery_stop_time_s":3.,
"horizontal_disturbance_tau_s":.7,"horizontal_disturbance_limit_mps2":6.,
"target_height_m":20.,"hover_thrust":.188,"initial_collective":.188,
"recovery_deceleration_mps2":2.,"recovery_velocity_p":.6,
"maximum_height_error_m":3.,"recovery_height_trigger_m":1.5}
for k,v in expected.items(): assert abs(p[k]-v)<1e-9, f"Profile changed: {k}; review scenarios"
PY
mkdir -p "$test_dir/highspeed_results/selected83_final"
g++ -std=c++17 -O2 -Wall -Wextra -Werror -pedantic "$test_dir/sweep_300_stage.cpp" -o "$test_dir/highspeed_results/selected83_final/sweep"
cd "$test_dir/highspeed_results/selected83_final"
./sweep | tee results.csv
python3 - <<'PY'
import csv
rows=list(csv.DictReader(open("results.csv")))
assert len(rows)==15 and all(x["pass"]=="1" for x in rows), "83% model verification failed"
trajectory=list(csv.DictReader(open("noise0_jitter0_yaw0_h204_tilt78_u83_drag100_lag25.csv")))
assert max(float(x["speed"])*3.6 for x in trajectory if float(x["t"])<40)>=300
print("83% MODEL TESTS PASSED (15); nominal active flight reached 300 km/h")
PY
