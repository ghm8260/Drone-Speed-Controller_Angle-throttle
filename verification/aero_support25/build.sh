#!/usr/bin/env bash
set -eo pipefail
source "$(dirname "$0")/../../sitl/env.sh"
experiment="$VELOCITY_ROOT/verification/aero_support25"
cmake -S "$experiment/plugins" -B "$experiment/plugin_build" -DCMAKE_BUILD_TYPE=Release
cmake --build "$experiment/plugin_build" -j2
"$experiment/plugin_build/check_support25"
colcon --log-base "$experiment/colcon_log" build \
 --base-paths "$experiment/ros2" --build-base "$experiment/ros_build" \
 --install-base "$experiment/install" --parallel-workers 2 \
 --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo \
 -Dpx4_msgs_DIR="$experiment/install/px4_msgs/share/px4_msgs/cmake"
python3 "$experiment/verify.py"
g++ -std=c++17 -O2 -Wall -Wextra -Werror "$experiment/check_flight.cpp" -o "$experiment/check_flight"
(cd "$experiment" && ./check_flight > flight_results.csv)
g++ -std=c++17 -O2 -Wall -Wextra -Werror "$experiment/check_envelope.cpp" -o "$experiment/check_envelope"
"$experiment/check_envelope"
g++ -std=c++17 -O2 -Wall -Wextra -Werror "$experiment/check_cap80.cpp" -o "$experiment/check_cap80"
"$experiment/check_cap80"

bash "$experiment/speed_priority_tests/run.sh"
bash "$experiment/speed_priority_tests/check_guards.sh"

bash "$experiment/route1500_tests/robustness.sh"
bash "$experiment/route1500_tests/check_gate.sh"

python3 "$VELOCITY_ROOT/verification/test_yaml_config.py"

bash "$experiment/distance_efficiency/run_adaptive.sh"



bash "$experiment/braking_authority/run.sh"
