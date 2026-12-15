#!/usr/bin/env bash
set -eo pipefail
if [[ $# -gt 1 || ( $# -eq 1 && "$1" != --s2 ) ]]; then
  echo "Usage: bash verification/aero_support25/build.sh [--s2]" >&2
  exit 2
fi
source "$(dirname "$0")/../../sitl/env.sh"
experiment="$VELOCITY_ROOT/verification/aero_support25"
cmake -S "$experiment/plugins" -B "$experiment/plugin_build" -DCMAKE_BUILD_TYPE=Release
cmake --build "$experiment/plugin_build" -j2
"$experiment/plugin_build/check_support25"
messages="$experiment/install/px4_msgs/share/px4_msgs/cmake"
if [[ ! -f "$messages/px4_msgsConfig.cmake" ]]; then
  messages="$VELOCITY_ROOT/sitl/install/px4_msgs/share/px4_msgs/cmake"
fi
colcon --log-base "$experiment/colcon_log" build \
 --base-paths "$experiment/ros2" --build-base "$experiment/ros_build" \
 --install-base "$experiment/install" --parallel-workers 2 \
 --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo \
 -Dpx4_msgs_DIR="$messages"
python3 "$experiment/verify.py"
bash "$experiment/check_s2.sh"
if [[ "${1:-}" == --s2 ]]; then exit 0; fi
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
