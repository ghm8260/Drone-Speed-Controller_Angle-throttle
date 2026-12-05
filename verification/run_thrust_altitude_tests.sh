#!/usr/bin/env bash
set -euo pipefail
test_dir=$(cd -- "$(dirname -- "$0")" && pwd)
mkdir -p "$test_dir/thrust_altitude_results"
g++ -std=c++17 -O2 -Wall -Wextra -Werror -pedantic \
  "$test_dir/test_thrust_altitude.cpp" -o "$test_dir/thrust_altitude_results/test_thrust_altitude"
cd "$test_dir/thrust_altitude_results"
./test_thrust_altitude | tee test_results.txt
