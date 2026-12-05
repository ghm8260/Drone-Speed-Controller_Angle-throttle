#!/usr/bin/env bash
set -euo pipefail
test_dir=$(cd -- "$(dirname -- "$0")" && pwd)
mkdir -p "$test_dir/aero_results"
g++ -std=c++17 -O2 -Wall -Wextra -Werror -pedantic "$test_dir/test_aero_controller.cpp" -o "$test_dir/aero_results/test_aero_controller"
cd "$test_dir/aero_results"
./test_aero_controller | tee test_results.txt
