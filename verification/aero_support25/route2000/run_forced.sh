#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
g++ -std=c++17 -O2 -Wall -Wextra -Werror forced_brake.cpp -o forced_brake
./forced_brake > forced_brake.csv
cat forced_brake.csv
