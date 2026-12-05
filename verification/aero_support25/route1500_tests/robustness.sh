#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
g++ -std=c++17 -O2 -Wall -Wextra -Werror robustness.cpp -o robustness
./robustness > robustness.csv
cat robustness.csv
