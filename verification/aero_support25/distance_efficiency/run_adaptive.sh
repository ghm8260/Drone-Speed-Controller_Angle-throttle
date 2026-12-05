#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
g++ -std=c++17 -O2 -Wall -Wextra -Werror adaptive.cpp -o adaptive
./adaptive > adaptive.csv
python3 validate.py
g++ -std=c++17 -O2 -Wall -Wextra -Werror check_guard.cpp -o check_guard
./check_guard
