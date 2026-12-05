#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
g++ -std=c++17 -O2 -Wall -Wextra -Werror flight.cpp -o flight
./flight > results.csv
python3 validate_results.py
