#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
g++ -std=c++17 -O2 -Wall -Wextra -Werror force_scan.cpp -o force_scan
./force_scan > force_scan.csv
python3 analyze.py
