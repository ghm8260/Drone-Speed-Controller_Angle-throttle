#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
g++ -std=c++17 -O2 -Wall -Wextra -Werror compare_strict.cpp -o compare_strict
./compare_strict > strict_results.csv
cat strict_results.csv
