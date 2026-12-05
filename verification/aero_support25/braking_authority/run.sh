#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
python3 ../braking_transition/generate_profile.py
g++ -std=c++17 -O2 -Wall -Wextra -Werror matrix.cpp -o matrix
./matrix > matrix.csv
g++ -std=c++17 -O2 -Wall -Wextra -Werror check_guards.cpp -o check_guards
./check_guards
python3 summarize.py
