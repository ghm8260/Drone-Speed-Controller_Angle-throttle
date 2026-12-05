#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
g++ -std=c++17 -O2 -Wall -Wextra -Werror requirements.cpp -o requirements
./requirements | tee requirements.txt
