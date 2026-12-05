#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
g++ -std=c++17 -O2 -Wall -Wextra -Werror force_audit.cpp -o force_audit
g++ -std=c++17 -O2 -Wall -Wextra -Werror -DPRODUCTION force_audit.cpp -o force_audit_production
./force_audit > force_audit_diagnostic.csv
./force_audit_production > force_audit_production.csv
cmp force_audit_diagnostic.csv force_audit_production.csv
for task in sensitivity thrust_margin recalibrated_uncertainty; do
  g++ -std=c++17 -O2 -Wall -Wextra -Werror "$task.cpp" -o "$task"
done
./sensitivity > results.csv
./sensitivity trim > trim_300.csv
./thrust_margin > thrust_margin.csv
./recalibrated_uncertainty > recalibrated_uncertainty.csv
python3 summarize.py
