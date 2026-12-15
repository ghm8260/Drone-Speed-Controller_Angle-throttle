#!/bin/bash
set -eu
cd "$(dirname "$0")"
export OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
for s in 2 3; do
 echo "Scoring S$s"
 TRIAL_STAGE="$s" python3 -Bu score.py > "results/S$s/scoring.log"
 tail -1 "results/S$s/scoring.log"
done
python3 -B aggregate.py >results/overview.txt
cat results/overview.txt
python3 -B report.py
python3 -B check.py >results/check.txt
cat results/check.txt

