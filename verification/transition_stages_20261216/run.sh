#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")"
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1
for stage in 1 2 3; do
  TRIAL_STAGE=$stage python3 -B -c 'from launch import freeze;freeze()'
done
for stage in 1 2 3; do
  TRIAL_STAGE=$stage python3 -Bu launch.py
done

