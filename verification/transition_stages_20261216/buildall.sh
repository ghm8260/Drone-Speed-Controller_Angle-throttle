#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")"
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1
for s in 1 2 3; do
 bash build.sh "$s" >"results/build$s.log" 2>&1 &
 pid[$s]=$!
done
for s in 1 2 3; do wait "${pid[$s]}"; echo built "$s"; done

