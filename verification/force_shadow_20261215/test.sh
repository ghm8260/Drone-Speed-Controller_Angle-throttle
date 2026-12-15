#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/../.."
src="$PWD/verification/force_shadow_20261215"
build="$PWD/sitl/generated/shadow_build"
mkdir -p "$build/tmp"
export TMPDIR="$build/tmp"
g++ -std=c++17 -DT022_AMAX_THRUST_LUT -Wall -Wextra -Wpedantic -Werror -O2 \
    -Iverification/aero_support25/controller "$src/unit.cpp" -o "$build/unit"
"$build/unit"
sha256sum -c "$build/diagnostic.sha256"
