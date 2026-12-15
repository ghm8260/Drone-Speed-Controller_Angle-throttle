#!/usr/bin/env bash
# Standalone C++ tests. No ROS, process launch or stored run data required.
set -euo pipefail
a="$(cd "$(dirname "$0")" && pwd)"
root="$(cd "$a/../.." && pwd)"
mkdir -p "$root/sitl/generated"
tmp="$(mktemp -d "$root/sitl/generated/check_s2.XXXXXXXX")"
trap 'rm -f -- "$tmp/test"; rmdir -- "$tmp"' EXIT
export TMPDIR="$tmp"
ulimit -c 0
for src in "$a/check_s2.cpp" "$a/check_cap80.cpp" "$a/check_cap85.cpp" \
           "$a/check_envelope.cpp" "$a/speed_priority_tests/guards.cpp" \
           "$a/../amax_lut_20261215/check_lut.cpp" "$a/../force_shadow_20261215/unit.cpp" \
           "$a/../force_feedback_20261216/integration_test.cpp"; do
    "${CXX:-g++}" -std=c++17 -O2 -Wall -Wextra -Werror -pedantic -I"$a/controller" "$src" -o "$tmp/test"
    if [[ "$src" == "$a/check_s2.cpp" ]]; then
        "$tmp/test" > /dev/null
    else
        "$tmp/test"
    fi
done
