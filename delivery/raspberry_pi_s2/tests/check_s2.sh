#!/usr/bin/env bash
# Optional argument: the original controller header directory on the development PC.
set -euo pipefail
root="$(cd "$(dirname "$0")/.." && pwd -P)"
mkdir -p "$root/build"
work="$(mktemp -d "$root/build/s2-check.XXXXXXXX")"
export TMPDIR="$work"
ulimit -c 0
check_one() {
    "${CXX:-g++}" -std=c++17 -O2 -Wall -Wextra -Werror -pedantic -I"$1" \
        "$root/tests/check_s2.cpp" -o "$work/check"
    "$work/check" > "$work/$2"
    test "$(wc -l < "$work/$2")" -eq 3300
}
check_one "$root/controller" package.txt
if [[ $# -eq 1 ]]; then
    check_one "$1" source.txt
    cmp "$work/source.txt" "$work/package.txt"
    echo "All 3300 records match the source build exactly."
fi
echo "Offline test passed. Output: $work/package.txt"
