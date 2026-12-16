#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")/../.."
source sitl/env.sh
export PYTHONDONTWRITEBYTECODE=1
B="$PWD/sitl/generated/compare15s2"
VD="$PWD/verification/v261215_vs_s2_20261216"
mkdir -p "$B/tmp"
export TMPDIR="$B/tmp" XDG_CACHE_HOME="$B/tmp"
for key in v261215 S2; do
    ref=71ee410ff7a1a54d8861ad31e92d93f211da2560
    if [[ $key == S2 ]]; then ref=f3ec3e2a96255f23be539718d49f4c2e920cdb06; fi
    dest="$B/$key"
    mkdir -p "$dest/src"
    git archive "$ref" -- verification/aero_support25/controller verification/aero_support25/ros2/velocity_offboard config | tar -xf - -C "$dest/src"
    echo "$ref" > "$dest/commit"
    cmake -S "$dest/src/verification/aero_support25/ros2/velocity_offboard" -B "$dest/build" -DCMAKE_BUILD_TYPE=RelWithDebInfo -Dpx4_msgs_DIR="$PWD/verification/aero_support25/install/px4_msgs/share/px4_msgs/cmake" -DCMAKE_INSTALL_PREFIX="$dest/install" > "$dest/configure.log"
    cmake --build "$dest/build" --target controller -j2 >"$dest/build.log" 2>&1 &
    jobslist+=($!)
done
for pid in "${jobslist[@]}"; do wait "$pid"; done
sha256sum "$B"/*/build/controller
