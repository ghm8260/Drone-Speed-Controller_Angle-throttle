#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")/../.."
source sitl/env.sh
export PYTHONDONTWRITEBYTECODE=1
src="$PWD/verification/aero_support25"
here="$PWD/verification/transition_stages_20261216"
export TRIAL_STAGE="${1:?stage 1..3}"
[[ "$TRIAL_STAGE" =~ ^[123]$ ]]
build="$PWD/sitl/generated/transition16_s$TRIAL_STAGE"
mkdir -p "$build/tmp"
export TMPDIR="$build/tmp" XDG_CACHE_HOME="$build/tmp"
python3 "$here/prepare.py"
cmake -S "$build/src/ros2/velocity_offboard" -B "$build" -DCMAKE_BUILD_TYPE=RelWithDebInfo -DCMAKE_CXX_FLAGS=-DT022_AMAX_THRUST_LUT \
 -Dpx4_msgs_DIR="$src/install/px4_msgs/share/px4_msgs/cmake" -DCMAKE_INSTALL_PREFIX="$build/install" > "$build/configure.log"
cmake --build "$build" --target controller -j2
sha256sum "$build/controller" "$build/src/controller/"*.hpp "$build/src/controller/transition.inc" "$build/src/ros2/velocity_offboard/src/node.cpp" > "$build/hash.txt"

