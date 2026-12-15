#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")/../.."
source sitl/env.sh
export PYTHONDONTWRITEBYTECODE=1
src="$PWD/verification/aero_support25"
here="$PWD/verification/force_feedback_20261216"
build="$PWD/sitl/generated/feedback_20261216"
mkdir -p "$build/tmp"
export TMPDIR="$build/tmp" XDG_CACHE_HOME="$build/tmp"
python3 "$here/prepare.py"
cmake -S "$build/src/ros2/velocity_offboard" -B "$build" -DCMAKE_BUILD_TYPE=RelWithDebInfo -DCMAKE_CXX_FLAGS=-DT022_AMAX_THRUST_LUT \
 -Dpx4_msgs_DIR="$src/install/px4_msgs/share/px4_msgs/cmake" -DCMAKE_INSTALL_PREFIX="$build/install" > "$build/configure.log"
cmake --build "$build" --target controller -j2
sha256sum "$build/controller" "$build/src/controller/"*.hpp "$build/src/ros2/velocity_offboard/src/node.cpp" > "$build/hash.txt"

