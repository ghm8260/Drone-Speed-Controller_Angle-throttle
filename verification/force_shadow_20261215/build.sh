#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/../.."
source sitl/env.sh
src="$PWD/verification/force_shadow_20261215"
build="$PWD/sitl/generated/shadow_build"
mkdir -p "$build/tmp"
export PYTHONDONTWRITEBYTECODE=1 TMPDIR="$build/tmp" XDG_CACHE_HOME="$build/tmp"
cmake -S "$src" -B "$build" -DCMAKE_BUILD_TYPE=Release \
 -Dpx4_msgs_DIR="$PWD/verification/aero_support25/install/px4_msgs/share/px4_msgs/cmake" \
 -DCMAKE_INSTALL_PREFIX="$build/install" > "$build/configure.log"
cmake --build "$build" -j2
sha256sum "$build"/{shadow,replay} "$src"/{shadow.cpp,replay.cpp} "$PWD/verification/aero_support25/controller/adaptive_force_estimator.hpp" > "$build/diagnostic.sha256"
