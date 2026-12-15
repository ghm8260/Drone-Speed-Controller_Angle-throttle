#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/../.."
source sitl/env.sh
export PYTHONDONTWRITEBYTECODE=1
src="$PWD/verification/aero_support25"
build="$PWD/sitl/generated/amax_lut_build"
mkdir -p "$build/tmp"
export TMPDIR="$build/tmp" XDG_CACHE_HOME="$build/tmp"
python3 verification/amax_lut_20261215/generate_lut.py --check
cmake -S "$src/ros2/velocity_offboard" -B "$build" \
  -DCMAKE_BUILD_TYPE=RelWithDebInfo -DCMAKE_CXX_FLAGS=-DT022_AMAX_THRUST_LUT \
  -Dpx4_msgs_DIR="$src/install/px4_msgs/share/px4_msgs/cmake" \
  -DCMAKE_INSTALL_PREFIX="$build/install" > "$build/configure.log"
cmake --build "$build" --target controller -j2
grep -q 'propulsion_lut.hpp' "$build/CMakeFiles/controller.dir/src/node.cpp.o.d"
sha256sum "$build/controller" "$src/controller/"{aero_thrust_altitude_controller,propulsion_lut}.hpp > "$build/lut.sha256"
g++ -DT022_AMAX_THRUST_LUT -std=c++17 -Wall -Wextra -Werror -O2 \
  verification/amax_lut_20261215/check_lut.cpp -o "$build/check_lut"
"$build/check_lut"
