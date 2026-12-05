#!/usr/bin/env bash
set -euo pipefail
px4_root=${1:-/home/ghm8260/PX4-Autopilot}
shim_root=${2:-/mnt/c/Users/ninano-131/Documents/PX4/multicopter/px4_code_compare/shim}
probe_dir=$(cd -- "$(dirname -- "$0")" && pwd)
git -C "$px4_root" rev-parse HEAD > "$probe_dir/px4_commit.txt"
g++ -std=c++17 -O2 -fno-fast-math -Wno-psabi -D__EXPORT= \
  -I"$shim_root" -I"$px4_root/src/lib" -I"$px4_root/src/lib/matrix" \
  -I"$px4_root/src/include" -I"$px4_root/src" \
  -I"$px4_root/build/px4_sitl_default" -I"$px4_root/platforms/common" \
  -I"$px4_root/src/modules/mc_pos_control/PositionControl" \
  "$probe_dir/position_control_probe.cpp" \
  "$px4_root/src/modules/mc_pos_control/PositionControl/PositionControl.cpp" \
  "$px4_root/src/modules/mc_pos_control/PositionControl/ControlMath.cpp" \
  -o "$probe_dir/position_control_probe"
"$probe_dir/position_control_probe" | tee "$probe_dir/position_control_probe.csv"
