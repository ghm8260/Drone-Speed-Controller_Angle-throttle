#!/usr/bin/env bash
set -eo pipefail
source "$(dirname "$0")/env.sh"
python3 "$VELOCITY_ROOT/sitl/prepare.py" interfaces
cmake -S "$VELOCITY_ROOT/sitl/vendor/plugins" -B "$VELOCITY_ROOT/sitl/plugin_build" -DCMAKE_BUILD_TYPE=Release
cmake --build "$VELOCITY_ROOT/sitl/plugin_build" -j2
colcon --log-base "$VELOCITY_ROOT/sitl/colcon_log" build \
  --base-paths "$VELOCITY_ROOT/ros2" "$VELOCITY_ROOT/sitl/generated/px4_msgs" \
  --build-base "$VELOCITY_ROOT/sitl/ros_build" --install-base "$VELOCITY_ROOT/sitl/install" \
  --parallel-workers 2 --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo
