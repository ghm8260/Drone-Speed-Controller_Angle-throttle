#!/usr/bin/env bash
set -eo pipefail
source "$(dirname "$0")/../../../sitl/env.sh"
experiment="$VELOCITY_ROOT/verification/aero_support25"
colcon --log-base "$experiment/colcon_log" build --base-paths "$experiment/ros2" --build-base "$experiment/ros_build" --install-base "$experiment/install" --parallel-workers 2 --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo
