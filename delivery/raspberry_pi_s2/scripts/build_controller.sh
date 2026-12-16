#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
root="$(pwd -P)"
source /opt/ros/humble/setup.bash
python3 -B scripts/check_config.py
python3 -B scripts/check_interfaces.py
export CMAKE_BUILD_PARALLEL_LEVEL="${CMAKE_BUILD_PARALLEL_LEVEL:-2}"
export px4_msgs_DIR="$root/install/px4_msgs/share/px4_msgs/cmake"
colcon --log-base "$root/build/colcon_log" build \
    --base-paths "$root/interfaces/px4_msgs" "$root/ros2/velocity_offboard" \
    --build-base "$root/build/ros" --install-base "$root/install" \
    --executor sequential --cmake-args -DCMAKE_BUILD_TYPE=Release
if ! grep -E '^px4_msgs_DIR:[^=]+=' "$root/build/ros/velocity_offboard/CMakeCache.txt" | cut -d= -f2- | grep -Fqx "$px4_msgs_DIR"; then
    echo "The build did not resolve the bundled px4_msgs. Use a clean workspace." >&2
    exit 1
fi
test -x "$root/install/velocity_offboard/lib/velocity_offboard/controller"
echo "Build complete ($(uname -m)). No node started."
