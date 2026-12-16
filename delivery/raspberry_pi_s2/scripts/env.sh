#!/usr/bin/env bash
# Source in a clean Bash terminal. No node or Agent is started.
export VELOCITY_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd -P)"
# ROS Humble setup scripts expand optional variables without defaults.
_s2_source_ros() {
    local -
    set +u
    source /opt/ros/humble/setup.bash || return 1
    if [[ -f "$VELOCITY_ROOT/install/local_setup.bash" ]]; then
        source "$VELOCITY_ROOT/install/local_setup.bash" || return 1
    fi
}
_s2_source_ros || return 1
unset -f _s2_source_ros
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-86}"
export ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_LOG_DIR="$VELOCITY_ROOT/logs/ros"
export LD_LIBRARY_PATH="$VELOCITY_ROOT/deps/agent/install/lib:${LD_LIBRARY_PATH:-}"
