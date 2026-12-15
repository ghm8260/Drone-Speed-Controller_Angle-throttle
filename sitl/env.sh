#!/usr/bin/env bash
# Source in each NEW, clean WSL terminal. Do not source tracking/tools/env.sh.
export VELOCITY_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export VELOCITY_PX4="${VELOCITY_PX4:-$HOME/PX4-Autopilot}"
export VELOCITY_TRACKING="${VELOCITY_TRACKING:-$HOME/tracking/project}"
export VELOCITY_AGENT="${VELOCITY_AGENT:-$HOME/tracking_rate/dependencies/build-agent/MicroXRCEAgent}"
export ROS_DOMAIN_ID=86 ROS_LOCALHOST_ONLY=1
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
# Verified on this mirrored-network WSL: discovery worked, larger datagrams did
# not reach peers. Keep local DDS on UDP loopback with small RTPS fragments.
export FASTRTPS_DEFAULT_PROFILES_FILE="$VELOCITY_ROOT/sitl/fastdds_udp.xml"
export GZ_IP=127.0.0.1 GZ_PARTITION=px4_velocity_t022
source /opt/ros/humble/setup.bash
if [[ -f "$VELOCITY_ROOT/sitl/install/local_setup.bash" ]]; then
  source "$VELOCITY_ROOT/sitl/install/local_setup.bash"
fi
if [[ -f "$VELOCITY_ROOT/verification/aero_support25/install/local_setup.bash" ]]; then
  source "$VELOCITY_ROOT/verification/aero_support25/install/local_setup.bash"
fi
export ROS_LOG_DIR="$VELOCITY_ROOT/sitl/ros_logs"
cd "$VELOCITY_ROOT"
