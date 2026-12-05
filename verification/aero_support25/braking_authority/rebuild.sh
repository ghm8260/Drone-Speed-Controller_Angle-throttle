#!/usr/bin/env bash
set -eo pipefail
source "$(dirname "$0")/../../../sitl/env.sh"
python3 "$VELOCITY_ROOT/verification/aero_support25/braking_authority/apply_dds.py"
cmake -S "$VELOCITY_PX4" -B "$VELOCITY_PX4/build/px4_sitl_default" \
 -DPYTHON_EXECUTABLE=/usr/bin/python3 -DPython3_EXECUTABLE=/usr/bin/python3 \
 '-DDEFCONFIG_PATH=/usr/bin/python3;-m;defconfig' '-DGENCONFIG_PATH=/usr/bin/python3;-m;genconfig' \
 '-DGUICONFIG_PATH=/usr/bin/python3;-m;guiconfig' '-DMENUCONFIG_PATH=/usr/bin/python3;-m;menuconfig' \
 '-DSAVEDEFCONFIG_PATH=/usr/bin/python3;-m;savedefconfig'
cmake --build "$VELOCITY_PX4/build/px4_sitl_default" -j2
python3 "$VELOCITY_ROOT/sitl/prepare.py" interfaces
colcon --log-base "$VELOCITY_ROOT/sitl/colcon_log" build \
 --base-paths "$VELOCITY_ROOT/sitl/generated/px4_msgs" --build-base "$VELOCITY_ROOT/sitl/ros_build" \
 --install-base "$VELOCITY_ROOT/sitl/install" --packages-select px4_msgs --allow-overriding px4_msgs
cmake --build "$VELOCITY_ROOT/verification/aero_support25/plugin_build" -j2
bash "$VELOCITY_ROOT/verification/aero_support25/route1500_tests/rebuild_node.sh"
python3 "$VELOCITY_ROOT/verification/aero_support25/verify.py"
