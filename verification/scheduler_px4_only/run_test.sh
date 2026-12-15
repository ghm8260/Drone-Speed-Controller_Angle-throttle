#!/usr/bin/env bash
set -eo pipefail
source "$(dirname "$0")/../../sitl/env.sh"
export ROS_DOMAIN_ID=91
export SCHEDULER_REDISTRIBUTION="${1:-off}"
export VELOCITY_TEST_TAKEOFF_M=50
python3 -u "$VELOCITY_ROOT/verification/scheduler_px4_only/sitl_test.py"
