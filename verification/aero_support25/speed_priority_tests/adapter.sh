#!/usr/bin/env bash
set -eo pipefail
source "$(dirname "$0")/../../../sitl/env.sh"
export ROS_DOMAIN_ID=87
export VELOCITY_TEST_REPORT=speed_priority_adapter
python3 "$VELOCITY_ROOT/verification/aero_support25/speed_priority_tests/test_adapter.py"
