#!/usr/bin/env bash
set -eo pipefail
source "$(dirname "$0")/../../../sitl/env.sh"
export ROS_DOMAIN_ID=87
export VELOCITY_TEST_REPORT=route1500_adapter
python3 "$VELOCITY_ROOT/verification/aero_support25/route1500_tests/test_adapter.py"
