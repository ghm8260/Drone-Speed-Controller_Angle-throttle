#!/usr/bin/env bash
set -eo pipefail
root="$(cd "$(dirname "$0")/../.." && pwd)"
cd "$root"
export PYTHONDONTWRITEBYTECODE=1
source sitl/env.sh
export PYTHONPATH="$(python3 -m site --user-site):$PYTHONPATH"
here="$root/verification/amax_closed_loop_20261215"
if [[ "$1" == amax_lut ]]; then
  run="$(python3 "$root/verification/amax_lut_20261215/prepare_lut.py")"
else
  run="$(python3 "$here/prepare_case.py" "$1" | tail -1)"
fi
test -f "$run/ISOLATED_SOFTWARE_TEST"
echo "$run"
export RUN_DIR="$run" ROS_DOMAIN_ID=91 ROS_LOCALHOST_ONLY=1 SCHEDULER_REDISTRIBUTION=off
export HOME="$run/home" GZ_HOMEDIR="$run/home" ROS_LOG_DIR="$run/ros_logs" XDG_RUNTIME_DIR="$run/runtime" TMPDIR="$run/tmp" FASTRTPS_DEFAULT_PROFILES_FILE="$run/fastdds_udp.xml"
export XDG_CONFIG_HOME="$HOME/.config" XDG_CACHE_HOME="$HOME/.cache"
unset DISPLAY WAYLAND_DISPLAY
unshare -Urnmpf --kill-child --mount-proc bash -ec '
  mount --bind "$RUN_DIR/tmp" /tmp
  mount --bind "$RUN_DIR/shm" /dev/shm
  ip link set lo up multicast on
  ip route add 224.0.0.0/4 dev lo
  ip -brief addr
  test "$(ls /sys/class/net | wc -l)" -ge 1
  exec python3 -u "$1"
' bash "$here/closed_loop.py" 2>&1 | tee "$run/test.log"
