#!/usr/bin/env bash
set -eo pipefail
source "$(dirname "$0")/env.sh"
action="${1:-help}"
if [[ "$action" == agent ]]; then
  exec "$VELOCITY_AGENT" udp4 -p 8888
fi
run="$(cat "$VELOCITY_ROOT/sitl/latest_run.txt")"
test -f "$run/manifest.json"
python3 "$VELOCITY_ROOT/sitl/prepare.py" verify
echo "Run: $run"
export GZ_SIM_RESOURCE_PATH="$run/simulation"
export SDF_PATH="$run/simulation"
export GZ_SIM_SYSTEM_PLUGIN_PATH="$run/plugins"
export T022_DYNAMICS_LOG_DIR="$run/dynamics"
case "$action" in
  gazebo)
    if compgen -G "$run/dynamics/*.csv" >/dev/null; then echo 'Prepare a new run before restarting Gazebo.'; exit 1; fi
    gz sim -r --render-engine-gui ogre "$run/simulation/world.sdf" 2>&1 | tee "$run/gazebo.log"
    ;;
  px4)
    if pgrep -x px4 >/dev/null; then echo 'PX4 already running; stop it first.'; exit 1; fi
    for key in ${!PX4_@}; do unset "$key"; done
    export PX4_GZ_STANDALONE=1 PX4_GZ_WORLD=default PX4_GZ_MODEL_NAME=T022_0
    export PX4_SYS_AUTOSTART=4071 PX4_SIMULATOR=gz PX4_SIM_MODEL=gz_velocity_t022
    cd "$run"
    "$VELOCITY_PX4/build/px4_sitl_default/bin/px4" -w "$run" -s etc/init.d-posix/rcS "$run/etc" 2>&1 | tee "$run/px4_console.log"
    ;;
  controller)
    "$run/controller" --ros-args --params-file "$run/controller.yaml" 2>&1 | tee -a "$run/controller.log"
    ;;
  *) echo 'Usage: bash sitl/run.sh {gazebo|px4|agent|controller}'; exit 2 ;;
esac
