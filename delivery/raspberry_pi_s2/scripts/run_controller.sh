#!/usr/bin/env bash
set -eo pipefail
if [[ $# != 1 || ! -f "$1" ]]; then
    echo "Usage: bash scripts/run_controller.sh <reviewed aircraft YAML>" >&2
    exit 2
fi
config="$(realpath "$1")"
root="$(cd "$(dirname "$0")/.." && pwd -P)"
if [[ "$config" -ef "$root/config/controller.yaml" ]]; then
    echo "The reference YAML is a simulation profile. Provide a separately reviewed aircraft profile." >&2
    exit 2
fi
python3 -B "$root/scripts/check_config.py" --config "$config"
source "$root/scripts/env.sh"
bin="$root/install/velocity_offboard/lib/velocity_offboard/controller"
[[ -x "$bin" ]] || { echo "Build this package on the target first." >&2; exit 1; }
exec "$bin" --ros-args --params-file "$config" -p use_sim_time:=false
