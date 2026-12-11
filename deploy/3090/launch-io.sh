#!/usr/bin/env bash
set -eo pipefail

rby1_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
rby1_humble_setup="${RBY1_HUMBLE_SETUP:-/opt/ros/humble/setup.bash}"
rby1_build_root="$(realpath -m -- "${RBY1_3090_BUILD_ROOT:-$rby1_root/runtime/deploy_3090}")"
rby1_install_setup="$rby1_build_root/install/setup.bash"
rby1_ledger="$(realpath -m -- "${RBY1_3090_LEDGER_FILE:-$rby1_root/runtime/thor_network/gripper_ledger.json}")"

if [[ ! -r "$rby1_humble_setup" || ! -r "$rby1_install_setup" ]]; then
    printf 'Source environments are missing. Check %s and run deploy/3090/build.sh.\n' "$rby1_humble_setup" >&2
    exit 1
fi

source "$rby1_humble_setup"
source "$rby1_install_setup"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-1}"
export ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-0}"
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"

exec ros2 launch rby1_bringup sim_io.launch.py "ledger_file:=$rby1_ledger" "$@"
