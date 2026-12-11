#!/usr/bin/env bash
set -euo pipefail
source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/env.sh"
if [[ $# -ne 2 ]]; then
    echo 'Usage: bash scripts/run_short_fast.sh UNIQUE_RUN_NAME COMMANDS_JSON' >&2
    echo 'Requires a fresh baseline simulator scene; no recording is started.' >&2
    exit 2
fi
cd "${RBY1_DIR}"
exec "${RBY1_PYTHON}" -u -m tools.run_short_can_sequence \
    --name "$1" --commands-file "$2" \
    --speed-profile "${RBY1_DIR}/ros2_ws/src/rby1_mobile_manipulation/config/task_speed_profile.json" \
    --remote-profile "${RBY1_DIR}/ros2_ws/src/rby1_mobile_manipulation/config/short_can_remote_profile.json" \
    --freeze-camera-rendering --preview-resolution 1280 720
