#!/usr/bin/env bash
set -euo pipefail
source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/env.sh"
exec "${RBY1_PYTHON}" -m rby1_mobile_manipulation.cli \
    --config-dir "${RBY1_DIR}/ros2_ws/src/rby1_mobile_manipulation/config" \
    --runtime-dir "${RBY1_RUNTIME_DIR}" "$@"
