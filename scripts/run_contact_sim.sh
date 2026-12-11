#!/usr/bin/env bash
set -euo pipefail
RBY1_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export RBY1_PHYSICAL_GRIPPERS=1
export RBY1_VISUAL_GRIPPERS=1
exec bash "${RBY1_DIR}/scripts/run_sdk_sim.sh" "$@"
