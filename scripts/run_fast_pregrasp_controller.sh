#!/usr/bin/env bash
# Opt-in small pre-grasp tracking; fixed base and fixed torso.
set -eo pipefail
export RBY1_STAGE2_FAST_TRACKING=1
exec bash "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/run_stage2_baseline.sh" -p torso_z:=false -p torso_yaw:=false "$@"
