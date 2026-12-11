#!/usr/bin/env bash
set -euo pipefail
if [[ "${1:-}" == "--help" || "${1:-}" == "-h" ]]; then
    cat <<'HELP'
Usage: bash scripts/run_sdk_sim.sh [upstream simulator options]
Start the pinned Isaac Sim + SDK container and initialize its ready pose.
Environment: RBY1_PYTHON, CONTAINER_NAME, ISAAC_HOST_DIR, RBY1_APPLY_READY_POSE, RBY1_PHYSICS_DEVICE (default: cpu), RBY1_VISUAL_GRIPPERS (default: 1), RBY1_PHYSICAL_GRIPPERS (default: 0).
Use scripts/run_stage1_ros.sh or scripts/run_stage1.sh in a separate terminal.
HELP
    exit 0
fi
source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/env.sh"
RBY1_WORK_DIR="${RBY1_DIR}"
# The single robot contact scene is verified on CPU PhysX; callers may override.
export RBY1_PHYSICS_DEVICE="${RBY1_PHYSICS_DEVICE:-cpu}"
export ISAAC_HOST_DIR="${ISAAC_HOST_DIR:-${RBY1_WORK_DIR}/runtime/isaac6.1}"
export CONTAINER_NAME="${CONTAINER_NAME:-rby1-research-isaac61}"
RBY1_PYTHON="${RBY1_PYTHON:-${RBY1_WORK_DIR}/.venv_ros/bin/python}"
if [[ ! -x "${RBY1_PYTHON}" ]]; then
    echo '[RBY1] Run scripts/setup_ros_python.sh first or set RBY1_PYTHON.' >&2
    exit 1
fi
bash "${RBY1_WORK_DIR}/scripts/setup_simulator.sh"
if [[ "${RBY1_VISUAL_GRIPPERS:-1}" == "1" ]]; then
    bash "${RBY1_WORK_DIR}/scripts/setup_gripper_model.sh"
else
    rm -rf -- "${RBY1_WORK_DIR}/vendor/rby1-sim-isaac/assets/research_tools"
fi
RBY1_RENDER_ARGS=()
RBY1_MOTION_SETTINGS="${RBY1_WORK_DIR}/ros2_ws/src/rby1_mobile_manipulation/config/remote_motion_profile.json"
if [[ -f "${RBY1_MOTION_SETTINGS}" ]]; then
    mapfile -t RBY1_RUNTIME_VALUES < <("${RBY1_PYTHON}" -c 'import json,sys; d=json.load(open(sys.argv[1])); print(d.get("render_hz",30)); print(d.get("force_computation_hz",500))' "${RBY1_MOTION_SETTINGS}")
    RBY1_RENDER_ARGS=(--render-hz "${RBY1_RUNTIME_VALUES[0]}")
    export RBY1_GRIP_FORCE_HZ="${RBY1_GRIP_FORCE_HZ:-${RBY1_RUNTIME_VALUES[1]}}"
fi
bash "${RBY1_WORK_DIR}/vendor/rby1-sim-isaac/docker/run_sdk.sh" \
    --image 0.10.7-a_v1.2-isaac6.1.0-r1 "${RBY1_RENDER_ARGS[@]}" "$@" &
RBY1_SIM_PID=$!
cleanup() {
    kill -TERM "${RBY1_SIM_PID}" 2>/dev/null || true
}
trap cleanup EXIT INT TERM
if [[ "${RBY1_APPLY_READY_POSE:-1}" == "1" ]]; then
    if ! "${RBY1_PYTHON}" -m tools.ready_pose --wait 360; then
        echo '[RBY1] Default pose initialization failed; inspect simulator output.' >&2
        exit 1
    fi
    echo '[RBY1] Simulator ready. Start io in another terminal.'
fi
wait "${RBY1_SIM_PID}"
