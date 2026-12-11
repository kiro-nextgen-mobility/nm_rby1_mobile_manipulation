#!/usr/bin/env bash
# Convenience entry point; no robot commands are sent by check or --dry-run.
set -eo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
usage() {
 cat <<'HELP'
Usage: bash scripts/rby1.sh COMMAND [arguments]
  sim                 3090 Ti: start physical-gripper simulator (existing scene)
  io                  3090 Ti: start cameras and command gateway
  thor                Thor: start integrated system with motion enabled
  task "instruction"  Thor: submit a natural-language task
  check io|thor       Check environment/imports only; no motion or launch
  --dry-run COMMAND   Print the planned command without sourcing or launching
Keep sim, io and thor in separate terminals. Ctrl+C stops that terminal's process.
Optional settings: scripts/rby1.local.env (shell assignments, local paths only).
Do not start a second SDK controller. Preserve the existing gateway ledger.
HELP
}
fail() { echo "[RBY1] $*" >&2; exit 1; }
DRY=0
if [[ "${1:-}" == --dry-run ]]; then DRY=1; shift; fi
CMD="${1:-help}"; shift || true
case "$CMD" in help|-h|--help) usage; exit 0;; esac
if [[ -f scripts/rby1.local.env ]]; then source scripts/rby1.local.env; fi
# Hold across exec so repeated terminal launches cannot create duplicate servers.
if (( ! DRY )) && [[ "$CMD" == sim || "$CMD" == io || "$CMD" == thor ]]; then
 mkdir -p "$ROOT/runtime/launcher_locks"
 exec 9>"$ROOT/runtime/launcher_locks/$CMD.lock"
 flock -n 9 || fail "$CMD is already running through this launcher"
fi
IO_ENV="${RBY1_IO_ENV:-$ROOT/runtime/ros2_modular_v020_20261110/install/setup.bash}"
THOR_ENV="${RBY1_THOR_ENV:-$ROOT/runtime/orchestration_20261111/environment.bash}"
LEDGER="${RBY1_GATEWAY_LEDGER:-$ROOT/runtime/thor_network/gripper_ledger.json}"
load_env() {
 local file="$1"
 [[ -f "$file" ]] || fail "Environment missing: $file (set scripts/rby1.local.env)"
 source "$file"
 command -v ros2 >/dev/null || fail 'ros2 not found after environment setup'
 # Verify actual DDS initialization, not just package imports.
 "${RBY1_ROS_PYTHON:-/usr/bin/python3}" -c 'import rclpy; rclpy.init(); n=rclpy.create_node("rby1_launcher_preflight"); n.destroy_node(); rclpy.shutdown()' || fail 'DDS initialization failed; check interface and OS socket buffer limits'
}
ensure_ollama() {
 local url="http://127.0.0.1:11434/api/tags"
 if ! curl -fsS --max-time 2 "$url" >/dev/null 2>&1; then
   local bin="${RBY1_OLLAMA_BIN:-$HOME/Documents/Codex/rby1-ollama/app/bin/ollama}"
   local models="${RBY1_OLLAMA_MODELS:-$HOME/Documents/Codex/rby1-ollama/models}"
   [[ -x "$bin" && -d "$models" ]] || fail 'Ollama unavailable; set RBY1_OLLAMA_BIN and RBY1_OLLAMA_MODELS'
   mkdir -p "$ROOT/runtime/services"
   OLLAMA_HOST=127.0.0.1:11434 OLLAMA_MODELS="$models" nohup "$bin" serve \
     > "$ROOT/runtime/services/ollama.log" 2>&1 < /dev/null 9>&- &
   echo "[RBY1] Started local Ollama (PID $!)"
   for attempt in {1..30}; do
     curl -fsS --max-time 1 "$url" >/dev/null 2>&1 && break
     sleep 1
   done
 fi
 local tags
 tags="$(curl -fsS --max-time 2 "$url")" || fail 'Ollama startup failed; see runtime/services/ollama.log'
 [[ "$tags" == *'"gemma3:4b"'* ]] || fail 'Ollama is running but gemma3:4b is missing'
 echo '[RBY1] Ollama gemma3:4b ready (model listing checked)'
}

run() {
 if (( DRY )); then printf '  '; printf '%q ' "$@"; printf '\n'; else exec "$@"; fi
}
case "$CMD" in
 sim)
   if (( ! DRY )); then
     # Docker --rm cleanup can outlive Ctrl+C; do not connect to the old SDK.
     container="${CONTAINER_NAME:-rby1-research-isaac61}"
     for attempt in {1..30}; do
       docker inspect "$container" >/dev/null 2>&1 || break
       [[ "$attempt" != 1 ]] || echo '[RBY1] Waiting for previous simulator container to exit...'
       sleep 1
     done
     docker inspect "$container" >/dev/null 2>&1 && fail "Existing simulator container $container remains; stop it before a fresh start"
   fi
   # Preserve scene choice; baseline changes must be made explicitly before startup.
   run bash scripts/run_contact_sim.sh --render-hz "${RBY1_SIM_RENDER_HZ:-15}" "$@";;
 io)
   export ROS_DOMAIN_ID=1 ROS_LOCALHOST_ONLY=0 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
   export CYCLONEDDS_URI="file://$ROOT/ros2_ws/src/rby1_sim_bridge/config/3090_wired_cyclonedds.xml"
   unset ROS_DISCOVERY_SERVER ROS_STATIC_PEERS ROS_AUTOMATIC_DISCOVERY_RANGE
   if (( DRY )); then echo "source $IO_ENV"; else
     load_env "$IO_ENV"
     ros2 pkg prefix rby1_bringup >/dev/null || fail 'rby1_bringup is not installed'
     [[ "$LEDGER" == /* ]] || fail 'Gateway ledger must be absolute'
     [[ -f "$LEDGER" ]] || fail "Existing persistent ledger missing: $LEDGER; locate the active ledger, do not replace it"
   fi
   export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-1}" ROS_LOCALHOST_ONLY=0
   export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"
   FULL_ARGS=()
   if [[ -n "${RBY1_FULL_CAMERAS:-}" ]]; then FULL_ARGS=("full_resolution_cameras:=$RBY1_FULL_CAMERAS"); fi
   run ros2 launch rby1_bringup sim_io.launch.py "ledger_file:=$LEDGER" \
     enable_commands:=true "cameras:=${RBY1_CAMERAS:-table1}" \
     camera_hz:=1.0 pixel_stride:=2 "${FULL_ARGS[@]}" \
     reliable_cameras:=true "$@";;
 thor|task)
   if (( DRY )); then echo "source $THOR_ENV"; else load_env "$THOR_ENV"; fi
   SDK_PY="${RBY1_SDK_PYTHON:-$ROOT/.venv_thor/bin/python}"
   if [[ "$CMD" == thor ]]; then
     if (( ! DRY )); then
       [[ -x "$SDK_PY" ]] || fail "SDK Python missing: $SDK_PY"
       ros2 pkg prefix rby1_task_orchestrator >/dev/null
       ensure_ollama
       echo '[RBY1] Checking coherent RGB-D input before system startup...'
       "${RBY1_ROS_PYTHON:-/usr/bin/python3}" -m tools.check_ros_rgbd --camera table1 --frames 3 || fail 'Camera input is not ready; check sim and io terminals (render must be enabled)'
     fi
     RUN_DIR="${RBY1_TASK_RUNTIME:-$ROOT/runtime/manual_tasks/run_$(date +%Y%m%d_%H%M%S)_$$}"
     run ros2 launch rby1_task_orchestrator pipeline.launch.py "project_root:=$ROOT" \
       "runtime_dir:=$RUN_DIR" "sdk_python:=$SDK_PY" enable_motion:=true "$@"
   else
     [[ $# == 1 && -n "$1" ]] || fail 'Use: bash scripts/rby1.sh task "instruction"'
     ROS_PY="${RBY1_ROS_PYTHON:-/usr/bin/python3}"
     run "$ROS_PY" -m rby1_task_orchestrator.client "$1" \
       --output "$ROOT/runtime/manual_tasks/client_$(date +%Y%m%d_%H%M%S)_$$"
   fi;;
 check)
   case "${1:-}" in
     io) load_env "$IO_ENV"; ros2 pkg prefix rby1_bringup
       [[ -f "$LEDGER" ]] || fail "Existing ledger missing: $LEDGER";;
     thor) load_env "$THOR_ENV"; ros2 pkg prefix rby1_task_orchestrator
       SDK_PY="${RBY1_SDK_PYTHON:-$ROOT/.venv_thor/bin/python}"
       [[ -x "$SDK_PY" ]] || fail "SDK Python missing: $SDK_PY"
       env PYTHONPATH="$ROOT:$ROOT/ros2_ws/src/rby1_mobile_manipulation" "$SDK_PY" -c 'import rby1_sdk; print("SDK import OK")'
       "${RBY1_ROS_PYTHON:-/usr/bin/python3}" -c 'import rby1_task_orchestrator.client; print("Task client import OK")';;
     *) fail 'Use: check io|thor';;
   esac
   echo '[RBY1] Local dependency check passed; network, scene and live readiness were not checked.';;
 *) usage; exit 2;;
esac
