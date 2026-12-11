#!/usr/bin/env bash
# Run Thor commands from the simulator desktop, using SSH authentication.
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
if [[ -f "$ROOT/scripts/rby1.local.env" ]]; then source "$ROOT/scripts/rby1.local.env"; fi
case "${1:-}" in
 thor|check) [[ $# == 1 ]] || { echo 'Use: thor.sh thor|check' >&2; exit 2; }; args=("$1"); [[ "$1" != check ]] || args=(check thor);;
 task) [[ $# == 2 && -n "$2" ]] || { echo 'Use: thor.sh task "instruction"' >&2; exit 2; }; args=(task "$2");;
 *) echo 'Use: bash scripts/thor.sh thor|check|task "instruction"'; exit 2;;
esac
# Quote for the remote POSIX shell. Do not interpolate natural language as code.
quote() { printf "'%s'" "${1//\'/\'\\\'\'}"; }
[[ -n "${RBY1_THOR_SSH:-}" && "${RBY1_THOR_ROOT:-}" == /* ]] || {
 echo 'Set RBY1_THOR_SSH and the absolute RBY1_THOR_ROOT in scripts/rby1.local.env (see rby1.local.env.example).' >&2
 exit 2
}
remote="cd $(quote "$RBY1_THOR_ROOT") && exec bash scripts/rby1.sh"
for arg in "${args[@]}"; do remote+=" $(quote "$arg")"; done
exec ssh -t -o ConnectTimeout=10 "$RBY1_THOR_SSH" "$remote"
