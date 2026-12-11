#!/usr/bin/env bash
# Apply the complete verified simulator delta to the pinned upstream checkout.
set -euo pipefail
RBY1_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
RBY1_VENDOR="${RBY1_DIR}/vendor/rby1-sim-isaac"
RBY1_DEMO_PATCH="${RBY1_DIR}/simulator_patches/pantry_demo.patch"
git -C "${RBY1_DIR}" submodule update --init --recursive -- vendor/rby1-sim-isaac
if git -C "${RBY1_VENDOR}" apply --reverse --check "${RBY1_DEMO_PATCH}" 2>/dev/null; then
    echo '[RBY1] Verified simulator bridge/physical-hand/pantry patch already applied.'
elif git -C "${RBY1_VENDOR}" apply --check "${RBY1_DEMO_PATCH}"; then
    git -C "${RBY1_VENDOR}" apply "${RBY1_DEMO_PATCH}"
    echo '[RBY1] Applied verified simulator bridge/physical-hand/pantry patch.'
else
    echo '[RBY1] Simulator edits differ from the pinned or fully patched version; inspect and preserve local changes before migrating.' >&2
    exit 1
fi

# The native frame snapshot includes this nonphysical marker when it is present.
goal_file="${RBY1_VENDOR}/assets/right_ee_goal.json"
if [[ ! -e "$goal_file" ]]; then
    install -m 0644 "${RBY1_DIR}/assets/goals/right_ee_goal.json" "$goal_file"
fi
