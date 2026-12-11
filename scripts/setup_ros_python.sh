#!/usr/bin/env bash
set -euo pipefail
RBY1_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
/usr/bin/python3 -m venv --system-site-packages "${RBY1_DIR}/.venv_ros"
"${RBY1_DIR}/.venv_ros/bin/python" -m pip install -r "${RBY1_DIR}/requirements-ros.txt"
