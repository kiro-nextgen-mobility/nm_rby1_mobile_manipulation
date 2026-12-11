"""Shared project paths for operational tools and live verification scenarios.

The deployed control package resolves installed resources independently. These
source-tree tools share one configuration directory and one session directory.
"""
import os
from pathlib import Path
import sys

PROJECT_ROOT = Path(__file__).resolve().parents[1]
PACKAGE_SOURCE = PROJECT_ROOT / 'ros2_ws/src/rby1_mobile_manipulation'
CONFIG_DIR = Path(os.environ.get('RBY1_CONFIG_DIR', PACKAGE_SOURCE / 'config')).expanduser().resolve()
RUNTIME_DIR = Path(os.environ.get('RBY1_RUNTIME_DIR', PROJECT_ROOT / 'runtime')).expanduser().resolve()
SIMULATOR_CONTAINER = os.environ.get('RBY1_SIMULATOR_CONTAINER', os.environ.get('CONTAINER_NAME', 'rby1-research-isaac61'))
if str(PACKAGE_SOURCE) not in sys.path:
    sys.path.insert(0, str(PACKAGE_SOURCE))
