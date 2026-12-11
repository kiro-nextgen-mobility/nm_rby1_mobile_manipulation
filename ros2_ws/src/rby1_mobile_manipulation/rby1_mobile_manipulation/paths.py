"""Resolve installed resources without embedding workstation paths."""
import os
import sys
from pathlib import Path


def default_config_dir():
    if os.environ.get('RBY1_CONFIG_DIR'):
        return str(Path(os.environ['RBY1_CONFIG_DIR']).expanduser())
    source = Path(__file__).resolve().parents[1] / 'config'
    if source.is_dir():
        return str(source)
    try:
        from ament_index_python.packages import get_package_share_directory
        return str(Path(get_package_share_directory('rby1_mobile_manipulation')) / 'config')
    except (ImportError, LookupError):
        return str(Path(sys.prefix) / 'share/rby1_mobile_manipulation/config')


def default_runtime_dir():
    return str(Path(os.environ.get('RBY1_RUNTIME_DIR', '~/.local/state/rby1_mobile_manipulation')).expanduser())
