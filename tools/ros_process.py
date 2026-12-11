"""Launch ROS-only work from the SDK Python without mixing native modules."""
import os
from pathlib import Path
import subprocess

from tools.context import PROJECT_ROOT


def environment(kind='perception'):
    key = 'RBY1_NAV_ENV_FILE' if kind == 'navigation' else 'RBY1_ROS_ENV_FILE'
    script = os.environ.get(key)
    if not script or not Path(script).is_absolute():
        raise RuntimeError(f'Set absolute {key} for the separate ROS runtime')
    raw = subprocess.check_output(['bash', '-c', 'source "$1" && env -0', 'ros-env', script],
                                  env=os.environ.copy(), timeout=8.)
    env = dict(pair.decode().split('=', 1) for pair in raw.split(b'\0') if b'=' in pair)
    paths = [str(PROJECT_ROOT), env.get('PYTHONPATH', '')]
    if kind == 'perception' and os.environ.get('RBY1_PERCEPTION_DEPS'):
        paths.insert(0, os.environ['RBY1_PERCEPTION_DEPS'])
    env['PYTHONPATH'] = os.pathsep.join(filter(None, paths))
    for name in ['RBY1_RUNTIME_DIR', 'RBY1_GATEWAY_SOCKET', 'RBY1_SOURCE_CLOCK_CALIBRATION',
                 'RBY1_SKILL_STOP_PATH', 'RBY1_SDK_ADDRESS']:
        if name in os.environ: env[name] = os.environ[name]
    return env


def run(module, *arguments, timeout=180., kind='perception'):
    key = 'RBY1_NAV_ROS_PYTHON' if kind == 'navigation' else 'RBY1_ROS_PYTHON'
    python = os.environ[key]
    return subprocess.run([python, '-m', module, *map(str, arguments)],
                          cwd=PROJECT_ROOT, env=environment(kind), check=True, timeout=timeout)
