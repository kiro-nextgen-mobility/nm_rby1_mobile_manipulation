"""Run only Nav2 planning/tracking servers and read-only scene localization.

Source /opt/ros/humble/setup.bash first, then use .venv_ros/bin/python.
No navigation goal is sent and no SDK client is created by this launcher.
The existing controller remains the sole owner of robot commands.
"""
import argparse
import fcntl
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

from tools.context import CONFIG_DIR, PROJECT_ROOT, RUNTIME_DIR


def _launcher_is_alive(pid):
    """Reject stale/reused PIDs; only recognize this Python module's launcher."""
    try:
        pid = int(pid)
        if pid <= 0:
            return False
        os.kill(pid, 0)
        command = Path(f'/proc/{pid}/cmdline').read_bytes().split(b'\0')
        return b'tools.run_nav2_stack' in command
    except (OSError, ValueError, TypeError):
        return False


def _manifest(out):
    try:
        value = json.loads((out / 'stack_processes.json').read_text())
        return value if isinstance(value, dict) else {}
    except (OSError, ValueError):
        return {}


def _write_manifest(out, value):
    temporary = out / f'stack_processes.{os.getpid()}.tmp'
    temporary.write_text(json.dumps(value, indent=2))
    temporary.replace(out / 'stack_processes.json')


def ensure_running():
    """Reuse or detach the stack; action clients handle readiness separately.

    The short startup lock covers both detached and direct launch, preventing
    duplicate /clock and Nav2 servers when task entry points race. No ROS goal
    or SDK connection is made here.
    """
    out = RUNTIME_DIR / 'nav2_transfer'
    out.mkdir(parents=True, exist_ok=True)
    with (out / 'startup.lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        existing = _manifest(out)
        if _launcher_is_alive(existing.get('launcher_pid')):
            return dict(existing, reused=True)
        # Re-source ROS even if the calling task overwrote PYTHONPATH. Preserve
        # all other caller environment (ROS_DOMAIN_ID and DDS configuration).
        prepared = subprocess.run(
            ['/bin/bash', '-c', 'source /opt/ros/humble/setup.bash && env -0'],
            env=os.environ.copy(), stdout=subprocess.PIPE, stderr=subprocess.PIPE,
            check=True, timeout=5.)
        environment = {}
        for pair in prepared.stdout.split(b'\0'):
            if b'=' in pair:
                key, value = pair.split(b'=', 1)
                environment[os.fsdecode(key)] = os.fsdecode(value)
        source = str(PROJECT_ROOT / 'ros2_ws/src/rby1_mobile_manipulation')
        environment['PYTHONPATH'] = os.pathsep.join(
            [source, str(PROJECT_ROOT), environment.get('PYTHONPATH', '')])
        python = PROJECT_ROOT / '.venv_ros/bin/python'
        if not python.exists():
            raise FileNotFoundError(f'Nav2 Python runtime missing: {python}')
        with (out / 'launcher.log').open('a') as log:
            child = subprocess.Popen(
                [str(python), '-m', 'tools.run_nav2_stack'], cwd=PROJECT_ROOT,
                env=environment, stdin=subprocess.DEVNULL, stdout=log,
                stderr=subprocess.STDOUT, start_new_session=True, close_fds=True)
        pending = dict(launcher_pid=child.pid, wall_time_unix=time.time(),
                       processes={}, params=str(CONFIG_DIR / 'nav2_transfer.yaml'),
                       starting=True, sends_goals=False, controls_sdk=False)
        _write_manifest(out, pending)
        return dict(pending, reused=False)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--params', type=Path, default=CONFIG_DIR / 'nav2_transfer.yaml')
    parser.add_argument('--without-bridge', action='store_true')
    args = parser.parse_args()
    out = RUNTIME_DIR / 'nav2_transfer'
    out.mkdir(parents=True, exist_ok=True)
    children, handles = [], []
    stop = False
    startup_lock = (out / 'startup.lock').open('a')
    fcntl.flock(startup_lock, fcntl.LOCK_EX)
    existing = _manifest(out)
    if existing.get('launcher_pid') != os.getpid() and _launcher_is_alive(existing.get('launcher_pid')):
        startup_lock.close()
        print(f'Nav2 transfer stack already running: PID {existing["launcher_pid"]}', flush=True)
        return

    def request_stop(*_):
        nonlocal stop
        stop = True

    signal.signal(signal.SIGTERM, request_stop)
    signal.signal(signal.SIGINT, request_stop)

    def start(name, command):
        log = (out / (name + '.log')).open('w')
        handles.append(log)
        child = subprocess.Popen(command, cwd=PROJECT_ROOT, env=os.environ.copy(),
                                 stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        children.append((name, child))
        return child

    try:
        if not args.without_bridge:
            start('scene_bridge', [sys.executable, '-m', 'tools.nav2_scene_bridge'])
        common = ['--ros-args', '-r', '__ns:=/nav2_transfer',
                  '--params-file', str(args.params.resolve())]
        start('planner_server', ['/opt/ros/humble/lib/nav2_planner/planner_server',
                                 *common, '-r', '__node:=planner_server'])
        start('controller_server', ['/opt/ros/humble/lib/nav2_controller/controller_server',
                                    *common, '-r', '__node:=controller_server'])
        start('lifecycle_manager', ['/opt/ros/humble/lib/nav2_lifecycle_manager/lifecycle_manager',
                                    *common, '-r', '__node:=lifecycle_manager'])
        _write_manifest(out, dict(
            launcher_pid=os.getpid(), wall_time_unix=time.time(),
            processes={name: child.pid for name, child in children},
            params=str(args.params.resolve()), starting=False,
            sends_goals=False, controls_sdk=False))
        startup_lock.close()
        print('Nav2 transfer servers started; logs: ' + str(out), flush=True)
        while not stop:
            for name, child in children:
                if child.poll() is not None:
                    raise RuntimeError(f'{name} exited {child.returncode}; see {out / (name + ".log")}')
            time.sleep(.2)
    finally:
        if not startup_lock.closed:
            startup_lock.close()
        for _, child in reversed(children):
            if child.poll() is None:
                os.killpg(child.pid, signal.SIGINT)
        for _, child in reversed(children):
            try:
                child.wait(timeout=5.)
            except subprocess.TimeoutExpired:
                os.killpg(child.pid, signal.SIGTERM)
                child.wait(timeout=3.)
        for handle in handles:
            handle.close()


if __name__ == '__main__':
    main()
