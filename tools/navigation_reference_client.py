"""Nonblocking SDK-side adapter for the separate ROS Nav2 interpreter."""
from collections import deque
import json
import math
import os
from pathlib import Path
import socket
import subprocess
import tempfile
import threading
import time


def create_transfer_client(*args, **kwargs):
    if os.environ.get('RBY1_NAV_ROS_PYTHON'):
        return ProcessNav2Client(*args, **kwargs)
    from tools.nav2_transfer_client import Nav2TransferClient
    return Nav2TransferClient(*args, **kwargs)


class ProcessNav2Client:
    """The motion loop only reads a cache; ROS RPCs and checks run off-thread.

    The ROS child always plans first. Only the SDK owner's independent path
    validator may authorize FollowPath. Cancellation disables the cache before
    its asynchronous ROS request, preserving a moving handoff without a zero.
    """
    def __init__(self, goal_xyyaw, output_dir, *, plan_validator=None, **kwargs):
        from tools.context import PROJECT_ROOT
        from tools.ros_process import environment

        self.out = Path(output_dir)
        self.out.mkdir(parents=True, exist_ok=True)
        self.validator = plan_validator
        self.lock = threading.RLock()
        self.stop = threading.Event()
        self.operations = deque()
        self.cache = dict(state='IDLE', plan_ready=False, initial_direction=None,
                          error=None, vx=0., wz=0., fresh=False, cmd_age_s=None)
        self.received = time.monotonic()
        self.validated = self.follow_requested = self.cancelled = False
        self.max_age = float(kwargs.get('max_command_age_s', .5))
        self.directory = tempfile.TemporaryDirectory(prefix='rby1-nav-')
        self.address = str(Path(self.directory.name)/'nav.sock')
        self.log = (self.out/'relay.log').open('w')
        self.child = subprocess.Popen(
            [os.environ['RBY1_NAV_ROS_PYTHON'], '-m', 'rby1_navigation.relay', self.address],
            cwd=PROJECT_ROOT, env=environment('navigation'), stdout=self.log, stderr=subprocess.STDOUT)
        try:
            deadline = time.monotonic()+10.
            while not Path(self.address).exists():
                if self.child.poll() is not None or time.monotonic() > deadline:
                    raise RuntimeError('Nav2 ROS relay did not start')
                time.sleep(.02)
            self._rpc(dict(operation='create', goal=list(goal_xyyaw), output=str(self.out), kwargs=kwargs), timeout=5.)
            self.worker = threading.Thread(target=self._pump, name='nav2-reference-relay', daemon=True)
            self.worker.start()
        except BaseException:
            self.child.terminate(); self.child.wait(timeout=3.)
            self.log.close(); self.directory.cleanup()
            raise

    def _rpc(self, request, timeout=.25):
        with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as connection:
            connection.settimeout(timeout)
            connection.connect(self.address)
            connection.sendall(json.dumps(request, allow_nan=False).encode()+b'\n')
            data = b''
            while not data.endswith(b'\n'):
                chunk = connection.recv(65536)
                if not chunk: raise RuntimeError('Nav2 relay closed before reply')
                data += chunk
                if len(data) > 4_000_000: raise RuntimeError('Oversized Nav2 relay reply')
        result = json.loads(data)
        if 'error' in result: raise RuntimeError(result['error'])
        return result['value']

    def start(self, start_xyyaw, sim_time_s=None, *, follow_immediately=True):
        with self.lock:
            if self.cache['state'] != 'IDLE': raise RuntimeError('Nav2 client already started')
            self.follow_requested = follow_immediately
            self.cache['state'] = 'WAITING_SERVERS'
            self.operations.append(dict(operation='start', pose=list(start_xyyaw), sim=sim_time_s))

    def start_following(self):
        with self.lock:
            if self.cancelled: raise RuntimeError('Cannot restart a cancelled Nav2 reference')
            self.follow_requested = True

    def _validate(self):
        path = json.loads((self.out/'path.json').read_text())
        if path.get('plan_accepted') is not True: raise RuntimeError('Nav2 did not accept its own route checks')
        poses = [(p['x'], p['y'], 2*math.atan2(p['qz'], p['qw'])) for p in path['poses']]
        if self.validator is not None:
            result = self.validator(poses, path)
            path['clearance_validation'] = result
            path['required_footprint_padding_m'] = result.get('required_operating_padding_m')
            path['planning_footprint_padding_m'] = result.get('planned_padding_m')
        path['sdk_owner_validation_complete'] = True
        temporary = self.out/'path.owner.tmp'
        temporary.write_text(json.dumps(path, indent=2)+'\n')
        temporary.replace(self.out/'path.json')
        route_path = self.out/'route.json'
        if route_path.exists():
            from tools.context import RUNTIME_DIR
            route = json.loads(route_path.read_text())
            for key in ('clearance_validation', 'required_footprint_padding_m',
                        'planning_footprint_padding_m', 'sdk_owner_validation_complete'):
                if key in path: route[key] = path[key]
            route['clearance_reference'] = 'body_local_footprint_side_padding'
            for target in (route_path, RUNTIME_DIR/'usv_global/navigation_path.json'):
                target.parent.mkdir(parents=True, exist_ok=True)
                temporary = target.with_suffix('.owner.tmp')
                temporary.write_text(json.dumps(route, indent=2)+'\n')
                temporary.replace(target)

    def _pump(self):
        following = False
        while not self.stop.is_set():
            try:
                with self.lock:
                    operation = self.operations.popleft() if self.operations else None
                if operation is not None: self._rpc(operation)
                status = self._rpc(dict(operation='poll'))
                if status.get('plan_ready') and not self.validated:
                    self._validate()
                    self.validated = True
                with self.lock:
                    if self.cancelled:
                        status.update(vx=0., wz=0., fresh=False)
                    self.cache, self.received = status, time.monotonic()
                    request_follow = self.follow_requested and self.validated and not self.cancelled and not following
                if request_follow:
                    self._rpc(dict(operation='follow'))
                    following = True
                self.stop.wait(.015)
            except Exception as exc:
                with self.lock:
                    self.cache.update(state='ERROR', error=str(exc), plan_ready=False, vx=0., wz=0., fresh=False)
                try:self._rpc(dict(operation='cancel'))
                except Exception:pass
                return

    def poll(self, base_xyyaw=None, sim_time_s=None):
        with self.lock:
            data = dict(self.cache)
            age = time.monotonic()-self.received
            if data.get('cmd_age_s') is not None:
                data['cmd_age_s'] += age
                if data['cmd_age_s'] > self.max_age: data.update(vx=0., wz=0., fresh=False)
            data['plan_ready'] = bool(data.get('plan_ready') and self.validated)
            if self.cancelled: data.update(vx=0., wz=0., fresh=False, state='CANCELLING')
            elif (age > .5 and data['state'] == 'FOLLOWING') or self.child.poll() is not None:
                data.update(state='ERROR', error='Nav2 relay state stale or process exited', vx=0., wz=0., fresh=False)
            return dict(data, base_xyyaw=base_xyyaw, sim_time_s=sim_time_s)

    def cancel(self):
        with self.lock:
            if not self.cancelled:
                self.cancelled = True
                self.cache.update(vx=0., wz=0., fresh=False)
                self.operations.appendleft(dict(operation='cancel'))

    def close(self):
        self.cancel()
        if hasattr(self, 'worker'):
            self.stop.set(); self.worker.join(timeout=1.)
        try:self._rpc(dict(operation='close'), timeout=2.)
        except (OSError, RuntimeError):pass
        self.child.terminate()
        try:self.child.wait(timeout=3.)
        except subprocess.TimeoutExpired:self.child.kill(); self.child.wait()
        self.log.close(); self.directory.cleanup()
