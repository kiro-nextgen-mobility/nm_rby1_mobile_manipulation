"""ROS 2 gateway for existing simulator JSON; read-only unless --enable-commands."""
import argparse
import fcntl
from concurrent.futures import ThreadPoolExecutor
import hashlib
import json
from pathlib import Path
import subprocess
import time
import uuid

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from std_msgs.msg import String
from .gateway_core import Ledger, atomic, identifier, validate_gripper, validate_render

STATES = {'scene_state': 'rby1_frame_snapshot.json', 'gripper_state': 'rby1_gripper_state.json',
          'pantry_state': 'rby1_pantry_state.json', 'sink_station_state': 'rby1_sink_station_state.json'}
FORWARDER_PATH = Path(__file__).with_name('forward.py')
# Keep the executing process and its container-side helper at one revision.
# A source overlay must not replace the code used by an already-running node.
FORWARDER_SOURCE = FORWARDER_PATH.read_text()
FORWARDER_SHA256 = hashlib.sha256(FORWARDER_SOURCE.encode()).hexdigest()


class ForwardError(RuntimeError):
    def __init__(self, result):
        self.returncode = result.returncode
        self.stderr = result.stderr[-4096:]
        super().__init__(f'Container forward exited {self.returncode}: {self.stderr.strip()}')


def write_gripper(container, data, *, destination='/tmp/rby1_gripper_request.json'):
    # Timestamp is sampled inside the container immediately after os.replace,
    # not after docker exec returns to the gateway process.
    result = subprocess.run(['docker', 'exec', '-i', container,
                             '/isaac-sim/kit/python/bin/python3', '-c', FORWARDER_SOURCE,
                             destination],
                            input=json.dumps(data), text=True, capture_output=True,
                            check=False, timeout=3.)
    if result.returncode:
        raise ForwardError(result)
    receipt = json.loads(result.stdout)
    if receipt.get('id') != data['id']:
        raise ValueError('Atomic forward receipt id mismatch')
    return receipt['gateway_forwarded_wall_time_unix']



class Gateway(Node):
    def __init__(self, args):
        super().__init__('rby1_sim_gateway')
        self.args = args
        Path(args.ledger).parent.mkdir(parents=True, exist_ok=True)
        self.lock = open(args.ledger + '.lock', 'a')
        fcntl.flock(self.lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        self.ledger = Ledger(args.ledger)
        self.pool = ThreadPoolExecutor(max_workers=1)
        self.pending = None
        self.seen = {}
        self.states = {}
        self.errors = {}
        self.render_id = None
        self.render_seen = {}
        sensor = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                            durability=DurabilityPolicy.VOLATILE)
        reliable = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                              durability=DurabilityPolicy.VOLATILE)
        self.pubs = {k: self.create_publisher(String, args.topic_root + '/sim/' + k, sensor) for k in STATES}
        self.health = self.create_publisher(String, args.topic_root + '/sim/gateway_status', sensor)
        self.grip_ack = self.create_publisher(String, args.topic_root + '/sim/gripper/ack', reliable)
        self.render_ack = self.create_publisher(String, args.topic_root + '/sim/render/ack', reliable)
        self.create_subscription(String, args.topic_root + '/sim/gripper/request', self.gripper, reliable)
        self.create_subscription(String, args.topic_root + '/sim/render/request', self.render, reliable)
        self.create_timer(.025, self.poll)
        self.create_timer(1., self.report)
        self.get_logger().info(f'commands_enabled={args.enable_commands}; unchanged source timestamps; state poll=40Hz')

    @staticmethod
    def send(pub, data):
        pub.publish(String(data=json.dumps(data)))

    def gripper(self, msg):
        key = None
        try:
            data = json.loads(msg.data)
            key = identifier(data)
            request = validate_gripper(data)
            if key in self.ledger.records:
                record, _ = self.ledger.claim(request)
                self.get_logger().info(f'gripper duplicate id={key}; no simulator write')
                if record['ack'] is not None:
                    self.send(self.grip_ack, record['ack'])
                elif not self.pending or self.pending['id'] != key:
                    self.send(self.grip_ack, {'id': key, 'ok': False, 'error': 'Outcome unknown after gateway restart; not replayed'})
                return
            if not self.args.enable_commands:
                raise ValueError('Gateway read-only; commands disabled')
            if self.pending or any(record['ack'] is None for record in self.ledger.records.values()):
                raise ValueError('A gripper request is pending or has unknown outcome; reconcile before new commands')
            state = self.states.get('gripper_state', {})
            if time.time() - state.get('wall_time_unix', 0) > 3.:
                raise ValueError('Gripper state stale or missing')
            self.ledger.claim(request)
            self.get_logger().info(f'gripper handoff id={key} action={request["action"]} side={request["side"]}')
            self.pending = {'id': key, 'deadline': time.monotonic() + 5.,
                            'future': self.pool.submit(write_gripper, self.args.container, request)}
        except (ValueError, TypeError, KeyError) as exc:
            self.send(self.grip_ack, {'id': key, 'ok': False, 'error': str(exc)})

    def render(self, msg):
        key = None
        try:
            data = json.loads(msg.data)
            key = identifier(data)
            if not self.args.enable_commands:
                raise ValueError('Gateway read-only; commands disabled')
            validate_render(data)
            atomic(Path(self.args.shm) / 'rby1_rgbd_render_policy.json', data)
            self.render_seen.clear()
            self.render_id = key
        except (ValueError, TypeError, KeyError, OSError) as exc:
            self.send(self.render_ack, {'id': key, 'ok': False, 'error': str(exc)})

    def poll(self):
        for name, filename in STATES.items():
            try:
                path = Path(self.args.shm) / filename
                signature = (path.stat().st_mtime_ns, path.stat().st_size)
                if self.seen.get(name) == signature:
                    continue
                raw = path.read_text()
                data = json.loads(raw)
                if not isinstance(data.get('wall_time_unix'), (float, int)):
                    raise ValueError('Source wall timestamp missing')
                self.states[name] = data
                self.seen[name] = signature
                # Preserve original JSON, including original publication time and optional fields.
                self.pubs[name].publish(String(data=raw))
                self.errors.pop(name, None)
            except (OSError, ValueError, TypeError) as exc:
                self.errors[name] = str(exc)
        # Persist the forward receipt before publishing a matching physical ACK.
        receipt_pending_id = None
        if self.pending:
            pending = self.pending
            future = pending['future']
            if not future.done():
                receipt_pending_id = pending['id']
            elif future.exception() is None:
                self.ledger.forwarded(pending['id'], future.result())
            else:
                exc = future.exception()
                ack = {'id': pending['id'], 'ok': False,
                       'error': 'Write outcome unknown: ' + str(exc),
                       'error_code': 'GRIPPER_FORWARD_FAILED', 'outcome_unknown': True}
                if isinstance(exc, ForwardError):
                    ack.update(container_exit_code=exc.returncode, container_stderr=exc.stderr)
                self.get_logger().error(f'gripper forward failed id={pending["id"]}: {exc}')
                self.send(self.grip_ack, ack)
                self.pending = None
        observed = self.states.get('gripper_state', {}).get('last_request')
        if observed and observed.get('id') in self.ledger.records and observed['id'] != receipt_pending_id:
            record = self.ledger.records[observed['id']]
            if record['ack'] is None:
                ack = self.ledger.finish(observed['id'], observed)
                self.send(self.grip_ack, ack)
            if self.pending and self.pending['id'] == observed['id']:
                self.pending = None
        if self.pending and time.monotonic() > self.pending['deadline']:
            self.send(self.grip_ack, {'id': self.pending['id'], 'ok': False,
                      'error': 'Physics ack timeout; outcome unknown; not replayed'})
            self.pending = None
        if self.render_id:
            for camera in (1, 2, 3, 4):
                try:
                    ack = json.loads((Path(self.args.shm) / f'rby1_rgbd_render_policy_camera{camera}.json').read_text())
                    token = json.dumps(ack, sort_keys=True)
                    if ack.get('id') == self.render_id and self.render_seen.get(camera) != token:
                        self.send(self.render_ack, ack)
                        self.render_seen[camera] = token
                except (OSError, ValueError):
                    pass

    def report(self):
        now = time.time()
        self.send(self.health, {'wall_time_unix': now, 'commands_enabled': self.args.enable_commands,
                               'source_age_s': {k: now - v['wall_time_unix'] for k, v in self.states.items()},
                               'source_errors': self.errors, 'gripper_request_pending': None if not self.pending else self.pending['id'],
                               'gripper_unresolved_request_ids': [key for key, record in self.ledger.records.items() if record['ack'] is None],
                               'gateway_module_path': __file__,
                               'forwarder_path': str(FORWARDER_PATH),
                               'forwarder_sha256': FORWARDER_SHA256})

    def destroy_node(self):
        self.pool.shutdown(wait=True)
        return super().destroy_node()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--topic-root', default='/rby1')
    parser.add_argument('--shm', default='/dev/shm')
    parser.add_argument('--container', default='rby1-research-isaac61')
    parser.add_argument('--ledger', default='runtime/thor_network/gripper_ledger.json')
    parser.add_argument('--enable-commands', action='store_true')
    args = parser.parse_args(rclpy.utilities.remove_ros_args()[1:])
    if not args.topic_root.startswith('/') or args.topic_root.endswith('/'):
        parser.error('topic-root must be absolute without trailing slash')
    rclpy.init()
    node = Gateway(args)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
