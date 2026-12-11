"""ROS 2 transport for the existing SDK interpreter, over a private Unix socket."""

import argparse
from collections import deque
import json
import os
import socketserver
import threading
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from tools.context import PROJECT_ROOT
from rby1_mobile_manipulation.adapters.sim_json import check_remote_state_age


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('socket')
    args = parser.parse_args()
    rclpy.init()
    node = rclpy.create_node('thor_short_sim_gateway')
    latest = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                        durability=DurabilityPolicy.VOLATILE)
    reliable = QoSProfile(depth=16, reliability=ReliabilityPolicy.RELIABLE,
                          durability=DurabilityPolicy.VOLATILE)
    lock = threading.Lock()
    states = {}
    scene_samples = deque(maxlen=128)
    state_receipts = {}
    state_history = {}
    subscriptions = {}
    acks = {}
    open_traces = {}
    publishers = {}
    ack_subscriptions = {}
    prefix = '/rby1/sim/'

    def receive_state(name, msg):
        received_wall = time.time()
        received_mono = time.monotonic()
        data = json.loads(msg.data)
        with lock:
            states[name] = data
            receipt = dict(subscriptions[name],
                           receive_count=state_receipts.get(name, {}).get('receive_count', 0) + 1,
                           source_wall_time_unix=data['wall_time_unix'],
                           received_wall_time_unix=received_wall,
                           received_monotonic_s=received_mono,
                           simulation_time_s=data.get('simulation_time_s'))
            state_receipts[name] = receipt
            state_history.setdefault(name, deque(maxlen=256)).append(dict(data=data, receipt=receipt))
            if name == 'gripper_state':
                ack = data.get('last_request') or {}
                trace = open_traces.get(ack.get('id'))
                if trace is not None and ack.get('ok') is True:
                    side = trace['side']
                    hands = {h['side']: h for h in data.get('hands', ())}
                    sides = ('left', 'right') if side == 'both' else (side,)
                    if all(hands.get(side, {}).get('moving') is False and
                           hands[side].get('command') == 'open' for side in sides):
                        trace.setdefault('first_stopped_state', dict(
                            source_wall_time_unix=receipt['source_wall_time_unix'],
                            thor_received_wall_time_unix=received_wall,
                            thor_received_monotonic_s=received_mono))
            if name == 'scene_state':
                scene_samples.append(dict(receipt, sequence=receipt['receive_count']))

    def receive_ack(channel, msg):
        received_wall, received_mono = time.time(), time.monotonic()
        data = json.loads(msg.data)
        with lock:
            key = (channel, data.get('id'), data.get('camera_id'))
            acks[key] = data
            if channel == 'gripper' and data.get('id') in open_traces:
                trace = open_traces[data['id']]
                trace.setdefault('ack', dict(
                    ok=data.get('ok'), thor_received_wall_time_unix=received_wall,
                    thor_received_monotonic_s=received_mono,
                    gateway_forwarded_wall_time_unix=data.get('gateway_forwarded_wall_time_unix'),
                    physical_ack_wall_time_unix=data.get('physical_ack_wall_time_unix')))
            if len(acks) > 128:
                del acks[next(iter(acks))]

    for name in ('scene_state', 'gripper_state', 'pantry_state', 'sink_station_state', 'gateway_status'):
        node.create_subscription(String, prefix + name,
                                 lambda msg, n=name: receive_state(n, msg), latest)
        subscriptions[name] = dict(subscriber_created_wall_time_unix=time.time(),
                                   subscriber_created_monotonic_s=time.monotonic(),
                                   relay_pid=os.getpid())
    for channel in ('gripper', 'render'):
        ack_subscriptions[channel] = node.create_subscription(
            String, prefix + channel + '/ack', lambda msg, c=channel: receive_ack(c, msg), reliable)
        publishers[channel] = node.create_publisher(String, prefix + channel + '/request', reliable)

    def gateway_status_fresh():
        receipt = state_receipts.get('gateway_status')
        if receipt is None:
            return False
        try:
            check_remote_state_age('gateway_status', receipt, 2.5)
        except RuntimeError:
            return False
        return True

    def dispatch(request):
        with lock:
            operation = request['operation']
            if operation == 'state_sample':
                name = request['name']
                receipt = state_receipts.get(name, dict(subscriptions[name], receive_count=0))
                return dict(data=states.get(name), receipt=receipt)
            if operation == 'state_sample_at_sim':
                from tools.coherent_state import nearest_sim_sample
                return nearest_sim_sample(state_history.get(request['name'], ()),
                    request['simulation_time_s'], request.get('max_delta_s', .04))
            if operation == 'scene_samples':
                after = request.get('after')
                if after is None:
                    return list(scene_samples)[-1:]
                if scene_samples and after + 1 < scene_samples[0]['sequence']:
                    raise RuntimeError('Scene sample history overrun during clock check')
                return [sample for sample in scene_samples if sample['sequence'] > after]
            if operation == 'acks':
                replies = [data for (channel, key, _), data in acks.items()
                           if channel == request['channel'] and key == request['id']]
                if request.get('trace_open'):
                    return dict(replies=replies, trace=dict(open_traces.get(request['id'], {})))
                return replies
            if operation == 'ready':
                status = states.get('gateway_status', {})
                return (gateway_status_fresh()
                        and status.get('commands_enabled') is True
                        and not status.get('source_errors')
                        and not status.get('gripper_request_pending')
                        and all(pub.get_subscription_count() == 1 for pub in publishers.values())
                        and all(sub.get_publisher_count() == 1 for sub in ack_subscriptions.values()))
            if operation == 'publish':
                channel = request['channel']
                status = states.get('gateway_status', {})
                if (not gateway_status_fresh()
                        or status.get('commands_enabled') is not True
                        or publishers[channel].get_subscription_count() != 1):
                    raise RuntimeError(f'Gateway {channel} request endpoint unavailable')
                payload = request['payload']
                msg = String(data=json.dumps(payload))
                if channel == 'gripper' and payload.get('action') == 'open' and request.get('trace_open'):
                    trace = dict(side=payload.get('side', 'right'),
                                 thor_publish_wall_time_unix=time.time(),
                                 thor_publish_monotonic_s=time.monotonic())
                    publishers[channel].publish(msg)
                    trace['thor_publish_return_monotonic_s'] = time.monotonic()
                    open_traces[payload['id']] = trace
                    if len(open_traces) > 128:
                        del open_traces[next(iter(open_traces))]
                    return dict(trace)
                publishers[channel].publish(msg)
                return None
            raise ValueError('Unknown gateway operation')

    class Handler(socketserver.StreamRequestHandler):
        def handle(self):
            try:
                response = {'value': dispatch(json.loads(self.rfile.readline(65536)))}
            except (KeyError, ValueError, RuntimeError) as exc:
                response = {'error': str(exc)}
            self.wfile.write(json.dumps(response, allow_nan=False).encode() + b'\n')

    with socketserver.UnixStreamServer(args.socket, Handler) as server:
        worker = threading.Thread(target=server.serve_forever, daemon=True)
        worker.start()
        try:
            rclpy.spin(node)
        except ExternalShutdownException:
            pass
        finally:
            server.shutdown()
            node.destroy_node()
            rclpy.try_shutdown()


if __name__ == '__main__':
    main()
