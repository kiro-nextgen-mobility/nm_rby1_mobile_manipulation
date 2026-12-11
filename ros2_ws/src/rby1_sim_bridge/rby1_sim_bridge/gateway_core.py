"""Simulator gateway validation and durable request identity ledger (no ROS imports)."""
import json
import math
import os
import time
import uuid
from pathlib import Path


def atomic(path, data):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_name(path.name + '.' + uuid.uuid4().hex + '.tmp')
    try:
        with tmp.open('w') as stream:
            json.dump(data, stream, allow_nan=False)
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(tmp, path)
    finally:
        tmp.unlink(missing_ok=True)


def identifier(data):
    if not isinstance(data, dict):
        raise ValueError('Request must be a JSON object')
    value = data.get('id')
    if not isinstance(value, str) or not 1 <= len(value) <= 128:
        raise ValueError('id must be a string of 1..128 characters')
    return value


def finite(value, low, high):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or not low <= value <= high:
        raise ValueError(f'Expected finite number in {low}..{high}')
    return value


def validate_gripper(data):
    identifier(data)
    if data.get('action') not in ('open', 'close', 'grasp_force'):
        raise ValueError('Invalid gripper action')
    if data.get('side') not in ('left', 'right', 'both'):
        raise ValueError('Invalid gripper side')
    finite(data.get('closure', 1.), 0., 1.)
    finite(data.get('force_n', 5.), 0., 10.)
    return {k: data.get(k, default) for k, default in [('id', None), ('action', None),
             ('side', None), ('closure', 1.), ('force_n', 5.)]}


def validate_render(data, now=None):
    now = time.time() if now is None else now
    identifier(data)
    ids = data.get('active_camera_ids')
    if not isinstance(ids, list) or any(type(x) is not int or x not in (1, 2, 3, 4) for x in ids):
        raise ValueError('Invalid active_camera_ids')
    finite(data.get('expires_wall_time_unix'), now - 1., now + 11.)
    if type(data.get('release_render_products', False)) is not bool:
        raise ValueError('release_render_products must be boolean')
    if 'scene_poll_interval_wall_s' in data:
        finite(data['scene_poll_interval_wall_s'], .01, 1.)
    if 'preview_resolution_wh' in data:
        wh = data['preview_resolution_wh']
        if not isinstance(wh, list) or len(wh) != 2 or any(type(x) is not int for x in wh) or not (640 <= wh[0] <= 3840 and 360 <= wh[1] <= 2160):
            raise ValueError('Invalid preview resolution')
    return data


class Ledger:
    """Persist before handoff; interrupted requests are never automatically replayed."""
    def __init__(self, path):
        self.path = Path(path)
        self.records = json.loads(self.path.read_text()) if self.path.exists() else {}

    def claim(self, request):
        key = request['id']
        if key in self.records:
            record = self.records[key]
            if record['request'] != request:
                raise ValueError('id already used for a different request')
            return record, False
        record = {'request': request, 'ack': None, 'created_wall_time_unix': time.time()}
        self.records[key] = record
        atomic(self.path, self.records)
        return record, True

    def forwarded(self, key, timestamp):
        finite(timestamp, 0., float('inf'))
        record = self.records[key]
        if 'gateway_forwarded_wall_time_unix' not in record:
            record['gateway_forwarded_wall_time_unix'] = timestamp
            atomic(self.path, self.records)
        return record['gateway_forwarded_wall_time_unix']

    def finish(self, key, ack):
        record = self.records[key]
        if ack.get('id') != key:
            raise ValueError('Physics ACK id does not match request')
        if record['ack'] is not None:
            return record['ack']
        ack = dict(ack)
        if 'gateway_forwarded_wall_time_unix' in record:
            ack['gateway_forwarded_wall_time_unix'] = record['gateway_forwarded_wall_time_unix']
        record['ack'] = ack
        atomic(self.path, self.records)
        return ack
