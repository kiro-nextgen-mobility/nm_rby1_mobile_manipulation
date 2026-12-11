"""Unix-socket client for the ROS 2 transport used by the short-task launcher."""

import json
import os
import socket


def gateway_call(operation, *, timeout_s=1., **fields):
    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as connection:
        connection.settimeout(timeout_s)
        connection.connect(os.environ['RBY1_GATEWAY_SOCKET'])
        with connection.makefile('rwb') as stream:
            stream.write(json.dumps(dict(operation=operation, **fields)).encode() + b'\n')
            stream.flush()
            response = json.loads(stream.readline())
    if 'error' in response:
        raise RuntimeError(response['error'])
    return response['value']
