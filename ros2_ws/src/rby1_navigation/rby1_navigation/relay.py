"""Private local Nav2 reference relay. This process never imports an SDK."""
import json
import os
import socketserver
import sys

from tools.nav2_transfer_client import Nav2TransferClient


def main():
    client = None

    def dispatch(request):
        nonlocal client
        operation = request['operation']
        if operation == 'create':
            if client is not None: raise RuntimeError('Relay client already exists')
            kwargs = request['kwargs']
            kwargs['use_sim_time'] = False
            client = Nav2TransferClient(request['goal'], request['output'], **kwargs)
        elif client is None: raise RuntimeError('Relay client has not been created')
        elif operation == 'start': client.start(request['pose'], request.get('sim'), follow_immediately=False)
        elif operation == 'follow': client.start_following()
        elif operation == 'poll': return client.poll()
        elif operation == 'cancel': client.cancel()
        elif operation == 'close': client.close()
        else: raise ValueError('Unknown Nav2 relay operation')

    class Handler(socketserver.StreamRequestHandler):
        def handle(self):
            try: response = dict(value=dispatch(json.loads(self.rfile.readline(65536))))
            except Exception as exc: response = dict(error=str(exc))
            self.wfile.write(json.dumps(response, allow_nan=False).encode()+b'\n')

    try:
        with socketserver.UnixStreamServer(sys.argv[1], Handler) as server:
            os.chmod(sys.argv[1], 0o600)
            server.serve_forever(poll_interval=.05)
    finally:
        if client is not None: client.close()


if __name__ == '__main__': main()
