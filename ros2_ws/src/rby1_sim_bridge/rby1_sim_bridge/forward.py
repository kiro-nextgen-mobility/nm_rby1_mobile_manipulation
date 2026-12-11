"""Small stdlib-only atomic request forwarder, also executed inside Isaac container."""
import json
import os
from pathlib import Path
import sys
import time
import uuid


def forward(data, destination):
    destination = Path(destination)
    temporary = destination.with_name(destination.name + '.' + uuid.uuid4().hex + '.tmp')
    try:
        temporary.write_text(json.dumps(data, allow_nan=False))
        os.replace(temporary, destination)
        forwarded = time.time()
        return {'id': data['id'], 'gateway_forwarded_wall_time_unix': forwarded}
    finally:
        temporary.unlink(missing_ok=True)


if __name__ == '__main__':
    print(json.dumps(forward(json.load(sys.stdin), sys.argv[1])), flush=True)
