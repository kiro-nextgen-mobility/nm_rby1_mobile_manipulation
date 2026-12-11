"""Read the exact exported authored collision primitives on the control host."""
from functools import lru_cache
from hashlib import sha256
import json
import os
from pathlib import Path

import numpy as np


@lru_cache(maxsize=1)
def load():
    path = os.environ.get('RBY1_COLLISION_GEOMETRY_JSON')
    if not path: return None
    raw = Path(path).read_bytes()
    expected = os.environ.get('RBY1_COLLISION_GEOMETRY_SHA256')
    if not expected or sha256(raw).hexdigest() != expected:
        raise RuntimeError('Exported collision geometry hash mismatch')
    data = json.loads(raw)
    for group in ['table1_boxes', 'cart_boxes', 'cart_camera_boxes']:
        for row in data[group]:
            row['lo'], row['hi'] = np.array(row['lo']), np.array(row['hi'])
            if (row['lo'].shape != (3,) or row['hi'].shape != (3,)
                    or not np.isfinite([row['lo'], row['hi']]).all() or np.any(row['hi'] < row['lo'])):
                raise RuntimeError('Invalid exported collision box')
    for row in data['robot_shapes']:
        row['a'], row['b'] = np.array(row['a']), np.array(row['b'])
        if (row['a'].shape != (3,) or row['b'].shape != (3,)
                or not np.isfinite([row['a'], row['b']]).all() or not 0 < row['radius'] < 1.):
            raise RuntimeError('Invalid exported robot primitive')
    return data
