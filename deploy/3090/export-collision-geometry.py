#!/usr/bin/env python3
"""Export authored collision primitives for the Thor control host."""
import argparse
from hashlib import sha256
import json
import os
from pathlib import Path

import numpy as np

from tools.cart_collision_guard import cart_camera_boxes, native_cart_boxes
from tools.context import PROJECT_ROOT
from tools.table_work_stance import _collision_geometry


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    if os.environ.get('RBY1_COLLISION_GEOMETRY_JSON'):
        parser.error('Unset RBY1_COLLISION_GEOMETRY_JSON to export from the local USD files.')

    table_boxes, robot_shapes = _collision_geometry('table1')
    vendor = Path('vendor/rby1-sim-isaac/assets')
    source_paths = [
        vendor / 'research_environment/pantry/scene.usd',
        vendor / 'model_v_1_2_a.usd',
        vendor / 'research_environment/pantry/cart_station/station.usd',
    ]
    geometry = {
        'table1_boxes': table_boxes,
        'robot_shapes': robot_shapes,
        'cart_boxes': native_cart_boxes(),
        'cart_camera_boxes': cart_camera_boxes(),
        'source_sha256': {
            str(path): sha256((PROJECT_ROOT / path).read_bytes()).hexdigest()
            for path in source_paths
        },
    }
    payload = json.dumps(
        geometry,
        default=lambda value: value.tolist() if isinstance(value, np.ndarray) else value.item(),
        separators=(',', ':'),
        allow_nan=False,
    ).encode()
    args.output.write_bytes(payload)
    print(sha256(payload).hexdigest(), args.output)


if __name__ == '__main__':
    main()
