"""Map registration and axle kinematics without ROS or an SDK client."""
from hashlib import sha256
import json
import math
from pathlib import Path

import numpy as np
from PIL import Image
import yaml


def registered_map(directory, registration):
    directory = Path(directory)
    if not directory.is_absolute():
        raise ValueError('Use an absolute map directory')

    def checked(name, expected):
        path = directory / name
        if Path(name).name != name or sha256(path.read_bytes()).hexdigest() != expected:
            raise ValueError('Map registration file/hash mismatch: ' + name)
        return path

    metadata = yaml.safe_load(checked(registration['map_yaml'], registration['map_yaml_sha256']).read_text())
    image = np.asarray(Image.open(checked(metadata['image'], registration['image_sha256'])).convert('L'))
    validation = json.loads(checked(registration['validation'], registration['validation_sha256']).read_text())
    transform = np.asarray(registration['map_from_world_xyyaw'], float)
    offset = np.asarray(registration['drive_axle_offset_base_m'], float)
    if (transform.shape != (3,) or offset.shape != (2,) or not np.isfinite(transform).all()
            or not np.isfinite(offset).all() or not validation['all_checks_passed']
            or not np.allclose(validation['map_from_world'], transform, atol=1e-12)
            or not np.allclose(metadata['origin'][:2], validation['origin_world_m'], atol=1e-12)
            or metadata['origin'][2] != 0 or metadata['resolution'] != validation['resolution_m']
            or list(image.shape[::-1]) != validation['size_px']):
        raise ValueError('Inconsistent explicit world/map registration')
    for check in validation['checks'].values():
        x, y = check['xy_world_m']
        c, s = math.cos(transform[2]), math.sin(transform[2])
        xy = np.array([c*x-s*y, s*x+c*y]) + transform[:2]
        col, bottom = np.floor((xy-np.asarray(metadata['origin'][:2])) / metadata['resolution']).astype(int)
        row = image.shape[0]-1-bottom
        if (not check['passed'] or not 0 <= row < image.shape[0] or not 0 <= col < image.shape[1]
                or int(image[row, col]) != check['expected']):
            raise ValueError('Saved world/map raster anchor disagrees with map')
    return metadata, image, transform, offset


def axle_sample(scene, map_from_world, offset, previous=None):
    transform = np.asarray(scene['world_transforms']['base'], float)
    sim = float(scene['simulation_time_s'])
    source = float(scene['wall_time_unix'])
    if (transform.shape != (4, 4) or not np.isfinite(transform).all()
            or not np.allclose(transform[3], [0, 0, 0, 1], atol=1e-6)
            or not np.allclose(transform[:3, :3].T @ transform[:3, :3], np.eye(3), atol=1e-4)
            or abs(np.linalg.det(transform[:3, :3])-1) > 1e-4
            or not math.isfinite(sim) or sim < 0 or not math.isfinite(source) or source <= 0):
        raise ValueError('Invalid simulator base transform or original timestamps')
    if previous is not None:
        if source < previous['source_wall_time_unix'] or sim < previous['simulation_time_s']:
            raise ValueError('Simulator source time moved backwards; restart localization for the new session')
        if source == previous['source_wall_time_unix'] or sim == previous['simulation_time_s']:
            return None
    mx, my, angle = map_from_world
    c, s = math.cos(angle), math.sin(angle)
    rotation = np.array([[c, -s], [s, c]])
    axle_world = transform[:2, 3] + transform[:2, :2] @ offset
    xy = rotation @ axle_world + [mx, my]
    yaw = math.atan2(transform[1, 0], transform[0, 0]) + angle
    yaw = math.atan2(math.sin(yaw), math.cos(yaw))
    velocity = np.zeros(3)
    if previous is not None and 0 < sim - previous['simulation_time_s'] <= .5:
        delta = (xy-np.asarray(previous['axle_xy_map_m'])) / (sim-previous['simulation_time_s'])
        velocity[:2] = np.array([[math.cos(yaw), math.sin(yaw)], [-math.sin(yaw), math.cos(yaw)]]) @ delta
        dyaw = yaw-previous['yaw_map_rad']
        velocity[2] = math.atan2(math.sin(dyaw), math.cos(dyaw)) / (sim-previous['simulation_time_s'])
    return dict(source_wall_time_unix=source, simulation_time_s=sim,
                axle_xy_map_m=xy.tolist(), base_xy_world_m=transform[:2, 3].tolist(),
                yaw_map_rad=yaw, body_twist_per_sim_second=velocity.tolist())
