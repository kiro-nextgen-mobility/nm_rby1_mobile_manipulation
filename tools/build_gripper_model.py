"""Build a dependency-light, visual-only DG-3F-B USD from licensed URDF/STL.

Finger coordinates are baked from the project visual ready-pose configuration.
No physics, collision, actuator or calibrated grasp/TCP frame is introduced.
"""
import json
import math
from pathlib import Path
import struct
import xml.etree.ElementTree as ET

import numpy as np

from tools.context import PROJECT_ROOT

ASSET_DIR = PROJECT_ROOT / 'assets/grippers/dg3f_b'
SOURCE_COMMIT = 'ba1de39026b59b6e009479da2bcbbc08c5d54643'


def origin(element):
    transform = np.eye(4)
    if element is None:
        return transform
    r, p, y = map(float, element.get('rpy', '0 0 0').split())
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    transform[:3, :3] = [[cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr],
                            [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr],
                            [-sp, cp*sr, cp*cr]]
    transform[:3, 3] = list(map(float, element.get('xyz', '0 0 0').split()))
    return transform


def joint_motion(joint, positions):
    transform = np.eye(4)
    if joint.get('type') == 'fixed':
        return transform
    angle = math.radians(positions[joint.get('name')])
    if not math.isfinite(angle):
        raise ValueError('Finger angles must be finite')
    axis = np.array(list(map(float, joint.find('axis').get('xyz').split())))
    axis /= np.linalg.norm(axis)
    x, y, z = axis
    cross = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    transform[:3, :3] = np.eye(3) + math.sin(angle)*cross + (1-math.cos(angle))*(cross@cross)
    return transform


def stl_points(path):
    data = path.read_bytes()
    count = struct.unpack_from('<I', data, 80)[0]
    if len(data) != 84 + count * 50:
        raise ValueError(f'Expected binary STL: {path}')
    points = np.empty((count * 3, 3))
    for index in range(count):
        points[index*3:index*3+3] = np.array(struct.unpack_from('<12f', data, 84+50*index)[3:]).reshape(3, 3)
    return points


def build():
    robot = ET.parse(ASSET_DIR / 'source/urdf/dg3f_b.urdf').getroot()
    links = {link.get('name'): link for link in robot.findall('link')}
    joints = robot.findall('joint')
    posture = json.loads((ASSET_DIR / 'ready_pose.json').read_text())
    positions = posture['joint_positions_deg']
    if set(positions) != {j.get('name') for j in joints if j.get('type') != 'fixed'}:
        raise ValueError('Ready posture must define every movable finger joint exactly once')
    child_names = {joint.find('child').get('link') for joint in joints}
    roots = set(links) - child_names
    if len(roots) != 1:
        raise ValueError('URDF must have one root')
    frames = {roots.pop(): np.eye(4)}
    pending = list(joints)
    while pending:
        progressed = False
        for joint in pending[:]:
            parent = joint.find('parent').get('link')
            if parent in frames:
                frames[joint.find('child').get('link')] = frames[parent] @ origin(joint.find('origin')) @ joint_motion(joint, positions)
                pending.remove(joint)
                progressed = True
        if not progressed:
            raise ValueError('Disconnected or cyclic URDF')
    colors = {m.get('name'): list(map(float, m.find('color').get('rgba').split()))[:3]
              for m in robot.findall('material')}
    lines = ['#usda 1.0', '(defaultPrim = "DG3FB"', 'metersPerUnit = 1', 'upAxis = "Z")',
             'def Xform "DG3FB" {', '    custom string modelMode = "visual_only_fixed_fingers"']
    bounds = []
    triangle_count = 0
    for name, link in links.items():
        for visual_index, visual in enumerate(link.findall('visual')):
            mesh = visual.find('geometry/mesh')
            path = ASSET_DIR / 'source' / mesh.get('filename').split('package://dg3f_b_description/')[1]
            points = stl_points(path) * np.array(list(map(float, mesh.get('scale', '1 1 1').split())))
            transform = frames[name] @ origin(visual.find('origin'))
            points = points @ transform[:3, :3].T + transform[:3, 3]
            bounds.extend([points.min(axis=0), points.max(axis=0)])
            count = len(points) // 3
            triangle_count += count
            color = colors[visual.find('material').get('name')]
            point_text = ','.join('(%s)' % ','.join(f'{v:.9g}' for v in point) for point in points)
            lines.extend([f'    def Mesh "{name}_{visual_index}" {{',
                          '        uniform token subdivisionScheme = "none"',
                          '        bool doubleSided = true',
                          '        color3f[] primvars:displayColor = [(%s)]' % ','.join(map(str, color)),
                          '        int[] faceVertexCounts = [%s]' % ','.join(['3']*count),
                          '        int[] faceVertexIndices = [%s]' % ','.join(map(str, range(len(points)))),
                          f'        point3f[] points = [{point_text}]', '    }'])
    lines.append('}')
    output = ASSET_DIR / 'dg3f_b.usda'
    output.write_text('\n'.join(lines)+'\n')
    bounds = np.array(bounds)
    report = {'source_repository': 'https://github.com/tesollodelto/dg3f_b_ros2',
              'source_commit': SOURCE_COMMIT, 'mode': 'visual_only_fixed_fingers',
              'mesh_count': sum(len(l.findall('visual')) for l in links.values()),
              'triangle_count': triangle_count, 'bounds_m': [bounds.min(axis=0).tolist(), bounds.max(axis=0).tolist()],
              'posture_name': posture['name'], 'finger_joint_positions_deg': positions, 'collision_enabled': False, 'added_mass_kg': 0.0}
    (ASSET_DIR / 'model_manifest.json').write_text(json.dumps(report, indent=2)+'\n')
    return report


if __name__ == '__main__':
    print(json.dumps(build(), indent=2))
