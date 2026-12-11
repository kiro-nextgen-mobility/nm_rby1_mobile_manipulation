"""Check authored basket placement against the native sink mesh, without robot commands.

This is scene geometry QA only. Native geometry is never a perception target.
The entire basket envelope must be empty of sink surfaces, and its underside
must lie near the actual basin floor rather than float above it.
"""
import argparse
import json
from pathlib import Path

import numpy as np
from pxr import Usd, UsdGeom

from tools.context import PROJECT_ROOT


def sink_triangles():
    stage = Usd.Stage.Open(str(PROJECT_ROOT / 'vendor/rby1-sim-isaac/assets/research_environment/pantry/scene.usd'))
    path = '/World/Pantry/Furnishings/lightwheel_Sink054/Asset/Sink054/Visuals/Sink054_Body001'
    prim = stage.GetPrimAtPath(path)
    if not prim:
        raise ValueError('Native sink body is missing')
    mesh = UsdGeom.Mesh(prim)
    pose = np.array(UsdGeom.XformCache(0).GetLocalToWorldTransform(prim)).T
    vertices = np.array(mesh.GetPointsAttr().Get()) @ pose[:3, :3].T + pose[:3, 3]
    indices = np.array(mesh.GetFaceVertexIndicesAttr().Get())
    triangles = []
    start = 0
    for count in mesh.GetFaceVertexCountsAttr().Get():
        face = indices[start:start + count]
        start += count
        for j in range(1, count - 1):
            triangles.append(vertices[face[[0, j, j + 1]]])
    return np.array(triangles), path


def overlapping_triangles(triangles, lo, hi):
    """Triangle/axis-aligned box SAT, including triangle edge cross products."""
    t = triangles[np.all(triangles.max(1) > lo, axis=1) & np.all(triangles.min(1) < hi, axis=1)]
    if not len(t):
        return 0
    t = t - (lo + hi) / 2
    half = (hi - lo) / 2
    edges = np.roll(t, -1, axis=1) - t
    axes = [np.cross(edges[:, 0], edges[:, 1])]
    axes += [np.cross(edges[:, i], unit) for i in range(3) for unit in np.eye(3)]
    hit = np.ones(len(t), dtype=bool)
    for axis in axes:
        projection = np.einsum('tvi,ti->tv', t, axis)
        radius = np.abs(axis) @ half
        hit &= (projection.min(1) <= radius + 1e-10) & (projection.max(1) >= -radius - 1e-10)
    return int(hit.sum())


def basin_support_heights(triangles, lo_xy, hi_xy):
    heights = []
    for x in np.linspace(lo_xy[0], hi_xy[0], 11):
        for y in np.linspace(lo_xy[1], hi_xy[1], 11):
            point = np.array([x, y])
            t = triangles[np.all(triangles[:, :, :2].min(1) <= point, axis=1)
                          & np.all(triangles[:, :, :2].max(1) >= point, axis=1)]
            a = t[:, 0]; b = t[:, 1] - a; c = t[:, 2] - a
            denominator = b[:, 0] * c[:, 1] - b[:, 1] * c[:, 0]
            good = abs(denominator) > 1e-12
            delta = point - a[:, :2]
            u = np.divide(delta[:, 0] * c[:, 1] - delta[:, 1] * c[:, 0], denominator,
                          out=np.zeros(len(t)), where=good)
            v = np.divide(b[:, 0] * delta[:, 1] - b[:, 1] * delta[:, 0], denominator,
                          out=np.zeros(len(t)), where=good)
            z = a[:, 2] + u * b[:, 2] + v * c[:, 2]
            hit = good & (u >= -1e-9) & (v >= -1e-9) & (u + v <= 1 + 1e-9)
            if not hit.any():
                raise ValueError('Basket footprint extends beyond the native sink')
            heights.append(float(z[hit].max()))
    return np.array(heights)


def audit(config):
    basket = config['basket']
    xy = np.array(basket['center_xy_m']); size = np.array(basket['size_m'])
    bottom = basket['bottom_m']
    # Include the visual rim, which extends beyond the five contact boxes.
    lo = np.r_[xy - size[:2] / 2 - .0085, bottom]
    hi = np.r_[xy + size[:2] / 2 + .0085, bottom + size[2] + .007]
    triangles, path = sink_triangles()
    scene = Usd.Stage.Open(str(PROJECT_ROOT / 'vendor/rby1-sim-isaac/assets/research_environment/pantry/scene.usd'))
    # Respect the same replaced visual assets as the live station mount.
    for removed in config['remove_prims']:
        prim = scene.GetPrimAtPath(removed)
        if prim:
            prim.SetActive(False)
    cache = UsdGeom.BBoxCache(0, ['default', 'render'])
    visible_obstructions = []
    for prim in scene.Traverse():
        if str(prim.GetPath()) == path or not (prim.IsA(UsdGeom.Mesh) or prim.IsA(UsdGeom.Cube)):
            continue
        if UsdGeom.Imageable(prim).ComputeVisibility() == 'invisible':
            continue
        bounds = cache.ComputeWorldBound(prim).ComputeAlignedRange()
        if np.all(np.array(bounds.GetMax()) > lo) and np.all(np.array(bounds.GetMin()) < hi):
            visible_obstructions.append(str(prim.GetPath()))
    intersections = overlapping_triangles(triangles, lo, hi)
    # Near the floor a curved basin supports the basket; above that, require
    # another 10 mm of horizontal room around its complete visual envelope.
    padded_intersections = overlapping_triangles(triangles, lo + [-.01, -.01, .02], hi + [.01, .01, 0])
    floor = basin_support_heights(triangles, xy - size[:2] / 2, xy + size[:2] / 2)
    gap = bottom - float(floor.max())
    return dict(passed=intersections == 0 and padded_intersections == 0 and 0 <= gap <= .005 and not visible_obstructions,
                native_mesh=path, native_triangle_count=len(triangles),
                basket_visual_envelope_m=[lo.tolist(), hi.tolist()],
                intersecting_sink_triangles=intersections,
                interfering_visible_scene_prims=visible_obstructions,
                horizontal_10mm_clearance_intersections_above_floor=padded_intersections,
                basin_floor_height_range_m=[float(floor.min()), float(floor.max())],
                nearest_support_gap_m=gap, support_samples=len(floor),
                robot_commands_enabled=False, manipulation_revalidated=False)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, default=PROJECT_ROOT / 'assets/scenes/pantry/scenarios/03_sink_fruit_station.json')
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    result = audit(json.loads(args.config.read_text()))
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(result, indent=2) + '\n')
    print(json.dumps(result, indent=2))
    raise SystemExit(0 if result['passed'] else 1)
