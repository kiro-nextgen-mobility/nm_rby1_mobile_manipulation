"""Pure display geometry; a requested controller tail is never execution proof."""
import math

STYLES = {
    'nav2_global_plan': dict(color='#55dbed', label='Nav2 계획', dashed=False),
    'nav2_approach_continuation': dict(color='#baa3ff', label='Nav2 전환 전 연장', dashed=True),
    'whole_body_dock_preview': dict(color='#71e4b4', label='블렌딩 기준선 · 예정', dashed=True),
    'global_plan': dict(color='#55dbed', label='초기 주행 계획', dashed=False),
    'unsegmented_plan': dict(color='#9dafc7', label='미분리 계획 · 제어권 미확인', dashed=True),
}


def path_points(data):
    if 'poses' in data:
        values = [(p['x'], p['y']) for p in data['poses']]
    else:
        values = data.get('waypoints_world', [])
    points = [(float(p[0]), float(p[1])) for p in values]
    if not all(math.isfinite(v) for p in points for v in p):
        raise ValueError('Nonfinite display path')
    return points


def _section(points, kind, start, end):
    if kind not in STYLES or not 0 <= start <= end < len(points):
        raise ValueError('Invalid display path segment metadata')
    return dict(kind=kind, start_index=start, end_index=end,
                points=points[start:end+1], preview=kind=='whole_body_dock_preview',
                **STYLES[kind])


def display_path(data, legacy_gate=None):
    points = path_points(data)
    if len(points) < 2:
        return dict(points=points, segments=[], gate=None, source='empty')
    if data.get('segments'):
        segments = [_section(points, s['kind'], int(s['start_index']), int(s['end_index'])) for s in data['segments']]
        if segments[0]['start_index'] != 0 or segments[-1]['end_index'] != len(points)-1:
            raise ValueError('Segment metadata does not cover the requested path')
        if any(b['start_index'] != a['end_index'] for a, b in zip(segments, segments[1:])):
            raise ValueError('Segment metadata must share consecutive boundaries')
        gate = data.get('handoff_gate_xyyaw')
        index = data.get('handoff_gate_path_index')
        if gate is not None and (index is None or not 0 <= index < len(points)
                                 or math.dist(points[index], gate[:2]) > .001):
            raise ValueError('Handoff gate and path index disagree')
        return dict(points=points, segments=segments, gate=gate, source='explicit_segment_metadata')
    goal, end = data.get('goal_xyyaw'), data.get('continuation_goal_xyyaw')
    if goal is not None and end is not None and legacy_gate is not None:
        # Historical clients appended this exact .025 m straight tail. Verify
        # the complete suffix; never estimate planner ownership by proximity.
        length = math.dist(goal[:2], end[:2])
        count = max(1, math.ceil(length/.025))
        suffix = [(goal[0]+(end[0]-goal[0])*i/count,
                   goal[1]+(end[1]-goal[1])*i/count) for i in range(1, count+1)]
        planner_count = len(points)-count
        vx, vy = end[0]-goal[0], end[1]-goal[1]
        projection = ((legacy_gate[0]-goal[0])*vx+(legacy_gate[1]-goal[1])*vy)/max(length**2, 1e-12)
        projected = (goal[0]+projection*vx, goal[1]+projection*vy)
        if (planner_count >= 2 and 0. <= projection <= 1.
                and math.dist(projected, legacy_gate[:2]) < .001
                and all(math.dist(a, b) < 1e-5 for a, b in zip(points[planner_count:], suffix))):
            at = planner_count
            while at < len(points) and ((points[at][0]-goal[0])*vx+(points[at][1]-goal[1])*vy) < projection*length**2-1e-9:
                at += 1
            if at == len(points) or math.dist(points[at], legacy_gate[:2]) > 1e-6:
                points.insert(at, tuple(legacy_gate[:2]))
            segments = [_section(points, 'nav2_global_plan', 0, planner_count-1),
                        _section(points, 'nav2_approach_continuation', planner_count-1, at),
                        _section(points, 'whole_body_dock_preview', at, len(points)-1)]
            return dict(points=points, segments=segments, gate=list(legacy_gate),
                        source='verified_historical_straight_suffix_and_saved_station_gate')
    nav2 = data.get('source_backend') == 'nav2' or 'poses' in data
    kind = 'unsegmented_plan' if nav2 else 'global_plan'
    return dict(points=points, segments=[_section(points, kind, 0, len(points)-1)],
                gate=None, source='unsegmented_no_controller_ownership_claim')


def oriented_footprint(pose, bounds):
    x, y, yaw = map(float, pose)
    lo, hi = bounds
    c, s = math.cos(yaw), math.sin(yaw)
    return [(x+c*a-s*b, y+s*a+c*b) for a, b in
            [(lo[0], lo[1]), (hi[0], lo[1]), (hi[0], hi[1]), (lo[0], hi[1]), (lo[0], lo[1])]]


def axle_reference(pose, offset=(.228, 0.)):
    x, y, yaw = map(float, pose)
    c, s = math.cos(yaw), math.sin(yaw)
    return x+c*offset[0]-s*offset[1], y+s*offset[0]+c*offset[1]


def dashed_segments(points, dash_m=.10, gap_m=.07):
    """World-distance dash pattern, independent of waypoint density."""
    result, distance = [], 0.
    period = dash_m+gap_m
    for a, b in zip(points, points[1:]):
        length = math.dist(a, b)
        used = 0.
        while used < length-1e-10:
            phase = (distance+used) % period
            drawing = phase < dash_m-1e-10
            step = min(length-used, (dash_m if drawing else period)-phase)
            if step < 1e-10:
                step = min(length-used, 1e-9)
            if drawing:
                result.append(((a[0]+(b[0]-a[0])*used/length, a[1]+(b[1]-a[1])*used/length),
                               (a[0]+(b[0]-a[0])*(used+step)/length, a[1]+(b[1]-a[1])*(used+step)/length)))
            used += step
        distance += length
    return result
