"""Pure bookkeeping for existing PhysX robot/pantry contact events."""
import time


def update_furniture_contacts(state, actors, points, *, monotonic=None, wall=None):
    """Retain distinct body pairs and cumulative starts, including brief contacts."""
    root = state.get('robot_path', '')
    if not root:
        return
    robot = next((a for a in actors if a.startswith(root+'/')), None)
    environment = next((a for a in actors if a.startswith(
        ('/World/Pantry/', '/World/PantryTwoTables/Collisions/',
         '/World/PantrySinkStation/Basket/', '/World/PantrySinkStation/SinkContact/',
         '/World/PantrySinkStation/ShelfD455/', '/World/PantryCartStation/WallD455/'))), None)
    if robot is None or environment is None:
        return
    cache = state.setdefault('full_body_furniture_contacts', {})
    key = (robot, environment)
    if not points:
        cache.pop(key, None)
        return
    now = time.monotonic() if monotonic is None else monotonic
    stamp = time.time() if wall is None else wall
    previous = cache.get(key)
    if previous is None or now-previous['last_monotonic_s'] >= .2:
        sequence = state.get('full_body_furniture_contact_event_count', 0)+1
        state['full_body_furniture_contact_event_count'] = sequence
        events = state.setdefault('full_body_furniture_recent_events', [])
        events.append(dict(sequence=sequence, wall_time_unix=stamp,
                           robot_body=robot, environment_body=environment))
        del events[:-32]
    cache[key] = dict(robot_body=robot, environment_body=environment,
                      points=int(points), last_monotonic_s=now)


def furniture_contact_payload(state, *, monotonic=None):
    now = time.monotonic() if monotonic is None else monotonic
    return dict(
        full_body_furniture_contacts=[dict(row) for row in
            state.get('full_body_furniture_contacts', {}).values()
            if now-row['last_monotonic_s'] < .2],
        full_body_furniture_contact_event_count=state.get(
            'full_body_furniture_contact_event_count', 0),
        full_body_furniture_recent_events=list(state.get(
            'full_body_furniture_recent_events', [])),
        full_body_furniture_monitor=dict(
            scope='all_robot_rigid_bodies_vs_pantry_furniture',
            monitored_body_count=len(state.get('monitored_bodies', []))),
    )
