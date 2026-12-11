"""Render-only perspective viewer; never captures images or touches sensors/physics.

Atomically write /dev/shm/rby1_demo_view_request.json with id, eye_m, target_m,
optional focal_length_mm (8..200), duration_s (0..60 wall seconds), and
clean_viewport=true to hide only the floating force-controller UI window.
Optional presentation_mode=true/false invokes the native reversible fullscreen
UI action once for that new request. It never changes sensors or physics.
Zero duration cuts; positive duration smoothly interpolates the current view.
mode=follow retargets a bounded position/velocity filter without restarting a
quintic curve. It expires when requests stop. Legacy /tmp requests still work.
"""
import json
import math
import os
import time
from pathlib import Path

CAMERA_PATH = '/OmniverseKit_Persp'
REQUEST_PATH = '/dev/shm/rby1_demo_view_request.json'
STATE_PATH = '/dev/shm/rby1_demo_view_state.json'
LEGACY_REQUEST_PATH = '/tmp/rby1_demo_view_request.json'
LEGACY_STATE_PATH = '/tmp/rby1_demo_view_state.json'


def _number(value, name):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError(name + ' must be a finite number')
    return float(value)


def validate_request(data):
    if not isinstance(data, dict):
        raise ValueError('Request must be an object')
    identifier = data.get('id')
    if (isinstance(identifier, bool) or not isinstance(identifier, (str, int))
            or not str(identifier) or len(str(identifier)) > 128):
        raise ValueError('id must be a nonempty string or integer, at most 128 characters')
    result = {'id': identifier}
    for name in ('eye_m', 'target_m'):
        value = data.get(name)
        if not isinstance(value, (list, tuple)) or len(value) != 3:
            raise ValueError(name + ' must contain three coordinates')
        result[name] = [_number(x, name) for x in value]
        if max(map(abs, result[name])) > 15.:
            raise ValueError(name + ' is outside the +/-15 m viewer bounds')
    if math.dist(result['eye_m'], result['target_m']) < .05:
        raise ValueError('Camera eye and target must be at least 5 cm apart')
    result['duration_s'] = _number(data.get('duration_s', 0.), 'duration_s')
    if not 0. <= result['duration_s'] <= 60.:
        raise ValueError('duration_s must be between 0 and 60 wall seconds')
    if 'focal_length_mm' in data:
        result['focal_length_mm'] = _number(data['focal_length_mm'], 'focal_length_mm')
        if not 8. <= result['focal_length_mm'] <= 200.:
            raise ValueError('focal_length_mm must be between 8 and 200')
    if 'clean_viewport' in data:
        if not isinstance(data['clean_viewport'], bool):
            raise ValueError('clean_viewport must be a boolean')
        result['clean_viewport'] = data['clean_viewport']
    if 'presentation_mode' in data:
        if not isinstance(data['presentation_mode'], bool):
            raise ValueError('presentation_mode must be a boolean')
        result['presentation_mode'] = data['presentation_mode']
    result['mode'] = data.get('mode', 'transition')
    if result['mode'] not in ('transition', 'follow'):
        raise ValueError('mode must be transition or follow')
    if result['mode'] == 'follow':
        for name, default, minimum, maximum in (
                ('response_s', .7, .2, 2.), ('hold_s', 1., .3, 3.),
                ('maximum_speed_m_s', 1.4, .1, 2.),
                ('maximum_acceleration_m_s2', 1.4, .1, 3.)):
            result[name] = _number(data.get(name, default), name)
            if not minimum <= result[name] <= maximum:
                raise ValueError(name + ' outside viewer follow bounds')
    return result


def interpolate_view(start, end, progress):
    """Wall-time smoothstep; zero endpoint velocity and acceleration."""
    t = min(1., max(0., float(progress)))
    s = t*t*t*(10. + t*(-15. + 6.*t))
    view = {name: [a + s*(b-a) for a, b in zip(start[name], end[name])]
            for name in ('eye_m', 'target_m')}
    view['focal_length_mm'] = start['focal_length_mm'] + s*(end['focal_length_mm']-start['focal_length_mm'])
    return view


def _check_motion(start, end):
    # Linear eye/target interpolation must not make the viewing ray vanish.
    a = [t-e for t, e in zip(start['target_m'], start['eye_m'])]
    b = [t-e-x for t, e, x in zip(end['target_m'], end['eye_m'], a)]
    denominator = sum(x*x for x in b)
    s = min(1., max(0., -sum(x*y for x, y in zip(a, b))/denominator)) if denominator else 0.
    if math.sqrt(sum((x+s*y)**2 for x, y in zip(a, b))) < .05:
        raise ValueError('Smooth move crosses the camera target; use a static cut or waypoint')


def follow_step(current, velocity, end, dt, response_s=.7,
                maximum_speed_m_s=1.4, maximum_acceleration_m_s2=1.4):
    """Render-only critically damped target tracking with bounded translation.

    World-fixed camera offsets avoid yaw-induced orbiting during a base turn.
    Filter velocity is retained across follow requests; no easing clock resets.
    """
    dt = min(.15, max(0., float(dt)))
    result, next_velocity = {}, {}
    for name in ('eye_m', 'target_m'):
        position = current[name]
        old_velocity = velocity.get(name, [0., 0., 0.])
        error = [b-a for a, b in zip(position, end[name])]
        acceleration = [4.*d/response_s**2 - 4.*v/response_s
                        for d, v in zip(error, old_velocity)]
        norm = math.sqrt(sum(a*a for a in acceleration))
        scale = min(1., maximum_acceleration_m_s2/norm) if norm else 1.
        new_velocity = [v + a*scale*dt for v, a in zip(old_velocity, acceleration)]
        norm = math.sqrt(sum(v*v for v in new_velocity))
        scale = min(1., maximum_speed_m_s/norm) if norm else 1.
        new_velocity = [v*scale for v in new_velocity]
        result[name] = [p + v*dt for p, v in zip(position, new_velocity)]
        next_velocity[name] = new_velocity
    focal_delta = end['focal_length_mm']-current['focal_length_mm']
    result['focal_length_mm'] = current['focal_length_mm'] + max(-6.*dt, min(6.*dt, focal_delta))
    _check_motion(current, result)
    return result, next_velocity


def _read_view(stage, destination):
    from pxr import Gf, UsdGeom
    prim = stage.GetPrimAtPath(CAMERA_PATH)
    if not prim or not prim.IsA(UsdGeom.Camera):
        raise ValueError('Perspective viewport camera is unavailable')
    matrix = UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(0)
    eye = matrix.ExtractTranslation()
    forward = matrix.TransformDir(Gf.Vec3d(0., 0., -1.)).GetNormalized()
    distance = math.dist(destination['eye_m'], destination['target_m'])
    return {'eye_m': list(eye), 'target_m': list(eye + distance*forward),
            'focal_length_mm': float(UsdGeom.Camera(prim).GetFocalLengthAttr().Get())}


def _apply_view(stage, view):
    import numpy as np
    from pxr import UsdGeom
    from isaacsim.core.utils.viewports import set_camera_view
    from omni.kit.viewport.utility import get_active_viewport
    prim = stage.GetPrimAtPath(CAMERA_PATH)
    if not prim or not prim.IsA(UsdGeom.Camera):
        raise ValueError('Perspective viewport camera is unavailable')
    set_camera_view(eye=np.array(view['eye_m']), target=np.array(view['target_m']),
                    camera_prim_path=CAMERA_PATH)
    UsdGeom.Camera(prim).GetFocalLengthAttr().Set(view['focal_length_mm'])
    get_active_viewport().camera_path = CAMERA_PATH


def _clean_viewport():
    import omni.ui as ui
    window = ui.Workspace.get_window('External Force/Torque Controller')
    if window is None:
        return 'window_absent'
    window.visible = False
    return 'window_hidden'


def _presentation_mode(enabled):
    # Known native UI action saves/restores the workspace and fullscreen state.
    # Imported only for an explicit validated request inside the simulator.
    from omni.kit.ui.actions.actions import on_fullscreen
    on_fullscreen(enabled)
    return dict(requested=enabled,action='native_on_fullscreen',scope='viewport_ui_only')


class DemoViewer:
    def __init__(self, request_path=None, state_path=None,
                 read_view=_read_view, apply_view=_apply_view, clean_viewport=_clean_viewport,
                 presentation_mode=_presentation_mode):
        self.request_paths = ([Path(REQUEST_PATH), Path(LEGACY_REQUEST_PATH)]
                              if request_path is None else [Path(request_path)])
        self.state_paths = ([Path(STATE_PATH), Path(LEGACY_STATE_PATH)]
                            if state_path is None else [Path(state_path)])
        self.request_path, self.state_path = self.request_paths[0], self.state_paths[0]
        self.read_view, self.apply_view = read_view, apply_view
        self.clean_viewport = clean_viewport
        self.presentation_mode = presentation_mode
        self.last_poll = self.last_apply = -math.inf
        self.last_id = None
        self.last_request_mtime_ns = -1
        self.last_request_signatures = {}
        self.active = None

    def _emit(self, status, identifier, **details):
        if isinstance(identifier, bool) or not isinstance(identifier, (str, int)):
            identifier = None
        payload = dict(id=identifier, status=status, wall_time_unix=time.time(),
                       camera_prim_path=CAMERA_PATH, **details)
        for path in self.state_paths:
            temporary = path.with_suffix('.tmp')
            try:
                temporary.write_text(json.dumps(payload, allow_nan=False))
                os.replace(temporary, path)
            except (OSError, TypeError, ValueError):
                pass  # Viewer telemetry must not interrupt the simulation.

    def update(self, stage, now=None):
        now = time.monotonic() if now is None else float(now)
        if now-self.last_poll >= .1:
            self.last_poll = now
            candidates = []
            for path in self.request_paths:
                try:
                    stat = path.stat()
                    stamp = stat.st_mtime_ns
                    signature = (stamp, stat.st_size, stat.st_ino)
                    if (stamp >= self.last_request_mtime_ns
                            and signature != self.last_request_signatures.get(path)):
                        candidates.append((stamp, path))
                except FileNotFoundError:
                    pass
            if candidates:
                identifier = None
                try:
                    # Producer atomically replaces this file. Never rename or
                    # unlink it: host/container UIDs can differ in sticky shm.
                    # fstat ties the dedup timestamp to the opened inode even
                    # if another producer replacement occurs during the read.
                    _, selected = max(candidates, key=lambda item: item[0])
                    with selected.open() as stream:
                        stat = os.fstat(stream.fileno())
                        self.last_request_mtime_ns = max(self.last_request_mtime_ns, stat.st_mtime_ns)
                        self.last_request_signatures[selected] = (stat.st_mtime_ns, stat.st_size, stat.st_ino)
                        encoded = stream.read(65537)
                    if len(encoded) > 65536:
                        raise ValueError('Viewer request exceeds 64KiB')
                    data = json.loads(encoded)
                    identifier = data.get('id') if isinstance(data, dict) else None
                    request = validate_request(data)
                    if request['id'] != self.last_id:
                        continuing = (request['mode'] == 'follow' and self.active is not None
                                      and self.active['request']['mode'] == 'follow')
                        start = (self.active['current'] if continuing
                                 else self.read_view(stage, request))
                        end = {**request, 'focal_length_mm': request.get('focal_length_mm', start['focal_length_mm'])}
                        if request['duration_s'] or request['mode'] == 'follow':
                            _check_motion(start, end)
                        presentation = (self.presentation_mode(request['presentation_mode'])
                                        if 'presentation_mode' in request else None)
                        cleanup = self.clean_viewport() if request.get('clean_viewport') else None
                        velocity = self.active['velocity'] if continuing else {}
                        updated = self.active['updated'] if continuing else now
                        self.active = dict(request=request, start=start, end=end,
                                           started=now, cleanup=cleanup, presentation=presentation, current=start,
                                           velocity=velocity, updated=updated)
                        self.last_id = request['id']
                        self._emit('accepted', request['id'], request=request,
                                   clean_viewport_result=cleanup,presentation_mode_result=presentation)
                except Exception as error:
                    self._emit('error', identifier, error=str(error))
        if self.active is None or now-self.last_apply < 1./15.:
            return
        active = self.active
        request = active['request']
        if request['mode'] == 'follow':
            if now-active['started'] > request['hold_s']:
                self._emit('completed', request['id'], reason='follow_requests_expired',
                           view=active['current'])
                self.active = None
                return
            try:
                view, velocity = follow_step(active['current'], active['velocity'],
                    active['end'], now-active['updated'], request['response_s'],
                    request['maximum_speed_m_s'], request['maximum_acceleration_m_s2'])
                self.apply_view(stage, view)
                active.update(current=view, velocity=velocity, updated=now)
                self.last_apply = now
            except Exception as error:
                self._emit('error', request['id'], error=str(error))
                self.active = None
            return
        duration = request['duration_s']
        progress = min(1., (now-active['started'])/duration) if duration else 1.
        try:
            view = interpolate_view(active['start'], active['end'], progress)
            self.apply_view(stage, view)
            self.last_apply = now
            if progress >= 1.:
                self._emit('completed', request['id'], view=view,
                           elapsed_wall_s=now-active['started'], clean_viewport_result=active['cleanup'],
                           presentation_mode_result=active['presentation'])
                self.active = None
        except Exception as error:
            self._emit('error', request['id'], error=str(error))
            self.active = None


VIEWER = DemoViewer()
CAPTURE = None


def update(stage):
    global CAPTURE
    VIEWER.update(stage)
    # Explicit latest-frame capture requests use the existing UI viewport only.
    # No module loading or render work occurs until a capture request exists.
    if CAPTURE is None and Path('/dev/shm/rby1_demo_capture_request.json').exists():
        import runpy
        CAPTURE = runpy.run_path(str(Path(__file__).parent/'demo_capture.py'))
    if CAPTURE is not None:
        CAPTURE['update'](stage)
