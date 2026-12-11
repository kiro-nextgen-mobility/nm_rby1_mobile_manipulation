"""Explicit render-only LdrColor capture to one shared-memory latest frame.

No sensor products, files of encoded images, physics, robot commands or clocks
are changed. The existing perspective viewport is the only render source.
"""
import ctypes
import hashlib
import json
import math
import mmap
import os
from pathlib import Path
import struct
import threading
import time

REQUEST = Path('/dev/shm/rby1_demo_capture_request.json')
STATE = Path('/dev/shm/rby1_demo_capture_state.json')
FRAME = Path('/dev/shm/rby1_demo_capture.rgba')
HEADER_SIZE = 128
HEADER = struct.Struct('<QQdIIIIQ')
CAMERA = '/OmniverseKit_Persp'


def fingerprint(session_id):
    return int.from_bytes(hashlib.sha256(session_id.encode()).digest()[:8], 'little')


def validate_request(data):
    if not isinstance(data, dict) or data.get('action') not in ('start', 'stop'):
        raise ValueError('Explicit start or stop capture request required')
    for name in ('id', 'session_id'):
        value = data.get(name)
        if not isinstance(value, str) or not value or len(value) > 128:
            raise ValueError(name + ' must be a nonempty string of at most128 characters')
    result = {name: data[name] for name in ('id', 'session_id', 'action')}
    if result['action'] == 'start':
        if any(isinstance(data.get(name), bool) or data.get(name) != value
               for name, value in (('width', 1920), ('height', 1080), ('fps', 15))):
            raise ValueError('Only the explicit native1920x1080 at15Hz capture is supported')
        result.update(width=1920, height=1080, fps=15)
    return result


def _owned_rgba(buffer, length):
    get_name = ctypes.pythonapi.PyCapsule_GetName
    get_name.restype, get_name.argtypes = ctypes.c_char_p, [ctypes.py_object]
    get_pointer = ctypes.pythonapi.PyCapsule_GetPointer
    get_pointer.restype = ctypes.c_void_p
    get_pointer.argtypes = [ctypes.py_object, ctypes.c_char_p]
    address = get_pointer(buffer, get_name(buffer))
    if not address:
        raise ValueError('Renderer returned a null capture buffer')
    return ctypes.string_at(address, length)


def _matrix(value):
    if value is None:
        return None
    values = list(value)
    if len(values) == 4 and all(hasattr(row, '__iter__') for row in values):
        rows = [list(row) for row in values]
        if any(len(row) != 4 for row in rows):
            raise ValueError('Renderer matrix must contain exactly16 values')
        result = [float(x) for row in rows for x in row]
    elif len(values) == 16:
        result = [float(x) for x in values]
    else:
        raise ValueError('Renderer matrix must contain exactly16 values')
    if not all(math.isfinite(x) for x in result):
        raise ValueError('Nonfinite renderer matrix')
    return result


class CaptureServer:
    def __init__(self, request_path=REQUEST, state_path=STATE, frame_path=FRAME):
        self.request_path, self.state_path, self.frame_path = map(Path, (request_path, state_path, frame_path))
        self.last_signature = None
        self.last_poll = self.last_schedule = self.last_state = -math.inf
        self.lock = threading.RLock()
        self.request = self.mapping = self.viewport = self.pending = None
        self.saved_viewport = None
        self.active = False
        self.sequence = self.frame_id = 0
        self.first_callback = self.last_callback = None
        self.actual = {}
        self.error = None

    def _emit(self, status):
        payload = dict(status=status, ready=status == 'recording',
            id=(self.request or {}).get('id'), session_id=(self.request or {}).get('session_id'),
            fingerprint=fingerprint(self.request['session_id']) if self.request else None,
            wall_time_unix=time.time(), first_callback_wall_time_unix=self.first_callback,
            last_callback_wall_time_unix=self.last_callback, frame_id=self.frame_id,
            mmap_path=str(self.frame_path), header_size=HEADER_SIZE,
            width=1920, height=1080, channels=4, pixel_format='rgba', fps=15,
            single_existing_viewport=True, sensor_products=False, error=self.error,
            actual_renderer=self.actual)
        temporary = self.state_path.with_suffix('.tmp.' + str(os.getpid()))
        temporary.write_text(json.dumps(payload, allow_nan=False))
        os.replace(temporary, self.state_path)
        self.last_state = time.monotonic()

    def _start(self, request):
        if self.active or self.pending is not None:
            raise ValueError('Capture session is busy; stop it explicitly before another start')
        from omni.kit.viewport.utility import get_active_viewport
        viewport = get_active_viewport()
        if viewport is None or str(viewport.camera_path) != CAMERA:
            raise ValueError('The existing perspective viewport must be active')
        self.request, self.viewport = request, viewport
        self.saved_viewport = dict(resolution=viewport.resolution,
            resolution_scale=viewport.resolution_scale,
            freeze_frame=viewport.freeze_frame, updates_enabled=viewport.updates_enabled)
        # These affect only the selected UI render texture, not sensor products.
        viewport.resolution_scale = 1.
        viewport.resolution = (1920, 1080)
        viewport.freeze_frame = False
        viewport.updates_enabled = True
        length = HEADER_SIZE + 1920 * 1080 * 4
        descriptor = os.open(self.frame_path, os.O_RDWR | os.O_CREAT | os.O_TRUNC, 0o666)
        try:
            os.fchmod(descriptor, 0o666)
            os.ftruncate(descriptor, length)
            self.mapping = mmap.mmap(descriptor, length, access=mmap.ACCESS_WRITE)
        finally:
            os.close(descriptor)
        self.mapping[:HEADER_SIZE] = bytes(HEADER_SIZE)
        self.sequence = self.frame_id = 0
        self.first_callback = self.last_callback = None
        self.last_renderer_frame = None
        self.error, self.actual = None, {}
        self.active = True
        self.started = time.monotonic()
        self.last_schedule = -math.inf
        self._emit('starting')

    def _restore(self):
        if self.viewport is not None and self.saved_viewport:
            for name, value in self.saved_viewport.items():
                if value is not None:
                    setattr(self.viewport, name, value)
        self.saved_viewport = None

    def _stop(self, request):
        if self.request is None or request['session_id'] != self.request['session_id']:
            raise ValueError('Stop must name the active capture session')
        with self.lock:
            self.active = False
            self.request = request
            if self.mapping is not None:
                self.mapping.close()
                self.mapping = None
        self._restore()
        self._emit('stopped')

    def _complete(self, token, delegate, buffer, length, width, height, byte_format):
        arrived = time.time()
        try:
            import omni.ui as ui
            with self.lock:
                if not self.active or self.request['session_id'] != token:
                    return
                if (int(width), int(height), int(length)) != (1920, 1080, 1920*1080*4):
                    raise ValueError('LdrColor callback dimensions/byte length differ from requested nativeRGBA')
                if byte_format != ui.TextureFormat.RGBA8_UNORM:
                    raise ValueError('LdrColor callback is not RGBA8_UNORM: ' + str(byte_format))
                # The capsule lifetime ends with this callback. Only owned bytes
                # are copied to shared memory; no capsule escapes to the host.
                data = _owned_rgba(buffer, int(length))
                number = delegate.frame_number
                number = int(number) if number is not None else None
                if number is not None and self.last_renderer_frame is not None and number <= self.last_renderer_frame:
                    raise ValueError('Renderer frame number did not advance')
                view, projection = _matrix(delegate.view), _matrix(delegate.projection)
                self.sequence += 1
                struct.pack_into('<Q', self.mapping, 0, self.sequence)  # odd: being written
                self.mapping[HEADER_SIZE:HEADER_SIZE+len(data)] = data
                self.frame_id += 1
                HEADER.pack_into(self.mapping, 0, self.sequence, self.frame_id, arrived,
                    width, height, 4, len(data), fingerprint(token))
                self.sequence += 1
                struct.pack_into('<Q', self.mapping, 0, self.sequence)  # even: complete
                self.first_callback = self.first_callback or arrived
                self.last_callback, self.last_renderer_frame = arrived, number
                self.actual = dict(frame_number=number, resolution=list(delegate.resolution or (width, height)),
                    view=view, projection=projection, matrix_storage='flat16_renderer_order',
                    viewport_handle=str(delegate.viewport_handle),
                    camera_path=str(self.viewport.camera_path), byte_format=str(byte_format),
                    published_wall_time_unix=time.time())
                if self.frame_id == 1 or time.monotonic()-self.last_state >= 1.:
                    self._emit('recording')
        except Exception as exception:
            self.error = str(exception)
            self.active = False
            self._emit('error')
        finally:
            if self.pending is not None and self.pending['token'] == token:
                self.pending = None

    def _schedule(self, now):
        from omni.kit.widget.viewport.capture import ByteCapture
        token = self.request['session_id']
        holder = {}
        def callback(*args):
            self._complete(token, holder['delegate'], *args)
        delegate = ByteCapture(callback, aov_name='LdrColor')
        holder['delegate'] = delegate
        self.pending = dict(token=token, delegate=delegate, started=now)
        self.last_schedule = now
        self.pending['handle'] = self.viewport.schedule_capture(delegate)

    def update(self, stage=None, now=None):
        now = time.monotonic() if now is None else float(now)
        try:
            if now-self.last_poll >= .1:
                self.last_poll = now
                try:
                    stat = self.request_path.stat()
                    signature = (stat.st_mtime_ns, stat.st_size, stat.st_ino)
                    if signature != self.last_signature:
                        self.last_signature = signature
                        if time.time()-stat.st_mtime > 30.:
                            raise ValueError('Stale capture request ignored')
                        if stat.st_size > 4096:
                            raise ValueError('Capture request exceeds4KiB')
                        request = validate_request(json.loads(self.request_path.read_text()))
                        if self.request is None or request['id'] != self.request['id']:
                            if request['action'] == 'start':
                                self._start(request)
                            else:
                                self._stop(request)
                except FileNotFoundError:
                    pass
            if not self.active:
                if self.saved_viewport:
                    self._restore()
                return
            if str(self.viewport.camera_path) != CAMERA:
                raise ValueError('Capture viewport camera changed away from perspective')
            if self.pending is not None:
                if now-self.pending['started'] > 1.:
                    raise ValueError('LdrColor callback timeout')
            elif now-self.last_schedule >= 1./15.:
                if tuple(map(int, self.viewport.resolution or ())) != (1920, 1080):
                    if now-self.started > 2.:
                        raise ValueError('Viewport texture resolution did not reach1920x1080')
                    return
                self._schedule(now)
        except Exception as exception:
            self.error = str(exception)
            self.active = False
            self._emit('error')


SERVER = CaptureServer()


def update(stage):
    SERVER.update(stage)
