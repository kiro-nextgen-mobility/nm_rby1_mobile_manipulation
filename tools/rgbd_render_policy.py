"""Renewable render-only camera lease for tasks using frozen RGB-D targets."""
from contextlib import contextmanager
import json,os,threading,time,uuid
from pathlib import Path
from rby1_mobile_manipulation.runtime import atomic_json

POLICY=Path('/dev/shm/rby1_rgbd_render_policy.json')
LIVE_WINDOW=Path('/dev/shm/rby1_rgbd_live_window.json')
_REMOTE_RENDER_CONTEXT = None

@contextmanager
def frozen_camera_rendering(output,preview_resolution=None,render_mode=None,*,recovery_deadline=None):
    if render_mode is None:
        from tools.task_speed_profile import load_profile
        render_mode=load_profile()['rgbd_render_mode']
    if render_mode not in ('pause','release'):raise ValueError('Unknown render resource mode')
    if os.environ.get('RBY1_GATEWAY_SOCKET'):
        with remote_render_lease(output, preview_resolution, render_mode, recovery_deadline=recovery_deadline):
            yield
        return
    output=Path(output);token='frozen-'+uuid.uuid4().hex;stop=threading.Event()
    def renew():
        live={}
        try:live=json.loads(LIVE_WINDOW.read_text())
        except (OSError,ValueError):pass
        live=live if live.get('expires_wall_time_unix',0)>time.time() and live.get('owner')==token else {}
        atomic_json(POLICY,dict(id=live.get('id',token),frozen_owner=token,release_render_products=render_mode=='release',active_camera_ids=[1,2,3,4] if live else [],expires_wall_time_unix=time.time()+10.,scene_poll_interval_wall_s=.025,reason='Task uses camera-frozen targets; physics and contact monitoring remain active',**({} if preview_resolution is None else dict(preview_resolution_wh=list(preview_resolution)))))
    def heartbeat():
        while not stop.wait(.5):renew()
    renew();thread=threading.Thread(target=heartbeat,daemon=True,name='frozen-rgbd-render-lease');thread.start()
    try:
        deadline=time.monotonic()+15.;acks=[]
        while time.monotonic()<deadline:
            acks=[]
            for camera_id in (1,2,3,4):
                try:ack=json.loads(Path(f'/dev/shm/rby1_rgbd_render_policy_camera{camera_id}.json').read_text())
                except (OSError,ValueError):break
                if ack.get('id')!=token or ack.get('render_enabled') is not False:break
                acks.append(ack)
            if len(acks)==4:break
            time.sleep(.05)
        if len(acks)!=4:raise RuntimeError('Frozen camera render suspension was not acknowledged')
        atomic_json(output/'camera_render_suspension.json',dict(acknowledged=acks,scope='RGB-D rendering only after semantic target freeze',physics_hz=500,gripper_force_hz=500))
        yield
    finally:
        stop.set();thread.join(timeout=3.)
        atomic_json(POLICY,dict(id=token+'-restore',active_camera_ids=[1,2,3,4],expires_wall_time_unix=time.time()+10.,reason='Task ended; live RGB-D rendering restored'))

@contextmanager
def remote_render_lease(output, preview_resolution, render_mode, *, recovery_deadline=None):
    global _REMOTE_RENDER_CONTEXT
    from tools.context import RUNTIME_DIR
    from tools.sim_gateway_client import gateway_call
    from tools.skill_stop import require_running

    token = str(uuid.uuid4())
    stop = threading.Event()
    failures = []
    expires_monotonic = 0.
    live_lock = threading.RLock()
    active = []

    def renew():
        nonlocal expires_monotonic
        expires_monotonic = time.monotonic()+10.
        with live_lock:
            camera_ids = list(active)
        request = dict(id=token, frozen_owner=token, active_camera_ids=camera_ids,
                       release_render_products=render_mode == 'release',
                       expires_wall_time_unix=time.time()+10., scene_poll_interval_wall_s=.025)
        if preview_resolution is not None:
            request['preview_resolution_wh'] = preview_resolution
        gateway_call('publish', channel='render', payload=request)

    def wait_for_ack(enabled, deadline):
        while time.monotonic() < deadline:
            if not enabled:
                require_running()
                if failures:
                    raise RuntimeError('Render lease renewal failed') from failures[0]
            remaining = deadline-time.monotonic()
            if remaining <= 0:
                break
            acks = gateway_call('acks', timeout_s=min(1., remaining), channel='render', id=token)
            for ack in acks:
                if ack.get('ok') is False:
                    raise RuntimeError(ack.get('error', 'Render request rejected'))
            accepted = [ack for ack in acks if ack.get('render_enabled') is enabled
                        and ack.get('render_product_released') is (not enabled and render_mode == 'release')]
            if {ack['camera_id'] for ack in accepted} == {1, 2, 3, 4} and time.monotonic() < deadline:
                return accepted
            time.sleep(min(.05, max(0., deadline-time.monotonic())))
        raise RuntimeError(f'Remote render acknowledgement timed out (enabled={enabled})')

    def heartbeat():
        try:
            while not stop.wait(.5):
                renew()
        except (OSError, ValueError, RuntimeError) as exc:
            failures.append(exc)
            Path(os.environ.get('RBY1_SKILL_STOP_PATH', RUNTIME_DIR/'stop_frozen_blend')).touch()

    require_running()
    if _REMOTE_RENDER_CONTEXT is not None:
        raise RuntimeError('A remote render owner is already active')
    _REMOTE_RENDER_CONTEXT = (active, live_lock, renew, wait_for_ack)
    try:
        renew()
    except BaseException:
        _REMOTE_RENDER_CONTEXT = None
        raise
    thread = threading.Thread(target=heartbeat, daemon=True)
    thread.start()
    failure = None
    try:
        acks = wait_for_ack(False, time.monotonic()+15.)
        atomic_json(Path(output)/'camera_render_suspension.json', dict(acknowledged=acks))
        yield
    except BaseException as exc:
        failure = exc
        raise
    finally:
        _REMOTE_RENDER_CONTEXT = None
        stop.set()
        deadline = recovery_deadline() if recovery_deadline is not None else None
        try:
            thread.join(timeout=2. if deadline is None else max(0., min(2., deadline-time.monotonic())))
            if thread.is_alive():
                raise RuntimeError('Render lease renewal did not stop')
            ack_deadline = max(expires_monotonic, time.monotonic())+6.
            if deadline is not None:
                ack_deadline = min(ack_deadline, deadline)
            restored = wait_for_ack(True, ack_deadline)
            atomic_json(Path(output)/'camera_render_restoration.json', dict(acknowledged=restored,
                        acknowledged_monotonic_s=time.monotonic(), acknowledged_wall_time_unix=time.time()))
            if failures:
                raise RuntimeError('Render lease renewal failed') from failures[0]
        except (OSError, ValueError, RuntimeError) as exc:
            if failure is None:
                raise
            failure.add_note(f'Render lease cleanup: {exc}')


@contextmanager
def live_camera_window():
    """Refresh observations between commands under the same render policy."""
    if os.environ.get('RBY1_GATEWAY_SOCKET'):
        if _REMOTE_RENDER_CONTEXT is None:
            raise RuntimeError('A remote live camera window requires its existing render owner')
        active, lock, renew, wait_for_ack = _REMOTE_RENDER_CONTEXT
        with lock: active[:] = [1, 2, 3, 4]
        renew()
        wait_for_ack(True, time.monotonic()+15.)
        try: yield
        finally:
            with lock: active[:] = []
            renew()
            wait_for_ack(False, time.monotonic()+15.)
        return
    try:owner=json.loads(POLICY.read_text()).get('frozen_owner')
    except (OSError,ValueError):owner=None
    if owner is None:
        yield
        return
    token='live-'+uuid.uuid4().hex;stop=threading.Event()
    def renew():atomic_json(LIVE_WINDOW,dict(id=token,owner=owner,expires_wall_time_unix=time.time()+10.))
    def heartbeat():
        while not stop.wait(2.):renew()
    renew();thread=threading.Thread(target=heartbeat,daemon=True);thread.start()
    try:
        deadline=time.monotonic()+15.
        while True:
            acks=[]
            for camera_id in (1,2,3,4):
                try:ack=json.loads(Path(f'/dev/shm/rby1_rgbd_render_policy_camera{camera_id}.json').read_text())
                except (OSError,ValueError):break
                if ack.get('id')!=token or ack.get('render_enabled') is not True:break
                acks.append(ack)
            if len(acks)==4:break
            if time.monotonic()>deadline:raise RuntimeError('Live RGB-D window was not acknowledged')
            time.sleep(.05)
        yield
    finally:
        stop.set();thread.join(timeout=3.)
        atomic_json(LIVE_WINDOW,dict(id=token,owner=owner,expires_wall_time_unix=0.))
