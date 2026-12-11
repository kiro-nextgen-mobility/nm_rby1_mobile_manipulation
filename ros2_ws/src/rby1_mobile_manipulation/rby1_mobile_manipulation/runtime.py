"""Timing, goal input, exclusive command ownership and telemetry persistence."""
from contextlib import contextmanager
from dataclasses import dataclass
from pathlib import Path
import fcntl
import json
import os
import threading
import time
import numpy as np
from .adapters.isaac import IsaacScene
from .adapters.sdk import LocalSdk
from .core.controller import Stage1Controller
from .models import ControlOptions
from .core.pose_controller import PoseController
from .core.grasp_posture_controller import GraspPostureController
from .core.pose_policy import normalized_quaternion


@dataclass(frozen=True)
class RuntimeOptions:
    config_dir: str
    runtime_dir: str
    container_name: str = 'rby1-research-isaac61'
    torso_z: bool = True
    torso_yaw: bool = True
    fixed_base: bool = False
    resume_reference: bool = True
    goal_source: str = 'scene'
    orientation_control: bool = False
    adaptive_grasp: bool = False


def atomic_json(path, data):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_suffix('.tmp')
    temporary.write_text(json.dumps(data, indent=2) + '\n')
    os.replace(temporary, path)


@contextmanager
def command_lock(inherited_fd=None):
    # Same lock regardless of runtime directory: only one owner of localhost:50051.
    lock_path = Path(os.environ.get('XDG_RUNTIME_DIR', '/tmp')) / ('rby1-sdk-local-' + str(os.getuid()) + '.lock')
    if inherited_fd is not None:
        if not os.path.samestat(os.fstat(inherited_fd), lock_path.stat()):
            raise RuntimeError('Inherited SDK lock does not match the command lock')
        fcntl.flock(inherited_fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        yield inherited_fd
        return
    with lock_path.open('a') as handle:
        try:
            fcntl.flock(handle, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            raise RuntimeError('Another packaged RBY1 controller owns the local SDK stream') from exc
        try:
            yield handle.fileno()
        finally:
            fcntl.flock(handle, fcntl.LOCK_UN)


class ControllerRuntime:
    """All IO stays here; Stage1Controller.step is shared by CLI and ROS."""
    def __init__(self, options, scene_adapter=None, sdk_factory=None):
        if options.goal_source not in ('scene', 'ros'):
            raise ValueError('goal_source must be scene or ros')
        if options.torso_yaw and not options.torso_z:
            raise ValueError('torso_yaw requires torso_z')
        if options.adaptive_grasp and options.orientation_control:
            raise ValueError('adaptive_grasp and manual orientation_control are mutually exclusive')
        if options.orientation_control and options.goal_source != 'ros':
            raise ValueError('Stage 2 pose control requires goal_source=ros')
        self.options = options
        self.scene = scene_adapter or IsaacScene(options.container_name)
        self.sdk_factory = sdk_factory or LocalSdk
        self._stop = threading.Event()
        self._goal_lock = threading.Lock()
        self._goal = None
        self._goal_orientation = None

    def set_goal(self, position_xyz, frame_id='world', orientation_xyzw=None):
        if frame_id != 'world':
            raise ValueError('Goal frame_id must be world')
        point = np.asarray(position_xyz, dtype=float)
        if point.shape != (3,) or not np.all(np.isfinite(point)):
            raise ValueError('Goal must contain three finite position values')
        quaternion = normalized_quaternion(orientation_xyzw) if self.options.orientation_control else None
        with self._goal_lock:
            self._goal = point.copy()
            self._goal_orientation = quaternion

    def request_stop(self):
        self._stop.set()

    def _snapshot(self):
        data = self.scene.snapshot()
        if self.options.goal_source == 'ros':
            with self._goal_lock:
                goal = None if self._goal is None else self._goal.copy()
                quaternion = None if self._goal_orientation is None else self._goal_orientation.copy()
            if goal is None:
                return None
            visual_goal = dict(data['visual_goal'], world_position_m=goal.tolist())
            if quaternion is not None:
                visual_goal['orientation_xyzw'] = quaternion.tolist()
            data = dict(data, visual_goal=visual_goal)
        return data

    def run(self, stop_event=None, on_status=None):
        external_stop = stop_event if stop_event is not None else threading.Event()
        with command_lock():
            return self._run(external_stop, on_status)

    def _run(self, external_stop, on_status):
        run = Path(self.options.runtime_dir).expanduser().resolve()
        run.mkdir(parents=True, exist_ok=True)
        config_dir = Path(self.options.config_dir).expanduser().resolve()
        read = lambda name: json.loads((config_dir / name).read_text())
        cfg = read('live_blending_config.json')
        if self.options.orientation_control or self.options.adaptive_grasp:
            cfg.update(read('stage2_pose_config.json'))
        if self.options.adaptive_grasp:
            cfg.update(read('grasp_posture_config.json'))
        tool_config_path = config_dir / 'tool_frame.json'
        if tool_config_path.is_file():
            cfg['tool_frame'] = read('tool_frame.json')
        pose = read('default_pose.json')
        torso_ref = read('torso_z_reference.json')
        reference_path = run / 'continuous_reference.json'
        reference = json.loads(reference_path.read_text()) if self.options.resume_reference and reference_path.is_file() else None
        stop_file = run / 'stop_live_blend'
        stop_file.unlink(missing_ok=True)
        should_stop = lambda: self._stop.is_set() or external_stop.is_set() or stop_file.exists()
        sdk = None
        history = None
        reason = 'user_stop'
        status = {}
        def publish(value):
            value.setdefault('control_stage', 2 if (self.options.orientation_control or self.options.adaptive_grasp) else 1)
            atomic_json(run / 'live_blend_status.json', value)
            if history is not None:
                history.write(json.dumps(value) + '\n')
            if on_status is not None:
                on_status(dict(value))
        try:
            # ROS input waits for the first goal before opening an SDK stream.
            while not should_stop():
                scene = self._snapshot()
                if scene is not None:
                    break
                publish({'phase': 'WAITING_FOR_GOAL', 'wall_time_unix': time.time(), 'goal_source': 'ros'})
                self._stop.wait(.1)
            else:
                return
            sdk = self.sdk_factory(cfg)
            initial = sdk.initial
            controller_class = GraspPostureController if self.options.adaptive_grasp else PoseController if self.options.orientation_control else Stage1Controller
            core = controller_class(sdk.dynamics, sdk.model, initial, scene, cfg, pose, torso_ref,
                                    ControlOptions(self.options.torso_z, self.options.torso_yaw, self.options.fixed_base),
                                    reference=reference, now=time.monotonic(), wall_time=time.time())
            sdk.start()
            history = (run / 'live_blend_history.jsonl').open('a', buffering=1)
            previous_phase = None
            while not should_stop():
                now = time.monotonic()
                scene = self._snapshot()
                state = sdk.state()
                command = core.step(state.position, scene, now=now, wall_time=time.time())
                sdk.send(command)
                status = command.status
                status['goal_source'] = self.options.goal_source
                if status['phase'] != previous_phase:
                    print(f"{status['phase']}: rho={status['rho_m']:.3f}, error={status['position_error_m']:.4f}", flush=True)
                    previous_phase = status['phase']
                publish(status)
                self._stop.wait(max(0., .05 - (time.monotonic() - now)))
        except Exception as exc:
            reason = 'error: ' + str(exc)
            raise
        finally:
            cleanup_ok = True
            try:
                if sdk is not None:
                    sdk.close()
            except Exception as exc:
                cleanup_ok = False
                reason += '; cleanup_error: ' + str(exc)
                raise
            finally:
                status.update(phase='STOPPED' if cleanup_ok else 'STOP_FAILED', stop_reason=reason, wall_time_unix=time.time())
                publish(status)
                if history is not None:
                    history.close()
