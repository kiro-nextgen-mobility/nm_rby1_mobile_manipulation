"""Isolate short-task geometry and retiming from the periodic SDK sender."""

from concurrent.futures import ProcessPoolExecutor, TimeoutError
from multiprocessing import get_context
import time
from types import SimpleNamespace

import numpy as np

from tools.unified_motion import motion_fingerprint, timed_motion


_LINKS = ['base', 'ee_right', 'link_torso_5']


def _initialize(urdf):
    import rby1_sdk as rby

    global _dynamics
    model = rby.dynamics.load_robot_from_urdf_data(urdf, 'base')
    _dynamics = rby.dynamics.Robot_24(model)


def _frames(dynamics, state, q):
    state.set_q(q)
    dynamics.compute_forward_kinematics(state)
    return np.asarray([dynamics.compute_transformation(state, 0, i) for i in (1, 2)])


def _model_frames(names, samples):
    state = _dynamics.make_state(_LINKS, names)
    return np.asarray([_frames(_dynamics, state, q) for q in samples])


def _planner(inputs, names):
    from tools.physical_pick_place import Manipulator

    planner = Manipulator.__new__(Manipulator)
    vars(planner).update(inputs)
    planner.sdk = SimpleNamespace(**planner.sdk)
    planner.d = _dynamics
    planner.ds = _dynamics.make_state(_LINKS, names)
    return planner


def _plan(inputs, names, detection, candidate, pregrasp):
    from tools.yellow_can_trial import make_plan

    return make_plan(_planner(inputs, names), detection, frozen=candidate,
                     already_pregrasp=True, measured_pregrasp=pregrasp)


def _retime(inputs, names, points):
    return timed_motion(_planner(inputs, names), points)


class ShortMotionPreparation:
    """One compute-only process. Only the owner checks live state and sends."""

    def __init__(self, sdk, probe_q):
        self.names = list(sdk.model.robot_joint_names)
        self.pending = {}
        self.timing_index = 0
        self.pool = ProcessPoolExecutor(max_workers=1, mp_context=get_context('spawn'),
                                        initializer=_initialize,
                                        initargs=(sdk.robot.get_robot_model(),))
        try:
            self.verify_model(sdk, np.asarray(sdk.initial.position), probe_q)
        except BaseException:
            self.close()
            raise

    def verify_model(self, sdk, q, probe_q):
        samples = [q, probe_q]
        actual = self.pool.submit(_model_frames, self.names, samples).result(timeout=15.)
        dynamics = sdk.dynamics
        state = dynamics.make_state(_LINKS, self.names)
        expected = np.asarray([_frames(dynamics, state, sample) for sample in samples])
        if not np.allclose(actual, expected, rtol=0., atol=1e-9):
            raise RuntimeError('Short-task planning model differs from the live SDK model')

    def close(self):
        self.pool.shutdown(cancel_futures=True)

    def _inputs(self, m, q):
        return dict(q=q.copy(), B=m.B.copy(), tool=m.tool.copy(), lo=m.lo.copy(), hi=m.hi.copy(),
                    ti=list(m.ti), ai=list(m.ai), ix=list(m.ix), out=m.out,
                    speed_profile=m.speed_profile.copy(),
                    torso_posture_limits_deg=m.torso_posture_limits_deg,
                    fast_ready_return_search=m.fast_ready_return_search,
                    ready_return_schedule_candidates=getattr(m, 'ready_return_schedule_candidates', ()),
                    sdk=dict(_model_velocity_limits=m.sdk._model_velocity_limits.copy(),
                             _model_acceleration_limits=m.sdk._model_acceleration_limits.copy()))

    def _wait(self, m, future):
        deadline = time.monotonic() + 30.
        while not future.done():
            m.check()
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise RuntimeError('Short-task trajectory preparation timed out')
            try:
                return future.result(timeout=min(.01, remaining))
            except TimeoutError:
                if future.done():
                    break
        return future.result()

    def plan(self, m, detection, candidate, pregrasp):
        future = self.pool.submit(_plan, self._inputs(m, m.q), self.names,
                                  detection, candidate, pregrasp.copy())
        result = self._wait(m, future)
        m.check()
        return result

    def _submit_timing(self, m, phase, points, start, index):
        inputs = self._inputs(m, start)
        inputs.update(phase=phase, _timing_geometry_count=index)
        return self.pool.submit(_retime, inputs, self.names, np.asarray(points).copy())

    def queue_timings(self, m, phases):
        start = m.q
        for phase, points in phases:
            index = self.timing_index
            self.timing_index += 1
            key = motion_fingerprint(m, points, start=start)
            self.pending[phase] = (key, index, self._submit_timing(m, phase, points, start, index))
            start = points[-1]

    def prepare_timing(self, m, phase, points, start):
        index = self.timing_index
        self.timing_index += 1
        key = motion_fingerprint(m, points, start=start)
        future = self._submit_timing(m, phase, points, start, index)
        self.pending[phase] = (key, index, future)
        return self._wait(m, future)

    def timing(self, m, phase, points):
        prepared = self.pending.pop(phase, None)
        if prepared is None:
            # Continuous tasks also construct paths after reaching a station.
            # Keep their FK/retiming in this existing compute-only worker.
            index = self.timing_index
            self.timing_index += 1
            future = self._submit_timing(m, phase, points, m.q, index)
            return self._wait(m, future)
        key, index, future = prepared
        if key != motion_fingerprint(m, points):
            # A changed start, base or limits require a fresh computation.
            future.cancel()
            future = self._submit_timing(m, phase, points, m.q, index)
        return self._wait(m, future)
