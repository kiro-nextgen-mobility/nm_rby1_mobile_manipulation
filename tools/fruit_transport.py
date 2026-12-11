"""Prepare fruit transport on isolated model states, never a second command stream."""
import copy
import time
from types import SimpleNamespace
import numpy as np
from scipy.spatial.transform import Rotation
from tools.unified_motion import motion_fingerprint, timed_motion


def planning_copy(m, start, out):
    """The model is immutable; every FK/collision state and SDK limit is private."""
    planner = copy.copy(m)
    for name in ('B', 'tool', 'lo', 'hi', 'torso_xy_reference'):
        if hasattr(m, name):setattr(planner, name, np.array(getattr(m, name)).copy())
    planner.q = np.array(start).copy()
    planner.speed_profile = copy.deepcopy(m.speed_profile)
    planner.sdk = SimpleNamespace(
        model=SimpleNamespace(robot_joint_names=list(m.sdk.model.robot_joint_names)),
        _model_velocity_limits=np.array(m.sdk._model_velocity_limits).copy(),
        _model_acceleration_limits=np.array(m.sdk._model_acceleration_limits).copy())
    planner.ds = m.d.make_state(['base', 'ee_right', 'link_torso_5'], planner.sdk.model.robot_joint_names)
    planner.ds.set_q(planner.q)
    guard = copy.copy(m.work_table_guard)
    guard._state = m.d.make_state(guard._links, planner.sdk.model.robot_joint_names)
    for name in ('_boxes', '_hand_hulls', '_open_hulls', '_tool', '_left_tool'):
        setattr(guard, name, copy.deepcopy(getattr(guard, name)))
    # A later hand-posture calculation must not mutate the live guard's cache.
    guard._geometry = None
    planner.work_table_guard = guard
    planner.out = out
    out.mkdir(parents=True, exist_ok=True)
    planner.phase = 'PREPARE_TRANSFER_' + m.object_id.upper()
    planner.prepared_motion_timings = {}
    return planner


def select_transfer(m, lift, start, choices, preferred=None):
    """Connect a complete path, preferring the branch checked during approach."""
    ordered = sorted(choices, key=lambda row: (
        float(Rotation.from_matrix(row[2][:3, :3] @ lift[:3, :3].T).magnitude()),
        float(np.linalg.norm(row[1][m.ix] - start[m.ix]))))
    if preferred is not None:
        qpreferred = preferred['endpoint_q']
        ordered.sort(key=lambda row: not np.array_equal(row[1], qpreferred))
    errors = []
    for _, qend, above in ordered:
        try:
            path = m.cartesian(lift, above, start, torso_yaw=float(qend[m.ti[-1]]))
            from tools.remote_can_sequence import check_work_joint_path
            check_work_joint_path(m, path, start=start)
            closed = m.work_table_guard._hand_hulls
            try:
                m.work_table_guard.hand_posture()
                m.work_table_guard.check(m.B, path[-1])
            finally:m.work_table_guard._hand_hulls = closed
            return dict(path=path, above=above, endpoint_q=qend, rejections=errors)
        except RuntimeError as exc:errors.append(str(exc))
    raise RuntimeError('No fruit transfer path: ' + str(errors))


def nominal_transfer(m, plan, choices):
    """Probe full connections while the open hand approaches, before closure."""
    from tools.sink_fruit_task import arm_only_lift_plan
    started = time.time()
    grasp = plan['grasp']
    lift = grasp.copy();lift[2, 3] = max(grasp[2, 3] + .11, 1.09)
    try:
        up, _ = arm_only_lift_plan(m, grasp, lift, plan['descent'][-1])
        result = select_transfer(m, lift, up[-1], choices)
        result.update(started_wall_time_unix=started, finished_wall_time_unix=time.time())
        return result
    except RuntimeError as exc:
        # Contact-centering changes the actual grasp. Nominal failure cannot
        # authorize motion or suppress the exact measured-start preflight.
        return dict(error=str(exc), started_wall_time_unix=started, finished_wall_time_unix=time.time())


def prepare_transfer(m, lift, choices, nominal):
    """Retarget from the exact lift endpoint and retime while lifting is active."""
    started = time.time()
    prior = nominal.result()
    result = select_transfer(m, lift, m.q, choices, prior if 'endpoint_q' in prior else None)
    result['timing_key'] = motion_fingerprint(m, result['path'])
    result['timing'] = timed_motion(m, result['path'])
    result.update(started_wall_time_unix=started, finished_wall_time_unix=time.time(),
                  nominal_rejections=prior.get('rejections', []), nominal_error=prior.get('error'),
                  nominal_finished_wall_time_unix=prior['finished_wall_time_unix'])
    return result


def await_transfer(m, future, timeout_s=20.):
    """Keep live contact/furniture/stop checks if preparation overruns the lift."""
    start = time.monotonic()
    while not future.done():
        m.check();m.send(m.q)
        if time.monotonic() - start > timeout_s:raise RuntimeError('Fruit transport preparation timeout')
        time.sleep(.01)
    result = future.result()
    # Exact start, base, tool, profile and model limits must still match.
    if motion_fingerprint(m, result['path']) != result['timing_key']:
        raise RuntimeError('Fruit transport preparation became stale')
    m.check()
    m.prepared_motion_timings = {**getattr(m, 'prepared_motion_timings', {}),
                                 result['timing_key']:result['timing']}
    return result
