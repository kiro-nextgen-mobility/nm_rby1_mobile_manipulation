"""Remote IO and preflight for the existing short-can launcher."""

from contextlib import contextmanager
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time

import numpy as np

from tools.context import PROJECT_ROOT, RUNTIME_DIR, SIMULATOR_CONTAINER
from tools.sim_gateway_client import gateway_call
from rby1_mobile_manipulation.adapters.sim_json import check_remote_state_age, read_sim_json, source_clock_bounds
from rby1_mobile_manipulation.runtime import atomic_json


def check_target_age(payload, calibration, log_path=None):
    wall, mono = time.time(), time.monotonic()
    lower, upper = source_clock_bounds(json.loads(calibration.read_text()), wall, mono)
    source = payload['source_wall_time_s']
    raw_age = wall - source
    limit = payload['max_age_s']
    youngest, oldest = raw_age + lower, raw_age + upper
    passed = math.isfinite(oldest) and 0 <= oldest <= limit
    if log_path is not None:
        atomic_json(log_path, dict(passed=passed, source_wall_time_unix=source,
                                  checked_wall_time_unix=wall, checked_monotonic_s=mono,
                                  raw_age_s=raw_age, lower_age_s=youngest, upper_age_s=oldest,
                                  max_age_s=limit, clock_offset_lower_s=lower, clock_offset_upper_s=upper))
    if not passed:
        raise RuntimeError('Frozen sensor timestamp is stale or ahead of the calibrated clock')


@contextmanager
def gateway_session(ros_python, env):
    with tempfile.TemporaryDirectory(prefix='rby1-gateway-') as directory:
        address = str(Path(directory)/'ros.sock')
        # The caller may build its ROS environment before the clock session starts.
        relay_env = dict(env, RBY1_SOURCE_CLOCK_CALIBRATION=os.environ['RBY1_SOURCE_CLOCK_CALIBRATION'])
        relay = subprocess.Popen([ros_python, '-m', 'tools.sim_gateway_relay', address],
                                 cwd=PROJECT_ROOT, env=relay_env)
        original = os.environ.get('RBY1_GATEWAY_SOCKET')
        os.environ['RBY1_GATEWAY_SOCKET'] = address
        try:
            deadline = time.monotonic()+10.
            while time.monotonic() < deadline:
                if relay.poll() is not None:
                    raise RuntimeError('ROS gateway relay exited')
                try:
                    if gateway_call('ready'):
                        break
                except OSError:
                    pass
                time.sleep(.1)
            else:
                raise RuntimeError('Gateway state or command endpoints unavailable')
            yield
        finally:
            if original is None:
                os.environ.pop('RBY1_GATEWAY_SOCKET', None)
            else:
                os.environ['RBY1_GATEWAY_SOCKET'] = original
            relay.terminate()
            try:
                relay.wait(timeout=3.)
            except subprocess.TimeoutExpired:
                relay.kill()
                relay.wait()


def wait_for_scene_clock(log_path, *, deadline=None, received_after=None):
    """Verify two fresh arrivals with an advancing simulation clock."""
    start = time.monotonic()
    deadline = start + .5 if deadline is None else deadline
    report = dict(passed=False, timeout_s=max(0., deadline-start), freshness_limit_s=.5,
                  received_after_monotonic_s=received_after, samples=[])
    previous = None
    sequence = None
    try:
        while (remaining := deadline - time.monotonic()) > 0:
            try:
                samples = gateway_call('scene_samples', timeout_s=remaining,
                                       after=sequence)
            except TimeoutError:
                break
            advanced = False
            for sample in samples:
                if sample['received_monotonic_s'] > deadline:
                    break
                sequence = sample['sequence']
                if received_after is not None and sample['received_monotonic_s'] <= received_after:
                    continue
                report['samples'].append(sample)
                sim_time = sample['simulation_time_s']
                if not math.isfinite(sim_time):
                    raise RuntimeError('Invalid simulation clock sample')
                if previous is not None and sim_time < previous['simulation_time_s']:
                    raise RuntimeError('Simulation clock moved backwards')
                try:
                    check_remote_state_age('scene_state', sample, .5)
                except RuntimeError as exc:
                    if received_after is None or 'telemetry stale' not in str(exc):
                        raise
                    # A queued pre-recovery publication cannot establish freshness.
                    report.setdefault('rejected_stale_samples', []).append(sample['sequence'])
                    previous = None
                    advanced = False
                    continue
                if (previous is not None and sim_time > previous['simulation_time_s']
                        and sample['source_wall_time_unix'] > previous['source_wall_time_unix']):
                    advanced = True
                previous = sample
            if advanced and time.monotonic() < deadline:
                report['passed'] = True
                return
            time.sleep(min(.02, max(0., deadline - time.monotonic())))
        raise RuntimeError('Simulation clock is not advancing')
    except Exception as exc:
        report['error'] = str(exc)
        raise
    finally:
        report['elapsed_s'] = time.monotonic() - start
        atomic_json(log_path, report)


def check_gateway(clock_log):
    from tools.scene import snapshot
    from tools.gripper import state

    if not gateway_call('ready'):
        raise RuntimeError('Gateway not ready for single-owner execution')
    wait_for_scene_clock(clock_log)
    scene = snapshot()
    for link in ('base', 'link_right_arm_6'):
        pose = np.asarray(scene['world_transforms'][link], dtype=float)
        if (pose.shape != (4, 4) or not np.isfinite(pose).all()
                or not np.allclose(pose[3], [0, 0, 0, 1])
                or not np.allclose(pose[:3, :3].T @ pose[:3, :3], np.eye(3), atol=1e-4)
                or abs(np.linalg.det(pose[:3, :3])-1.) > 1e-4):
            raise RuntimeError(f'Invalid gateway world transform for {link}')
    gripper = state()
    if (gripper['mode'] != 'physical_articulated'
            or not gripper['full_body_furniture_monitor']
            or gripper['pantry_table_contacts'] or gripper['full_body_furniture_contacts']
            or {h['side'] for h in gripper['hands']} != {'left', 'right'}
            or any(h['moving'] or h['command'] != 'open' for h in gripper['hands'])):
        raise RuntimeError('Gripper or contact monitor is outside the short-task baseline')
    pantry = read_sim_json('rby1_pantry_state.json', SIMULATOR_CONTAINER)
    if os.environ.get('RBY1_GATEWAY_SOCKET') and not isinstance(pantry.get('simulation_time_s'), (int,float)):
        raise RuntimeError('Gateway lacks measured pantry simulation_time_s; restart the updated simulator baseline')
    can = next((item for item in pantry['two_tables']['objects'] if item['id'] == 'red_can'), {})
    if can.get('kinematic_enabled') is not False:
        raise RuntimeError('Dynamic red can missing from simulator outcome telemetry')


def run_remote(args, out):
    from tools.sim_clock_calibration import source_clock_session
    from tools.remote_motion_profile import load as load_remote_profile
    from tools.task_speed_profile import load_profile

    speed = load_profile(args.speed_profile)
    load_remote_profile(args.remote_profile)
    detection = out/'ros_detection'
    from tools.thor_wired_path import SDK_ADDRESS, check_wired_path

    address = os.environ.setdefault('RBY1_SDK_ADDRESS', SDK_ADDRESS)
    check_wired_path(out/'wired_path_initial.json', address)
    with source_clock_session(out/'source_clock_calibration.json', address):
        check_wired_path(out/'wired_path_sdk.json', address, require_sdk_socket=True)
        run_with_gateway(args, out, speed, detection)


def run_with_gateway(args, out, speed, detection):
    from tools.demo_command_session import semantic_db_class
    from tools.freeze_topdown_candidate import build
    from tools.prepare_integrated_yellow import prepare_remote
    from tools.rgbd_render_policy import frozen_camera_rendering

    from tools.thor_wired_path import check_wired_path, wired_ros_environment

    ros_env = wired_ros_environment()
    ros_env['PYTHONPATH'] = os.pathsep.join(
        filter(None, (str(PROJECT_ROOT), os.environ.get('RBY1_ROS_PYTHONPATH'))))
    with gateway_session(args.ros_python, ros_env):
        check_gateway(out/'scene_clock_initial.json')
        subprocess.run([args.ros_python, '-m', 'tools.two_camera_detection', '--ros-table1',
                        '--device', args.detection_device, '--max-updates', '10',
                        '--semantic-db', '--no-debug-images', '--output', str(detection)],
                       cwd=PROJECT_ROOT, env=ros_env, check=True, timeout=120.)
        rows = [json.loads(line) for line in (detection/'history.jsonl').read_text().splitlines()]
        candidate = build(rows)
        db = semantic_db_class()(detection/'semantic_map.sqlite3')
        try:
            pick, place = db.find('red can'), db.find('yellow box')
        finally:
            db.close()
        for obj, role, point in (
            (pick, 'pick', np.asarray(candidate['grasp_pose_world'])[:3, 3]),
            (place, 'place', rows[-1]['matches']['place'][0]['container_geometry']['position_world_m']),
        ):
            if (obj is None or obj['frame_id'] != 'world' or obj['source_sensor'] != 'table1'
                    or role not in obj['capabilities'] or obj['status'] != 'AVAILABLE'
                    or np.linalg.norm(point - np.array([obj['object_'+k] for k in 'xyz'])) > .005):
                raise RuntimeError(f'Fresh ROS {role} target disagrees with Semantic DB')
        candidate['object_id'] = pick['object_id']
        plan = prepare_remote(detection, candidate, out, speed)
        check_gateway(out/'scene_clock_final.json')
        check_wired_path(out/'wired_path_final.json', os.environ['RBY1_SDK_ADDRESS'],
                         require_sdk_socket=True)
        atomic_json(out/'preflight.json', dict(passed=True, candidate_id=candidate['id'],
                    database=str(detection/'semantic_map.sqlite3'), plan=str(plan)))
        print('PREFLIGHT PASSED', out, flush=True)
        if args.preflight_only:
            return
        env = dict(os.environ, RBY1_FROZEN_CANDIDATE=str(out/'frozen_candidate.json'))
        (RUNTIME_DIR/'stop_pick_place').unlink(missing_ok=True)
        diagnostic_args = ['--descend-diagnostic-retime'] if args.descend_diagnostic_retime else []
        with frozen_camera_rendering(out, args.preview_resolution, speed['rgbd_render_mode']):
            subprocess.run([sys.executable, '-u', '-m', 'tools.run_frozen_blend', '--global-route',
                            '--name', args.name, '--plan', str(plan), '--yellow-place-detection',
                            str(detection), '--remote-profile', str(args.remote_profile),
                            '--speed-profile', str(args.speed_profile), *diagnostic_args], cwd=PROJECT_ROOT, env=env, check=True)
