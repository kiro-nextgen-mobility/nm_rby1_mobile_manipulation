"""Prepare the existing short-task executor, then consume one verified frozen observation."""

import argparse
from contextlib import ExitStack
import json
import os
from pathlib import Path
import time

import numpy as np

from tools.context import CONFIG_DIR, PROJECT_ROOT
from tools.prepare_integrated_yellow import prepare_remote, require_common_ready
from tools.rgbd_render_policy import frozen_camera_rendering
from tools.remote_motion_profile import load as load_remote_profile
from tools.run_frozen_blend import main as execute_blend, read_footprint_map
from tools.short_motion_preparation import ShortMotionPreparation
from tools.short_remote_io import check_gateway, check_target_age, gateway_session, wait_for_scene_clock
from tools.sim_clock_calibration import source_clock_session
from tools.skill_stop import record_shutdown_phase, require_running
from tools.task_speed_profile import load_profile
from tools.thor_wired_path import SDK_ADDRESS, check_wired_path, wired_ros_environment
from tools.visual_mobile_workspace import config
from rby1_mobile_manipulation.adapters.sdk import LocalSdk
from rby1_mobile_manipulation.runtime import atomic_json, command_lock


SENSOR_RECOVERY_TIMEOUT_S = 18.
SCENE_REVALIDATION_TIMEOUT_S = 2.


def wait_for_recovery_permission(out):
    # The coordinator checks the motion watchdog one last time before allowing render restoration.
    deadline = time.monotonic()+2.
    while time.monotonic() < deadline:
        if (out/'sensor_recovery_allowed.json').is_file():
            return
        time.sleep(.02)
    raise RuntimeError('Coordinator did not acknowledge the SDK shutdown boundary')


def read_result(path):
    return json.loads(path.read_text()) if path.is_file() else {}


def wait_for_target(path):
    deadline = time.monotonic()+120.
    while time.monotonic() < deadline:
        require_running()
        try:
            return json.loads(path.read_text())
        except FileNotFoundError:
            time.sleep(.02)
    raise RuntimeError('Timed out waiting for a verified frozen target')


def run(out, ros_python, *, preflight_only=False):
    motion = out/'executor'
    calibration = out/'source_clock_calibration.json'
    speed_path = CONFIG_DIR/'task_speed_profile.json'
    profile_path = CONFIG_DIR/'short_can_remote_profile.json'
    report = dict(success=False, safe_cleanup=True, holding_object=False,
                  placement_verified=False, ready_verified=False, sensor_recovered=False)
    timing = {}

    def mark(stage):
        timing[stage] = dict(wall_time_unix=time.time(), monotonic_s=time.monotonic())
        atomic_json(out/'startup_timing.json', timing)

    render_attempted = executor_entered = False
    recovery_deadline = None
    try:
        os.environ['RBY1_SKILL_STOP_PATH'] = str(out/'stop')
        require_running()
        if os.environ.setdefault('RBY1_SDK_ADDRESS', SDK_ADDRESS) != SDK_ADDRESS:
            raise RuntimeError('Skill runner requires the verified wired SDK address')
        env = wired_ros_environment()
        env['PYTHONPATH'] = os.pathsep.join(filter(None, (str(PROJECT_ROOT), os.environ.get('RBY1_ROS_PYTHONPATH'))))
        speed = load_profile(speed_path)
        cfg, _, _ = config()
        mark('preparation_started')
        with command_lock() as fd, ExitStack() as stack, ExitStack() as rendering:
            check_wired_path(out/'wired_initial.json', SDK_ADDRESS)
            stack.enter_context(source_clock_session(calibration, SDK_ADDRESS))
            stack.enter_context(gateway_session(ros_python, env))
            check_gateway(out/'scene_clock_initial.json')
            sdk = LocalSdk(cfg)
            manager = sdk.robot.get_control_manager_state()
            if manager.control_state != sdk.rby.ControlManagerState.ControlState.Idle:
                raise RuntimeError('SDK already has an active control owner')
            require_common_ready(sdk, sdk.initial.position)
            check_wired_path(out/'wired_prepared.json', sdk.address, require_sdk_socket=True)
            footprint_map = read_footprint_map()
            prepared_motion = None
            if load_remote_profile(profile_path).get('unified_motion_speed'):
                prepared_motion = ShortMotionPreparation(sdk, np.asarray(sdk.initial.position))
                stack.callback(prepared_motion.close)
            require_running()
            mark('ready_for_freeze')
            atomic_json(out/'prepared.json', timing['ready_for_freeze'])

            payload = wait_for_target(out/'request.json')
            mark('verified_target_received')
            check_target_age(payload, calibration, out/'target_age_on_dispatch.json')
            detection = out/'observation'
            detection.mkdir()
            (detection/'history.jsonl').write_text(json.dumps(
                dict(matches=dict(pick=[payload['pick']], place=[payload['place']])))+'\n')
            candidate = dict(payload['candidate'], object_id='red_can')
            plan = prepare_remote(detection, candidate, out, speed, require_ready=True, sdk=sdk)
            mark('target_plan_ready')
            require_running()
            os.environ['RBY1_FROZEN_CANDIDATE'] = str(out/'frozen_candidate.json')

            def suspend_render():
                nonlocal render_attempted
                check_gateway(out/'scene_clock_final.json')
                require_running()
                check_target_age(payload, calibration, out/'target_age_before_render.json')
                mark('render_request_started')
                render_attempted = True
                rendering.enter_context(frozen_camera_rendering(
                    out, None, speed['rgbd_render_mode'], recovery_deadline=lambda: recovery_deadline))
                mark('render_ack_received')
                check_gateway(out/'scene_clock_before_sdk.json')
                check_wired_path(out/'wired_final.json', sdk.address, require_sdk_socket=True)

            executor_entered = True
            motion_returned = False
            try:
                execute_blend(['--global-route', '--plan', str(plan), '--yellow-place-detection', str(detection),
                               '--remote-profile', str(profile_path), '--speed-profile', str(speed_path),
                               '--skill-output', str(motion), '--command-lock-fd', str(fd)],
                              prepared_sdk=sdk, prepared_motion=prepared_motion, footprint_map=footprint_map,
                              before_start=suspend_render, preflight_only=preflight_only)
                motion_returned = True
            except (RuntimeError, OSError, ValueError) as exc:
                report['message'] = str(exc)

            result = read_result(motion/'integrated_result.json')
            pick = result.get('pick_place', {})
            report.update(placement_verified=pick.get('inside_box') is True,
                          ready_verified=pick.get('returned_to_compact_ready') is True)
            cleanup = read_result(motion/'skill_cleanup.json')
            sdk_safe = (cleanup.get('sdk_cleanup_complete') is True
                        and (cleanup.get('sdk_stream_started') is False
                             or cleanup.get('measured_hold_confirmed') is True))
            report['sdk_cleanup_verified'] = sdk_safe
            report['holding_object'] = cleanup.get('holding_object_possible', not sdk_safe)
            motion_verified = (motion_returned and result.get('passed') is True
                               and report['placement_verified'] and report['ready_verified']
                               and cleanup.get('sdk_stream_started') is True
                               and cleanup.get('measured_hold_confirmed') is True)
            if motion_returned and not (motion_verified or preflight_only):
                report['message'] = 'Existing executor did not verify the short task and measured hold'

            if render_attempted:
                if sdk_safe:
                    record_shutdown_phase(out, 'SDK_CLOSED')
                try:
                    if not sdk_safe:
                        raise RuntimeError('SDK sender, stream or measured hold was not verified')
                    if not preflight_only:
                        wait_for_recovery_permission(out)
                    recovery_deadline = time.monotonic()+SENSOR_RECOVERY_TIMEOUT_S
                    normal_recovery = (motion_verified or preflight_only) and not (out/'stop').exists()
                    record_shutdown_phase(out, 'SENSOR_RECOVERY' if normal_recovery else 'FAULT_SENSOR_RECOVERY')
                    rendering.close()
                    restoration = read_result(out/'camera_render_restoration.json')
                    restored_ids = {ack['camera_id'] for ack in restoration.get('acknowledged', ())
                                    if ack['render_enabled'] is True and ack['render_product_released'] is False}
                    if restored_ids != {1, 2, 3, 4}:
                        raise RuntimeError('Four camera restoration ACKs were not verified')
                    record_shutdown_phase(out, 'SCENE_REVALIDATION')
                    wait_for_scene_clock(
                        out/'scene_clock_after_recovery.json',
                        received_after=restoration['acknowledged_monotonic_s'],
                        deadline=min(recovery_deadline, time.monotonic()+SCENE_REVALIDATION_TIMEOUT_S))
                    report['sensor_recovered'] = True
                except (RuntimeError, OSError, ValueError, KeyError) as exc:
                    report['recovery_error'] = str(exc)
                finally:
                    # Always let the render lease unwind, including when no normal recovery is possible.
                    try:
                        rendering.close()
                    except (RuntimeError, OSError, ValueError) as exc:
                        report.setdefault('recovery_error', str(exc))
            report['success'] = ((motion_verified or (preflight_only and motion_returned))
                                 and sdk_safe and report['sensor_recovered'] and not (out/'stop').exists())
    except (RuntimeError, OSError, ValueError) as exc:
        report.update(success=False)
        report.setdefault('message', str(exc))
    finally:
        report['safe_cleanup'] = ((not executor_entered or report.get('sdk_cleanup_verified') is True)
                                  and (not render_attempted or report['sensor_recovered']))
        if not report['safe_cleanup']:
            report['success'] = False
            report.setdefault('message', 'Skill cleanup was not verified')
            if executor_entered and not report.get('sdk_cleanup_verified'):
                report['holding_object'] = True
        record_shutdown_phase(out, 'FINALIZING')
        atomic_json(out/'skill_result.json', report)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('runtime_dir', type=Path)
    parser.add_argument('ros_python')
    parser.add_argument('--preflight-only', action='store_true')
    args = parser.parse_args()
    run(args.runtime_dir, args.ros_python, preflight_only=args.preflight_only)


if __name__ == '__main__':
    main()
