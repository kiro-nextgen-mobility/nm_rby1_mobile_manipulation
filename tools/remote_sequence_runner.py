"""Run the existing integrated tasks with one remote SDK owner and ROS IO.

The CLI and the checked Plan Action adapter share this entry point.
Planning and sensing may run in separate Python installations; only this
process owns the SDK command lock and the measured-hold shutdown boundary.
"""
import argparse
from contextlib import contextmanager, ExitStack
import json
import os
from pathlib import Path
import signal
import subprocess
import time

import numpy as np

from tools.context import CONFIG_DIR, PROJECT_ROOT, RUNTIME_DIR
from rby1_mobile_manipulation.runtime import atomic_json, command_lock


@contextmanager
def navigation_servers(out, calibration):
    from tools.ros_process import environment
    folder = out/'navigation_runtime'
    folder.mkdir()
    log = (folder/'launch.log').open('w')
    process = subprocess.Popen([
        str(Path(os.environ['RBY1_NAV_ROS_PYTHON']).with_name('ros2')), 'launch',
        'rby1_navigation', 'nav2_servers.launch.py', f'runtime_dir:={folder}',
        f'map_dir:={PROJECT_ROOT}/assets/maps/pantry_20261023',
        f'source_clock_calibration:={calibration}'],
        cwd=PROJECT_ROOT, env=environment('navigation'), stdout=log, stderr=subprocess.STDOUT)
    try:
        deadline = time.monotonic()+25.
        while time.monotonic() < deadline:
            if process.poll() is not None:
                raise RuntimeError('Nav2 reference servers exited: '+str(folder/'launch.log'))
            status = folder/'localization_status.json'
            if status.exists() and json.loads(status.read_text()).get('ready') is True:
                break
            time.sleep(.1)
        else:
            raise RuntimeError('Nav2 localization was not ready')
        yield
    finally:
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
            try: process.wait(timeout=10.)
            except subprocess.TimeoutExpired:
                process.terminate()
                process.wait(timeout=5.)
        log.close()


def initial_pick_preflight(detection):
    def validate(m, candidate, predicted):
        from tools.apply_yaw_z_place import body
        from tools.remote_can_sequence import rows_at, box_at, ready_goal, plan_pick_lift_carry
        m.object_id = candidate.get('object_id','red_can')
        m.torso_xy_reference = body(m, ready_goal(m))[:2, 3].copy()
        grasp = np.array(candidate['grasp_pose_world'])
        descent = m.cartesian(predicted, grasp, m.q)
        source_label='yellow box' if candidate['source_camera']=='table1' else 'pink box'
        paths, rejections = plan_pick_lift_carry(m, grasp, box_at(rows_at(detection), source_label), descent[-1])
        plan_file=getattr(m,'task_plan_file',None)
        if plan_file:
            from tools.can_transfer_task import preflight_destination,SourceStationGuard
            task=json.loads(Path(plan_file).read_text())
            if candidate['source_camera']=='table2':
                guard=SourceStationGuard(m)
                for q in [m.q,*descent,*paths[0],*paths[1]]:guard.check(m.B,q)
                # Validate the combined departure reference before grasping,
                # rather than first discovering a timing limit while loaded.
                from tools.unified_motion import timed_motion
                from tools.loaded_table_transfer import split_departure_torso_reference
                saved=m.q.copy();m.work_table_guard=guard;m.q=paths[0][-1].copy()
                try:
                    timed=timed_motion(m,paths[1])
                    if np.max(abs(paths[1][-1][m.ti]-m.q[m.ti]))>np.deg2rad(5):
                        _,timing=split_departure_torso_reference(m,timed)
                        atomic_json(m.out/'source_departure_preflight.json',timing)
                finally:m.q=saved
            preflight_destination(m,task['steps'][0],detection,paths[1][-1])
        return dict(passed=True, uses_simulator_object_poses=False,
                    descent=[q.tolist() for q in descent],
                    lift=[q.tolist() for q in paths[0]], carry=[q.tolist() for q in paths[1]],
                    rejections=rejections, carry_report=paths[2])
    return validate


def prepare_targets(args, out, speed):
    from tools.demo_command_session import create_session
    from tools.ros_process import run
    profile = json.loads((CONFIG_DIR/'continuous_transport_profile.json').read_text())
    task_plan=getattr(args,'task_plan',None)
    if task_plan:
        from tools.task_capture_io import capture_to_folder
        os.environ['RBY1_TASK_PLAN_CAPTURE']='1'
        atomic_json(out/'task_plan.json',task_plan)
        profile['task_plan_file']=str(out/'task_plan.json')
        if args.scenario=='cart_sink':
            capture_to_folder(['cart'],out/'cart_observation')
            capture_to_folder(['sink'],out/'sink_observation')
            from tools.cart_sink_session import prepare
            session=prepare(out/'sink_preparation',task_plan['steps'][1]['instruction'],out/'sink_semantic.sqlite3',
              frozen=json.loads((out/'sink_observation/sink_frozen.json').read_text()),speed_profile=speed)
            profile.update(cart_cavity_file=str(out/'cart_observation/cart_frozen.json'),cart_sink_session_file=str(session))
        step=task_plan['steps'][0];pick_id=step['pick_object_ids'][0]
        source_box='yellow box' if step['source_station_id']=='table1' else 'pink box'
        if step['place_object_id']=='cart_left_bin' and args.scenario!='cart_sink':
            capture_to_folder(['cart'],out/'cart_observation')
            profile['cart_cavity_file']=str(out/'cart_observation/cart_frozen.json')
        cameras=list(dict.fromkeys(s for s in (step['source_station_id'],step['destination_station_id']) if s in ('table1','table2')))
        if step['place_object_id']=='sink_basket':cameras.append('sink')
        destination_label={'yellow_box':'yellow box','pink_box':'pink box'}.get(step['place_object_id'],source_box)
        detection=out/'observation'
        response=capture_to_folder(cameras,detection,pick_label=pick_id.replace('_',' '),place_label=destination_label,
            freeze_pair=(pick_id,step['place_object_id'] if step['place_object_id']!='cart_left_bin' else source_box.replace(' ','_')))
        if response.get('frozen_candidate'):atomic_json(out/'service_candidate.json',response['frozen_candidate'])
        if step['place_object_id']=='sink_basket':profile['sink_basket_file']=str(detection/'sink_frozen.json')
        atomic_json(out/'transport_profile.json',profile)
        return detection
    if args.scenario == 'two_table':
        commands = out/'commands.json'
        atomic_json(commands, ['빨간색 캔을 분홍색 박스에 넣어줘', '파란색 캔을 노란색 박스에 넣어줘'])
        session = create_session(commands, out/'language')
        profile['demo_session_file'] = str(session.path)
    elif args.scenario == 'cart_sink':
        run('tools.cart_perception', '--output', out/'cart_observation')
        run('tools.weekend_perception', '--output', out/'sink_observation')
        from tools.cart_sink_session import prepare
        session = prepare(out/'sink_preparation', '과일들을 싱크대 바구니에 넣어줘',
                          out/'sink_semantic.sqlite3',
                          frozen=json.loads((out/'sink_observation/frozen.json').read_text()),
                          speed_profile=speed)
        profile.update(cart_cavity_file=str(out/'cart_observation/frozen.json'),
                       cart_sink_session_file=str(session))
    if args.scenario == 'short':
        profile = json.loads((CONFIG_DIR/'short_can_remote_profile.json').read_text())
    atomic_json(out/'transport_profile.json', profile)
    detection = out/'observation'
    place = 'pink box' if args.scenario == 'two_table' else 'yellow box'
    run('tools.two_camera_detection', '--ros-cameras', 'table1', 'table2',
        '--pick-label', 'red can', '--place-label', place,
        '--max-updates', '10', '--confidence', '.15',
        '--device', os.environ.get('RBY1_DETECTION_DEVICE', 'cpu'),
        '--semantic-db', '--no-debug-images', '--output', detection)
    return detection


def run(args):
    from tools.freeze_topdown_candidate import build
    from tools.prepare_integrated_yellow import prepare_remote, require_common_ready
    from tools.rgbd_render_policy import frozen_camera_rendering
    from tools.ros_process import environment
    from tools.run_frozen_blend import main as execute, read_footprint_map
    from tools.short_remote_io import check_gateway, check_target_age, gateway_session, wait_for_scene_clock
    from tools.sim_clock_calibration import source_clock_session
    from tools.task_speed_profile import load_profile
    from tools.thor_wired_path import SDK_ADDRESS, check_wired_path
    from tools.visual_mobile_workspace import config
    from rby1_mobile_manipulation.adapters.sdk import LocalSdk

    out = args.output.resolve()
    out.mkdir(parents=True, exist_ok=False)
    coordination=Path(os.environ.get('RBY1_PLAN_COORDINATION_DIR',out))
    os.environ['RBY1_SKILL_STOP_PATH'] = str(coordination/'stop')
    os.environ.setdefault('RBY1_SDK_ADDRESS', SDK_ADDRESS)
    calibration = out/'source_clock_calibration.json'
    report = dict(success=False, scenario=args.scenario, motion_requested=args.execute,
                  public_action_contract=bool(getattr(args,'task_plan',None)), automatic_retry=False,render_attempted=False)
    speed_path = CONFIG_DIR/'task_speed_profile.json'
    speed = load_profile(speed_path)
    sdk = None
    try:
        with command_lock() as fd, ExitStack() as services:
            check_wired_path(out/'wired_initial.json', SDK_ADDRESS)
            services.enter_context(source_clock_session(calibration, SDK_ADDRESS))
            services.enter_context(gateway_session(os.environ['RBY1_ROS_PYTHON'], environment()))
            check_gateway(out/'scene_clock_initial.json')
            sdk = LocalSdk(config()[0])
            require_common_ready(sdk, sdk.initial.position)
            check_wired_path(out/'wired_sdk.json', sdk.address, require_sdk_socket=True)
            if args.scenario != 'short': services.enter_context(navigation_servers(out, calibration))
            # Model loading is independent of observation geometry. Warm the
            # compute worker before capture so it cannot consume the target's
            # existing seven-second freshness budget.
            from tools.short_motion_preparation import ShortMotionPreparation
            prepared_motion=ShortMotionPreparation(sdk,np.asarray(sdk.initial.position))
            services.callback(prepared_motion.close)
            detection = prepare_targets(args, out, speed)
            rows = [json.loads(line) for line in (detection/'history.jsonl').read_text().splitlines()]
            task_plan=getattr(args,'task_plan',None)
            object_id=task_plan['steps'][0]['pick_object_ids'][0] if task_plan else 'red_can'
            candidate = dict(json.loads((out/'service_candidate.json').read_text()) if (out/'service_candidate.json').exists() else build(rows), object_id=object_id)
            if task_plan and candidate['source_camera']!=task_plan['steps'][0]['source_station_id']:
                raise RuntimeError('Fresh source camera differs from the planned semantic station')
            camera = next(c for c in rows[-1]['cameras'] if c['camera_id'] == candidate['source_camera'])
            source_time = camera['source_system_time_s']
            payload = dict(source_wall_time_s=source_time, max_age_s=7.)
            atomic_json(out/'request.json', payload)
            yaw=np.pi if candidate['source_camera']=='table2' else np.pi/2
            preflight=initial_pick_preflight(detection)
            if args.scenario=='can_transfer':
                def preflight(m,c,p,base=preflight):
                    m.task_plan_file=out/'task_plan.json'
                    m.remote_profile=json.loads((out/'transport_profile.json').read_text())
                    return base(m,c,p)
            plan = prepare_remote(detection, candidate, out, speed, require_ready=True, sdk=sdk,work_yaw_rad=yaw,
                                  manipulation_preflight=None if args.scenario == 'short' else preflight)
            os.environ['RBY1_FROZEN_CANDIDATE'] = str(out/'frozen_candidate.json')
            check_target_age(payload, calibration, out/'target_age_preflight.json')
            atomic_json(out/'preflight.json', dict(passed=True, candidate_id=candidate['id']))
            print('PREFLIGHT PASSED '+str(out), flush=True)
            if not args.execute:
                report['success'] = report['preflight_only'] = True
                return report
            # A unique directory and marker make every physical attempt explicit.
            atomic_json(out/'motion_attempt.json', dict(wall_time_unix=time.time(), attempt=1))
            for stale_stop in (RUNTIME_DIR/'stop_frozen_blend', RUNTIME_DIR/'stop_pick_place'):
                stale_stop.unlink(missing_ok=True)
            rendering = ExitStack()
            recovery_deadline = None
            render_attempted = False
            def before_start():
                nonlocal render_attempted
                check_gateway(out/'scene_clock_before_motion.json')
                check_target_age(payload, calibration, out/'target_age_before_render.json')
                render_attempted = True
                report['render_attempted']=True
                rendering.enter_context(frozen_camera_rendering(
                    out, None, speed['rgbd_render_mode'], recovery_deadline=lambda: recovery_deadline))
            extra = {'two_table': ['--remote-sequence'], 'cart_sink': ['--cart-disposal'], 'short': [], 'can_transfer':[]}[args.scenario]
            integrated=None
            if args.scenario=='can_transfer':
                from tools.can_transfer_task import execute as integrated
            try:
                execute(['--global-route', '--plan', str(plan), '--yellow-place-detection', str(detection),
                         '--remote-profile', str(out/'transport_profile.json'), '--speed-profile', str(speed_path),
                         '--skill-output', str(out/'executor'), '--command-lock-fd', str(fd), *extra],
                        prepared_sdk=sdk, prepared_motion=prepared_motion, footprint_map=read_footprint_map(), before_start=before_start,manipulation_executor=integrated)
                integrated_result=json.loads((out/'executor/integrated_result.json').read_text()) if (out/'executor/integrated_result.json').exists() else {}
                if integrated_result.get('passed') is not True:
                    raise RuntimeError('Execution stopped before physical task outcomes were verified')
                report['motion_completed'] = True
            finally:
                # execute() closes the SDK before any camera restoration.
                cleanup_path = out/'executor/skill_cleanup.json'
                cleanup = json.loads(cleanup_path.read_text()) if cleanup_path.exists() else {}
                report['sdk_cleanup'] = cleanup
                try:
                    if os.environ.get('RBY1_PLAN_COORDINATION_DIR') and cleanup.get('sdk_cleanup_complete'):
                        from tools.skill_stop import record_shutdown_phase
                        from tools.short_skill_runner import wait_for_recovery_permission
                        record_shutdown_phase(coordination,'SDK_CLOSED')
                        wait_for_recovery_permission(coordination)
                        record_shutdown_phase(coordination,'SENSOR_RECOVERY')
                finally:
                    # Rendering must unwind while the gateway is still alive,
                    # including loss of the coordinator's boundary approval.
                    recovery_deadline = time.monotonic()+18.
                    rendering.close()
                    if render_attempted:
                        restoration = json.loads((out/'camera_render_restoration.json').read_text())
                        wait_for_scene_clock(out/'scene_clock_after_recovery.json',
                            received_after=restoration['acknowledged_monotonic_s'],
                            deadline=min(recovery_deadline, time.monotonic()+2.))
                        report['sensor_recovered'] = True
            report['success'] = bool(report.get('motion_completed') and report.get('sensor_recovered')
                and cleanup.get('sdk_cleanup_complete') and cleanup.get('measured_hold_confirmed'))
    except Exception as exc:
        report['error'] = str(exc)
        raise
    finally:
        if sdk is not None and sdk.stream is None:
            sdk.close()
        report['finished_wall_time_unix'] = time.time()
        atomic_json(out/'sequence_result.json', report)
        print(json.dumps(report), flush=True)
    return report


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--scenario', choices=['short', 'two_table', 'cart_sink'], required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--execute', action='store_true')
    run(parser.parse_args())
