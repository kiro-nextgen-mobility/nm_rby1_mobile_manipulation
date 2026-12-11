"""Continue blue -> yellow from the current red-in-pink scene, without resetting."""
import argparse
import json
import importlib
import re
import math
import subprocess
import sys
import time
from pathlib import Path

import numpy as np

from tools.context import PROJECT_ROOT as ROOT, CONFIG_DIR, RUNTIME_DIR
from tools.remote_can_sequence import (
    pick, place, box_at, rows_at, ready_goal, verify_pair_outcomes, check_work_joint_path,
    natural_pick_plan, plan_pick_lift_carry,
)
from tools.freeze_topdown_candidate import build
from tools.stable_observations import acquire_stable_window
from tools.loaded_table_transfer import transfer
from tools.physical_pick_place import Manipulator
from tools.apply_yaw_z_place import body
from tools.remote_motion_profile import load as load_remote_profile
from tools.task_speed_profile import load_profile, apply_reach_config
from tools.scene import snapshot
from tools.pose_goal import measured_controlled_tool
from tools.gripper import state as hand_state
from tools.compact_ready_return import compact_ready_return
from tools.left_hand_work_clearance import park_left_hand,LeftHandWorkGeometry,validate_parking_path
from rby1_mobile_manipulation.runtime import command_lock, atomic_json
from rby1_mobile_manipulation.models import ControlCommand


def checkpoint_progress(checkpoint):
    progress = json.loads((checkpoint / 'progress.json').read_text())
    if not any(e.get('step') == 'PLACE_RED_PINK' and
               e.get('result', {}).get('inside_box') for e in progress['events']):
        raise ValueError('A verified PLACE_RED_PINK checkpoint is required')
    return progress


def assert_navigation_environment(remote_profile):
    """Check all lazy Nav2 imports before creating any SDK stream or grasp."""
    if remote_profile.get('navigation_backend') != 'nav2':
        return
    try:
        for module in ('rclpy', 'rclpy.context', 'rclpy.action', 'rclpy.executors',
                       'rclpy.qos', 'geometry_msgs.msg', 'nav2_msgs.action'):
            importlib.import_module(module)
    except (ImportError, OSError) as exc:
        raise RuntimeError('Nav2 Python environment unavailable: source /opt/ros/humble/setup.bash before running the task') from exc


def source_gate_resume_evidence(checkpoint, progress):
    """Certify a completed DEPART with no subsequently logged transit commands."""
    validation_path = checkpoint/'held_blue_validation.json'
    navigation_path = checkpoint/'blue_transport/effective_navigation.json'
    history_path = checkpoint/'blue_transport/history.jsonl'
    if not all(path.exists() for path in (validation_path, navigation_path, history_path)):
        return None
    validation = json.loads(validation_path.read_text())
    resumed = [event.get('result', {}) for event in progress['events']
               if event.get('step') == 'RESUME_HELD_BLUE']
    if not validation.get('passed') or not validation.get('active_force_grasp') or not resumed or resumed[-1] != validation:
        return None
    rows = [(number, json.loads(line)) for number, line in enumerate(history_path.read_text().splitlines(), 1) if line.strip()]
    if any(row.get('phase') == 'TRANSIT' for _, row in rows):
        return None
    departures = [(number, row) for number, row in rows if row.get('phase') == 'DEPART']
    if not departures:
        return None
    number, last = departures[-1]
    navigation = json.loads(navigation_path.read_text())
    station = navigation['stations']['table2']
    gate = np.asarray(station['gate_pose'], dtype=float)
    position = np.asarray(last.get('base_xy_m'), dtype=float)
    if gate.shape != (3,) or position.shape != (2,) or not np.all(np.isfinite(gate)) or not np.all(np.isfinite(position)):
        return None
    measured_distance = float(np.linalg.norm(position-gate[:2]))
    if not last.get('loaded') or float(last.get('goal_distance_m', float('inf'))) > .03 or measured_distance > .03:
        return None
    if abs(measured_distance-float(last['goal_distance_m'])) > .005:
        return None
    return dict(validated=True, source_gate_pose=gate.tolist(),
                saved_source_station=station, last_depart_record=last,
                last_depart_line_number=number, last_depart_distance_m=measured_distance,
                transit_record_count=0, history_file=str(history_path.resolve()),
                navigation_file=str(navigation_path.resolve()),
                held_validation_file=str(validation_path.resolve()))


def original_map_footprint_check(B):
    """No target-table exemption at a resumed free-aisle source gate."""
    from PIL import Image
    from tools.usv_global_path import MAP, ORIGIN, RES
    navigation = json.loads((CONFIG_DIR/'base_navigation.json').read_text())
    image = np.asarray(Image.open(MAP/'pantry_map.png').convert('L'))
    bounds = np.asarray(navigation['base_footprint_bounds_m'])
    footprint = np.array([[x, y] for x in np.linspace(bounds[0, 0], bounds[1, 0], 28)
                          for y in np.linspace(bounds[0, 1], bounds[1, 1], 25)])
    points = footprint@B[:2, :2].T+B[:2, 3]
    cells = np.floor((points-ORIGIN)/RES).astype(int)
    cols, rows = cells[:, 0], image.shape[0]-1-cells[:, 1]
    valid = (cols >= 0) & (cols < image.shape[1]) & (rows >= 0) & (rows < image.shape[0])
    if not np.all(valid) or np.any(image[rows[valid], cols[valid]] != 254):
        raise RuntimeError('Resumed source-gate footprint is not free in the original occupancy map')
    return dict(passed=True, map_file=str((MAP/'pantry_map.png').resolve()),
                oriented_footprint_samples=len(footprint), target_table_exemption=False)


def held_checkpoint_inputs(checkpoint):
    """Load a proven, lifted blue-can checkpoint without detecting it again."""
    progress = checkpoint_progress(checkpoint)
    picks = [(i, event) for i, event in enumerate(progress['events'])
             if event.get('step') == 'PICK_BLUE']
    if not picks or float(picks[-1][1].get('result', {}).get('lift_gain_m', 0.)) < .08:
        raise ValueError('Held resume requires a verified PICK_BLUE lift of at least 8cm')
    if any(event.get('step') in ('CARRY_TO_TABLE1', 'PLACE_BLUE_YELLOW')
           for event in progress['events'][picks[-1][0]+1:]):
        raise ValueError('Held resume is scoped to the source work stance before transfer')
    blue = json.loads((checkpoint/'blue_frozen.json').read_text())
    camera = json.loads((checkpoint/'camera_inputs.json').read_text())
    preflight = json.loads((checkpoint/'blue_can_work_preflight.json').read_text())
    if blue.get('object_id') != 'blue_can' or not preflight.get('passed') or not preflight.get('before_force_close') or not {'approach', 'descent', 'lift', 'carry'}.issubset(preflight.get('checked_phases', [])):
        raise ValueError('Held resume requires the full validated blue work preflight')
    if preflight.get('candidate_id') != blue.get('id'):
        raise ValueError('Held checkpoint camera candidate and work preflight disagree')
    if not all(camera.get(name, {}).get('ok') for name in ('pink_box', 'yellow_box')):
        raise ValueError('Held checkpoint requires camera-derived pink/yellow box geometry')
    base = np.asarray(preflight['base_world'], dtype=float)
    if base.shape != (4, 4) or not np.all(np.isfinite(base)):
        raise ValueError('Invalid held checkpoint base pose')
    gate_evidence = source_gate_resume_evidence(checkpoint, progress)
    if gate_evidence is not None:
        preflight = dict(preflight, source_gate_resume=gate_evidence)
    return progress, blue, camera, preflight


def prepare_held_blue(m, blue, pink, preflight, out):
    """Verify the present physical grasp and plan escape without repeating pick."""
    if getattr(m, 'work_table_guard', None) is None:
        raise RuntimeError('Held-blue continuation requires the 3-D work-table guard')
    m.phase = 'RESUME_HELD_BLUE_PREFLIGHT'
    m.object_id = 'blue_can'
    m.mobile_mode = False
    scene = snapshot()
    B = np.array(scene['world_transforms']['base'])
    previous_B = np.array(preflight['base_world'])
    yaw = math.atan2(B[1, 0], B[0, 0])
    previous_yaw = math.atan2(previous_B[1, 0], previous_B[0, 0])
    yaw_drift = math.atan2(math.sin(yaw-previous_yaw), math.cos(yaw-previous_yaw))
    gate_resume = None
    if np.linalg.norm(B[:2, 3]-previous_B[:2, 3]) > .01 or abs(yaw_drift) > .01:
        evidence = preflight.get('source_gate_resume', {})
        if not evidence.get('validated'):
            raise RuntimeError('Held-blue checkpoint is no longer at the same source base stance')
        gate = np.asarray(evidence['source_gate_pose'])
        forward = np.array([math.cos(gate[2]), math.sin(gate[2])])
        side = np.array([-forward[1], forward[0]])
        delta = B[:2, 3]-gate[:2]
        outward, lateral = -float(delta@forward), float(delta@side)
        gate_yaw_error = math.atan2(math.sin(yaw-gate[2]), math.cos(yaw-gate[2]))
        if not (0. <= outward <= .25 and abs(lateral) <= .03 and abs(gate_yaw_error) <= .02):
            raise RuntimeError('Held-blue base is outside the bounded recorded source-gate stopping corridor')
        gate_resume = dict(evidence, current_outward_coast_m=outward,
                           current_lateral_error_m=lateral, current_yaw_error_rad=gate_yaw_error,
                           original_map=original_map_footprint_check(B))
        actual_pose = [float(B[0, 3]), float(B[1, 3]), yaw]
        # Native braking can coast beyond the old gate. Replan from this checked
        # actual gate; never command a return toward the already passed station.
        m.blue_source_station_override = dict(work_pose=actual_pose, gate_pose=actual_pose)
    grip = hand_state()
    right = next((hand for hand in grip.get('hands', []) if hand.get('side') == 'right'), {})
    contacts = grip.get('pantry_object_contacts', {}).get('blue_can', [])
    fingers = {int(match.group(1)) for contact in contacts
               if '/DG3FB_right/' in contact.get('body', '')
               for match in [re.search(r'l_dg_(\d)_', contact['body'])] if match}
    if right.get('command') != 'grasp_force' or not (1 in fingers and fingers.intersection({2, 3})):
        raise RuntimeError('Held blue can requires active force grasp and opposing physical contacts')
    if grip.get('object_attachment', False):
        raise RuntimeError('Held-blue continuation requires a physical unattached can')
    current_object = m.obj()  # Existing obj() rejects kinematic/nonphysical bodies.
    lift = float(current_object[2]-np.array(blue['grasp_pose_world'])[2, 3])
    if lift < .08:
        raise RuntimeError('Current dynamic blue can is not lifted 8cm above the frozen camera centre')
    m.B = B
    m.q = np.array(m.sdk.state().position)
    tcp = measured_controlled_tool(scene)
    m.offset = current_object-tcp[:3, 3]
    m.grasp_relative = tcp[:3, :3].T@m.offset
    m.loaded = True
    park_left_hand(m, out/'left_hand_work_clearance')
    B = m.B.copy()
    yaw = math.atan2(B[1, 0], B[0, 0])
    m.phase = 'RESUME_HELD_BLUE_PREFLIGHT'
    m.work_table_guard.check(B, m.q)
    work_stance_map_checker(m.work_table_guard)(B)
    path, report = compact_ready_return(m, m.q.copy(), ready_goal(m), pink)
    check_work_joint_path(m, path)
    m.pending_carry_path = path
    m.blue_work_pose = np.array([B[0, 3], B[1, 3], yaw])
    result = dict(passed=True, active_force_grasp=True, opposing_fingers=sorted(fingers),
                  current_lift_above_camera_centre_m=lift, base_world=B.tolist(),
                  same_base_position_error_m=float(np.linalg.norm(B[:2, 3]-previous_B[:2, 3])),
                  same_base_yaw_error_rad=yaw_drift, resumed_grasp_relative_tcp_m=m.grasp_relative.tolist(),
                  original_camera_target_unchanged=True, pick_repeated=False,
                  carry_replanned_from_actual_q=True, no_object_attachment=True,
                  source_gate_resume=gate_resume)
    atomic_json(out/'held_blue_validation.json', result)
    atomic_json(out/'held_blue_carry_plan.json', dict(report=report,
                start_q=m.q.tolist(), joint_path=[q.tolist() for q in path]))
    return result


def complete_blue_transport(m, pink, yellow, out, record, route=None):
    """Shared verified transfer/place tail for picked and already-held blue cans."""
    fixed_guard=getattr(m,'fixed_blue_work_base_guard',None)
    if fixed_guard is not None:
        fixed_guard.check(np.array(snapshot()['world_transforms']['base']))
        atomic_json(out/'blue_fixed_base_result.json',dict(fixed_guard.report(),
            passed=True,automatic_base_realignment=False,completed_stationary_pick=True,
            next_phase='existing_loaded_departure_transit_and_blended_dock'))
        del m.fixed_blue_work_base_guard
    transfer_options = {}
    if getattr(m, 'blue_source_station_override', None) is not None:
        transfer_options['source_station'] = m.blue_source_station_override
    elif getattr(m, 'blue_work_pose', None) is not None:
        work = np.asarray(m.blue_work_pose, dtype=float)
        transfer_options['source_station'] = dict(work_pose=work.tolist(),
            gate_pose=[2.75, float(work[1]), float(work[2])])
    source,destination=('table2','table1') if route is None else (route['source_station'],route['destination_station'])
    record('CARRY_TO_TABLE1', transfer(
        m, source, destination, out/'blue_transport', place_box=yellow, **transfer_options,
    ))
    m.mobile_mode = False
    record('PLACE_BLUE_YELLOW', place(m, yellow, 'yellow_box'))
    return verify_pair_outcomes(pink, yellow)


def execute_held_continuation(m, blue, pink, yellow, preflight, out, progress):
    """Resume transport only; never run alignment, detection or another pick."""
    events = list(progress['events'])
    started = snapshot()['simulation_time_s']
    def record(step, result):
        events.append(dict(step=step, result=result))
        atomic_json(out/'progress.json', dict(progress, events=events,
                    resumed_held_blue=True, no_reset_between_commands=True))
    record('RESUME_HELD_BLUE', prepare_held_blue(m, blue, pink, preflight, out))
    final_objects = complete_blue_transport(m, pink, yellow, out, record)
    result = dict(passed=True, events=events, final_objects=final_objects,
                  resumed_held_blue=True, pick_repeated=False,
                  no_reset_between_commands=True, object_attachment=False,
                  single_sdk_owner_for_continuation=True, continuous_final_hold=True,
                  started_sim_s=started, finished_sim_s=snapshot()['simulation_time_s'])
    atomic_json(out/'result.json', result)
    m.phase = 'HOLD_READY'
    print('HELD_BLUE_COMMAND_COMPLETE blue -> yellow', flush=True)
    return result


def validate_observations(rows):
    """Freeze only the blue query and require both measured open containers."""
    candidate = build(rows)
    if candidate['object_query'] != 'blue can':
        raise ValueError('Camera window must select blue can')
    box_at(rows, 'pink box')
    box_at(rows, 'yellow box')
    if any(not any(hit.get('container_geometry', {}).get('ok')
                   for hit in row['matches']['place']) for row in rows[-8:]):
        raise ValueError('Yellow box must be valid in all eight observations')
    candidate['object_id'] = 'blue_can'
    return candidate


def acquire_inputs(out, detection=None):
    rejected = []
    if detection is None:
        def acquire(attempt):
            folder = out / f'blue_detection_{attempt}'
            subprocess.run([
                sys.executable, '-m', 'tools.two_camera_detection',
                '파란색 캔을 노란색 박스에 넣어줘', '--max-updates', '10',
                '--confidence', '.10', '--no-debug-images', '--output', str(folder),
            ], cwd=ROOT, check=True)
            return folder
        detection, rejected = acquire_stable_window(acquire, validate_observations)
    rows = rows_at(detection)
    blue = validate_observations(rows)
    pink, yellow = box_at(rows, 'pink box'), box_at(rows, 'yellow box')
    atomic_json(out / 'blue_frozen.json', blue)
    atomic_json(out / 'camera_inputs.json', dict(
        detection=str(detection.resolve()), rejected_windows=rejected,
        pink_box=pink, yellow_box=yellow, uses_simulator_object_poses_for_targets=False,
    ))
    atomic_json(RUNTIME_DIR / 'perception/frozen_topdown/current.json', blue)
    return blue, pink, yellow


def configure_manipulator(m, remote_profile, speed_profile, stop_paths):
    """Match the already validated integrated sequence speed and safety policy."""
    m.remote_profile = remote_profile
    m.speed_profile = speed_profile
    m.stop_paths = stop_paths
    m.object_id = 'blue_can'
    m.mobile_mode = False
    m.torso_posture_limits_deg = [2, 22.5, 45, 22.5, 2, 40]
    m.cartesian_step_m = .004
    m.speed_scale = 2.
    m.settle_time_s = .12
    m.minimum_grasp_confirmation_s = speed_profile.get('grip_confirm_s', .45)
    transport = speed_profile.get('transport', 1.)
    return_speed = speed_profile.get('return', 1.)
    m.phase_speed_multiplier = dict(
        BLUE_PREGRASP=speed_profile.get('reach', 1.),
        COMPACT_CARRY=remote_profile.get('carry_multiplier', .8),
        COMPACT_READY_RETURN=return_speed,
    )
    m.sdk.config.update(
        max_joint_speed_rad_s=1.2 * max(transport, return_speed),
        max_joint_acceleration_rad_s2=min(8., 3.2 * max(transport, return_speed)**2),
    )
    if remote_profile.get('unified_motion_speed', False):
        apply_reach_config(m.sdk.config, speed_profile)
    m.torso_xy_reference = body(m, ready_goal(m))[:2, 3].copy()



def work_pose_argument(value):
    """Accept a JSON [x,y,yaw] or a plan file containing that work_pose."""
    try:
        data = json.loads(value)
    except json.JSONDecodeError:
        data = json.loads(Path(value).read_text())
    if isinstance(data, dict):
        data = data.get('work_pose', data.get('base_pose_xyyaw', data.get('base_pose')))
    pose = np.asarray(data, dtype=float)
    if pose.shape != (3,) or not np.all(np.isfinite(pose)):
        raise ValueError('Work pose must be a finite JSON [x,y,yaw] vector')
    return pose


class WorkStancePath:
    """Forward axle path with linear X and quintic Y, respecting end headings."""
    offset_m = .228

    def __init__(self, initial_B, work_pose):
        from numpy.polynomial import Polynomial
        self.initial_B = np.asarray(initial_B, dtype=float).copy()
        self.goal = np.asarray(work_pose, dtype=float)
        self.initial_yaw = math.atan2(self.initial_B[1, 0], self.initial_B[0, 0])
        if self.goal.shape != (3,) or not np.all(np.isfinite(self.goal)):
            raise ValueError('Invalid blue work pose')
        # This local maneuver is scoped to the already validated west-facing
        # table workspace; do not silently generalize its geometry to other legs.
        wrap = lambda value: math.atan2(math.sin(value), math.cos(value))
        if abs(wrap(self.goal[2] - self.initial_yaw)) > .10 or abs(wrap(self.goal[2] - math.pi)) > .10:
            raise RuntimeError('Blue stance path requires nearly parallel west-facing endpoints')
        initial_forward = np.array([math.cos(self.initial_yaw), math.sin(self.initial_yaw)])
        final_forward = np.array([math.cos(self.goal[2]), math.sin(self.goal[2])])
        self.axle_start = self.initial_B[:2, 3] + self.offset_m * initial_forward
        self.axle_finish = self.goal[:2] + self.offset_m * final_forward
        self.dx, dy = self.axle_finish - self.axle_start
        if not -.45 < self.dx < -.005 or abs(dy) > .18:
            raise RuntimeError('Blue work pose is outside the short forward axle-path workspace')
        first = self.dx * math.tan(self.initial_yaw)
        last = self.dx * math.tan(self.goal[2])
        c3, c4, c5 = np.linalg.solve(
            [[1., 1., 1.], [3., 4., 5.], [6., 12., 20.]],
            [dy - first, last - first, 0.],
        )
        self.y = Polynomial([self.axle_start[1], first, 0., c3, c4, c5])
        self.dy, self.ddy, self.dddy = self.y.deriv(), self.y.deriv(2), self.y.deriv(3)
        # Retiming the complete geometric path keeps both translational and yaw
        # references smooth and at rest at the two endpoints.
        tau = np.linspace(0., 1., 2001)
        progress = 10*tau**3 - 15*tau**4 + 6*tau**5
        rate = 30*tau**2*(1-tau)**2
        acceleration = 60*tau*(1-tau)*(1-2*tau)
        tangent_y = self.dy(progress)
        second_y = self.ddy(progress)
        length_rate = np.hypot(self.dx, tangent_y)
        heading_rate = self.dx*second_y / length_rate**2
        heading_accel = self.dx*(self.dddy(progress)/length_rate**2 - 2*tangent_y*second_y**2/length_rate**4)
        speed = length_rate*rate
        yaw_speed = heading_rate*rate
        speed_accel = tangent_y*second_y/length_rate*rate**2 + length_rate*acceleration
        yaw_accel = heading_accel*rate**2 + heading_rate*acceleration
        self.duration = 1.03 * max(
            .5, float(abs(speed).max()/.12), float(abs(yaw_speed).max()/.50),
            float(np.sqrt(abs(speed_accel).max()/.35)),
            float(np.sqrt(abs(yaw_accel).max()/.80)),
        )
        self.limits = dict(maximum_speed_m_s=float(abs(speed).max()/self.duration),
                           maximum_yaw_speed_rad_s=float(abs(yaw_speed).max()/self.duration),
                           maximum_acceleration_m_s2=float(abs(speed_accel).max()/self.duration**2),
                           maximum_yaw_acceleration_rad_s2=float(abs(yaw_accel).max()/self.duration**2))

    def sample(self, progress):
        progress = float(np.clip(progress, 0., 1.))
        tangent_y = float(self.dy(progress))
        theta = math.atan2(tangent_y, self.dx)
        axle = np.array([self.axle_start[0] + self.dx*progress, float(self.y(progress))])
        B = self.initial_B.copy()
        B[:3, :3] = [[math.cos(theta), -math.sin(theta), 0.],
                     [math.sin(theta), math.cos(theta), 0.], [0., 0., 1.]]
        B[:2, 3] = axle - self.offset_m * np.array([math.cos(theta), math.sin(theta)])
        return B, axle, theta

    def at_time(self, elapsed):
        tau = float(np.clip(elapsed/self.duration, 0., 1.))
        progress = 10*tau**3 - 15*tau**4 + 6*tau**5
        rate = 30*tau**2*(1-tau)**2 / self.duration
        B, axle, theta = self.sample(progress)
        yprime = float(self.dy(progress))
        squared_length = self.dx**2 + yprime**2
        speed = math.sqrt(squared_length)*rate
        yaw_speed = self.dx*float(self.ddy(progress))/squared_length*rate
        return B, axle, theta, speed, yaw_speed, progress


def stance_tracking_twist(path, elapsed, B):
    """Track the axle's SE(2) reference while preserving forward/yaw coupling."""
    reference, axle, theta, speed, yaw_speed, progress = path.at_time(elapsed)
    measured_yaw = math.atan2(B[1, 0], B[0, 0])
    forward = np.array([math.cos(measured_yaw), math.sin(measured_yaw)])
    side = np.array([-forward[1], forward[0]])
    measured_axle = B[:2, 3] + path.offset_m*forward
    delta = axle - measured_axle
    ex, ey = float(delta@forward), float(delta@side)
    heading = math.atan2(math.sin(theta-measured_yaw), math.cos(theta-measured_yaw))
    gain = max(2., 1.6*math.sqrt(yaw_speed**2 + 8.*speed**2))
    vx = speed*math.cos(heading) + gain*ex
    wz = yaw_speed + gain*heading + 8.*speed*float(np.sinc(heading/math.pi))*ey
    # The reference reserves yaw-speed/acceleration room for tracking correction.
    return float(np.clip(vx, -.025, .12)), float(np.clip(wz, -.70, .70)), dict(
        path_progress=progress, longitudinal_error_m=ex, lateral_error_m=ey,
        heading_error_rad=heading, reference_base_world=reference.tolist(),
    )


def tilted_blue_candidate(candidate, tilt_deg):
    """Change the camera candidate's local approach axis, retaining its centre."""
    from scipy.spatial.transform import Rotation
    tilt_deg = float(tilt_deg)
    if not math.isfinite(tilt_deg) or not 0. <= tilt_deg <= 10.:
        raise ValueError('Approach tilt must be within 0..10 degrees')
    if tilt_deg == 0.:
        return candidate
    revised = json.loads(json.dumps(candidate))
    grasp = np.array(revised['grasp_pose_world'])
    grasp[:3, :3] = grasp[:3, :3] @ Rotation.from_euler('y', tilt_deg, degrees=True).as_matrix()
    pre = grasp.copy()
    pre[:3, 3] -= float(revised.get('approach_distance_m', .15))*grasp[:3, 2]
    revised.update(grasp_pose_world=grasp.tolist(), pregrasp_pose_world=pre.tolist(),
                   approach_tilt_deg=tilt_deg, orientation_revision='local_Ry_after_camera_canonical_rotation',
                   camera_fitted_center_unchanged=True)
    return revised


def work_stance_map_checker(guard):
    """Retain all other occupied/unknown map cells during target-table ALIGN."""
    from PIL import Image
    from tools.loaded_table_transfer import target_table_departure_map
    from tools.usv_global_path import MAP, RES, ORIGIN, grid
    navigation = json.loads((CONFIG_DIR/'base_navigation.json').read_text())
    image = np.array(Image.open(MAP/'pantry_map.png').convert('L'))
    checked, distances = target_table_departure_map(image, guard)
    bounds = np.asarray(navigation['base_footprint_bounds_m'])
    footprint = np.array([[x, y] for x in np.linspace(bounds[0, 0], bounds[1, 0], 28)
                          for y in np.linspace(bounds[0, 1], bounds[1, 1], 25)])
    minimum = float(navigation['docking_minimum_clearance_m'])

    def check(B):
        points = footprint@B[:2, :2].T+B[:2, 3]
        cells = np.floor((points-ORIGIN)/RES).astype(int)
        cols, rows = cells[:, 0], image.shape[0]-1-cells[:, 1]
        valid = (cols >= 0) & (cols < image.shape[1]) & (rows >= 0) & (rows < image.shape[0])
        if not np.all(valid) or np.any(checked[rows[valid], cols[valid]] != 254):
            raise RuntimeError('Blue work stance footprint overlaps another map obstacle or unknown')
        col, row = grid(B[:2, 3], image.shape[0])
        if not (0 <= col < image.shape[1] and 0 <= row < image.shape[0]) or distances[row, col] < minimum:
            raise RuntimeError('Blue work stance clearance to other map obstacles is below docking limit')
        return float(distances[row, col])
    return check


def align_blue_work_stance(m, work_pose, out):
    """Guard and follow a short nonholonomic S-curve with ready joints held."""
    guard = getattr(m, 'work_table_guard', None)
    if guard is None:
        raise RuntimeError('A checked 3-D work-table guard is required for stance alignment')
    initial_scene = snapshot()
    initial_B = np.array(initial_scene['world_transforms']['base'])
    q_hold = np.array(m.sdk.state().position)
    if np.max(abs(q_hold[m.ix]-ready_goal(m)[m.ix])) > math.radians(2.):
        raise RuntimeError('Work stance alignment requires the approved ready posture')
    nominal = np.asarray(work_pose, dtype=float)
    if nominal.shape != (3,) or not np.all(np.isfinite(nominal)):
        raise ValueError('Invalid blue work pose')
    map_check = work_stance_map_checker(guard)
    actual_yaw = math.atan2(initial_B[1, 0], initial_B[0, 0])
    nominal_delta = initial_B[:2, 3]-nominal[:2]
    yaw_delta = math.atan2(math.sin(actual_yaw-nominal[2]), math.cos(actual_yaw-nominal[2]))
    if np.linalg.norm(nominal_delta) <= .01 and abs(yaw_delta) <= .01:
        # Resume at the actual safe stance rather than issuing another base
        # maneuver to erase a few millimetres of lateral nominal-pose error.
        # pick() still rechecks the entire frozen-target manipulation plan here.
        guard.check(initial_B, q_hold)
        map_check(initial_B)
        selected = [float(initial_B[0, 3]), float(initial_B[1, 3]), actual_yaw]
        m.sdk.send(ControlCommand(q_hold[m.ai], q_hold[m.ti], 0., 0., {}))
        m.B = initial_B.copy()
        m.q = q_hold.copy()
        m.mobile_mode = False
        m.blue_work_pose = np.asarray(selected)
        m.phase = 'ALIGN_BLUE_WORK_STANCE_ALREADY_ALIGNED'
        result = dict(passed=True, already_aligned=True, base_world=initial_B.tolist(),
                      nominal_work_pose=nominal.tolist(), selected_work_pose=selected,
                      deviation_from_nominal_xy_m=nominal_delta.tolist(),
                      deviation_from_nominal_yaw_rad=yaw_delta,
                      position_error_m=float(np.linalg.norm(nominal_delta)),
                      nominal_2mm_tolerance_met=bool(np.linalg.norm(nominal_delta) <= .002),
                      working_region_acceptance=True,
                      acceptance_reason='Existing safe measured work stance; frozen-target grasp is replanned and fully checked without another base maneuver',
                      yaw_error_rad=yaw_delta, nonzero_base_commands_sent=0,
                      same_sdk_owner=True, frozen_target_unchanged=True,
                      full_pick_preflight_required=True)
        out.mkdir(parents=True, exist_ok=False)
        atomic_json(out/'plan.json', result)
        atomic_json(out/'result.json', result)
        return result
    path = WorkStancePath(initial_B, nominal)
    # ALIGN uses the actual 3-D guard, not the straight DEPART map exemption.
    minimum = float('inf')
    for progress in np.linspace(0., 1., 301):
        predicted, _, _ = path.sample(progress)
        diagnostic = guard.check(predicted, q_hold)
        map_check(predicted)
        if isinstance(diagnostic, dict):
            minimum = min(minimum, diagnostic.get('gap_m', diagnostic.get('minimum_gap_m', float('inf'))))
    out.mkdir(parents=True, exist_ok=False)
    atomic_json(out / 'plan.json', dict(
        work_pose=np.asarray(work_pose).tolist(), base_before=initial_B.tolist(),
        axle_offset_m=path.offset_m, axle_start=path.axle_start.tolist(),
        axle_finish=path.axle_finish.tolist(), duration_sim_s=path.duration,
        retimed_limits=path.limits, ready_joints_held=True, table_guard='3d',
        minimum_ready_gap_m=minimum if np.isfinite(minimum) else None,
        geometry='axle X linear; axle Y quintic with measured/goal heading tangents',
        fixed_camera_target_unchanged=True,
    ))
    # Geometry preflight can take seconds while the simulator keeps running.
    # Start the motion clock only after that work, with the ready base stationary.
    start_scene = snapshot()
    start_B = np.array(start_scene['world_transforms']['base'])
    drift_yaw = math.atan2(math.sin(math.atan2(start_B[1, 0], start_B[0, 0])-path.initial_yaw), math.cos(math.atan2(start_B[1, 0], start_B[0, 0])-path.initial_yaw))
    if np.linalg.norm(start_B[:2, 3]-initial_B[:2, 3]) > .002 or abs(drift_yaw) > .01:
        raise RuntimeError('Ready base drifted during blue stance preflight; rebuild path')
    guard.check(start_B, np.array(m.sdk.state().position))
    map_check(start_B)
    start_scene = snapshot()
    previous_acceleration = m.sdk.config.get('base_command_acceleration_m_s2')
    previous_yaw_acceleration = m.sdk.config.get('base_command_yaw_acceleration_rad_s2')
    m.sdk.config.update(base_command_acceleration_m_s2=.35,
                        base_command_yaw_acceleration_rad_s2=1.)
    m.mobile_mode = True
    m.phase = 'ALIGN_BLUE_WORK_STANCE'
    m.q = q_hold.copy()
    velocity = angular_velocity = 0.
    start_sim = last_sim = start_scene['simulation_time_s']
    deadline = time.monotonic() + max(45., path.duration*6.)
    stable = 0
    maximum_joint_error = 0.
    try:
        with (out / 'history.jsonl').open('w') as history:
            while True:
                scene = m.check()
                sim = scene['simulation_time_s']
                if sim <= last_sim:
                    if time.monotonic() > deadline:
                        raise RuntimeError('Blue stance alignment telemetry timeout')
                    time.sleep(.01)
                    continue
                dt = min(.1, max(.001, sim-last_sim))
                last_sim = sim
                B = np.array(scene['world_transforms']['base'])
                actual_q = np.array(m.sdk.state().position)
                guard.check(B, actual_q)
                map_check(B)
                joint_error = float(np.max(abs(actual_q[m.ix]-q_hold[m.ix])))
                maximum_joint_error = max(maximum_joint_error, joint_error)
                if joint_error > math.radians(3.):
                    raise RuntimeError('Ready joint drift during blue work stance alignment')
                elapsed = sim-start_sim
                desired, desired_w, errors = stance_tracking_twist(path, elapsed, B)
                if abs(errors['longitudinal_error_m']) > .035 or abs(errors['lateral_error_m']) > .025 or abs(errors['heading_error_rad']) > .20:
                    raise RuntimeError('Blue stance alignment left its checked tracking neighborhood')
                velocity += float(np.clip(desired-velocity, -.35*dt, .35*dt))
                angular_velocity += float(np.clip(desired_w-angular_velocity, -dt, dt))
                m.sdk.send(ControlCommand(q_hold[m.ai], q_hold[m.ti], velocity, angular_velocity, {}))
                position_error = float(np.linalg.norm(B[:2, 3]-path.goal[:2]))
                yaw_error = math.atan2(math.sin(path.goal[2]-math.atan2(B[1, 0], B[0, 0])), math.cos(path.goal[2]-math.atan2(B[1, 0], B[0, 0])))
                entry = dict(simulation_time_s=sim, wall_time_unix=time.time(),
                             base_world=B.tolist(), elapsed_sim_s=elapsed,
                             goal_position_error_m=position_error, goal_yaw_error_rad=yaw_error,
                             vx=velocity, wz=angular_velocity, joint_error_rad=joint_error, **errors)
                history.write(json.dumps(entry)+'\n')
                history.flush()
                atomic_json(out / 'status.json', entry)
                stable = stable+1 if elapsed >= path.duration and position_error <= .01 and abs(yaw_error) <= .01 and abs(velocity) < .005 and abs(angular_velocity) < .01 else 0
                if stable >= 3:
                    break
                if elapsed > path.duration+8. or time.monotonic() > deadline:
                    raise RuntimeError('Blue stance alignment failed 10mm/0.01rad working-region tolerance')
                time.sleep(.015)
        m.sdk.send(ControlCommand(q_hold[m.ai], q_hold[m.ti], 0., 0., {}))
        m.B = np.array(snapshot()['world_transforms']['base'])
        m.q = np.array(m.sdk.state().position)
        guard.check(m.B, m.q)
        map_check(m.B)
        m.mobile_mode = False
        m.wait(.12)
        m.B = np.array(snapshot()['world_transforms']['base'])
        m.q = np.array(m.sdk.state().position)
        guard.check(m.B, m.q)
        map_check(m.B)
        position_error = float(np.linalg.norm(m.B[:2, 3]-path.goal[:2]))
        yaw_error = math.atan2(math.sin(path.goal[2]-math.atan2(m.B[1, 0], m.B[0, 0])), math.cos(path.goal[2]-math.atan2(m.B[1, 0], m.B[0, 0])))
        if position_error > .01 or abs(yaw_error) > .01:
            raise RuntimeError('Blue work stance moved outside 10mm/0.01rad working region')
        selected = [float(m.B[0, 3]), float(m.B[1, 3]), math.atan2(m.B[1, 0], m.B[0, 0])]
        m.blue_work_pose = np.asarray(selected)
        nominal_met = position_error <= .002
        result = dict(passed=True, base_world=m.B.tolist(),
                      nominal_work_pose=path.goal.tolist(), selected_work_pose=selected,
                      deviation_from_nominal_xy_m=(m.B[:2, 3]-path.goal[:2]).tolist(),
                      deviation_from_nominal_yaw_rad=-yaw_error,
                      position_error_m=position_error, yaw_error_rad=yaw_error,
                      nominal_2mm_tolerance_met=nominal_met,
                      working_region_acceptance=True, full_pick_preflight_required=True,
                      acceptance_reason=('Nominal pose tolerance met' if nominal_met else
                        'Measured safe pose accepted within 10mm/0.01rad; frozen-target grasp is replanned and fully checked at this actual base pose'),
                      maximum_held_joint_error_deg=math.degrees(maximum_joint_error),
                      same_sdk_owner=True, frozen_target_unchanged=True)
        atomic_json(out / 'result.json', result)
        return result
    finally:
        m.sdk.send(ControlCommand(q_hold[m.ai], q_hold[m.ti], 0., 0., {}))
        m.mobile_mode = False
        for key, previous in [('base_command_acceleration_m_s2', previous_acceleration),
                              ('base_command_yaw_acceleration_rad_s2', previous_yaw_acceleration)]:
            if previous is None:
                m.sdk.config.pop(key, None)
            else:
                m.sdk.config[key] = previous


def current_blue_work_profile(blue, path=None):
    """Select posture hints for this camera-observed blue workcell.

    Matching never substitutes the reference centre/axis for the observation
    or authorizes motion. The fixed-base full-path preflight remains required.
    """
    path = CONFIG_DIR/'blue_current_work_stance.json' if path is None else Path(path)
    if not path.exists():
        return None
    profile = json.loads(path.read_text())
    if not profile.get('enabled', False):
        return None
    expected = np.asarray(profile['camera_reference_center_world_m'], dtype=float)
    pose = np.asarray(profile['work_pose'], dtype=float)
    maximum = float(profile['maximum_camera_center_deviation_m'])
    if expected.shape != (3,) or pose.shape != (3,) or not np.all(np.isfinite(expected)) or not np.all(np.isfinite(pose)) or not 0. < maximum <= .025:
        raise ValueError('Invalid validated blue workcell profile')
    if blue.get('object_id') != 'blue_can' or blue.get('source_camera') != profile['source_camera'] or blue.get('uses_simulator_object_poses', False):
        return None
    grasp = np.asarray(blue['grasp_pose_world'], dtype=float)
    if grasp.shape != (4, 4) or np.linalg.norm(grasp[:3, 3]-expected) > maximum:
        return None
    reference_axis = np.asarray(profile['camera_reference_axis_world'], dtype=float)
    axis = np.asarray(blue['can_axis_world'], dtype=float)
    if reference_axis.shape != (3,) or axis.shape != (3,) or min(np.linalg.norm(axis), np.linalg.norm(reference_axis)) < .9:
        return None
    angle = math.degrees(math.acos(float(np.clip(abs(axis@reference_axis)/(np.linalg.norm(axis)*np.linalg.norm(reference_axis)), -1., 1.))))
    if angle > float(profile['maximum_camera_axis_deviation_deg']):
        return None
    profile['selected_profile_file'] = str(path.resolve())
    profile['observed_center_deviation_m'] = float(np.linalg.norm(grasp[:3, 3]-expected))
    profile['observed_axis_deviation_deg'] = angle
    return profile


class FixedBlueWorkBaseGuard:
    """Bound drift at the attained red-place stance until blue pick is complete."""
    def __init__(self,reference,position_tolerance_m=.003,yaw_tolerance_rad=.01):
        self.reference=np.asarray(reference,dtype=float).copy()
        if self.reference.shape!=(4,4) or not np.all(np.isfinite(self.reference)):
            raise ValueError('Invalid fixed blue work base reference')
        self.position_tolerance_m=float(position_tolerance_m)
        self.yaw_tolerance_rad=float(yaw_tolerance_rad)
        self.maximum_position_error_m=0.;self.maximum_yaw_error_rad=0.

    def check(self,B):
        B=np.asarray(B,dtype=float)
        if B.shape!=(4,4) or not np.all(np.isfinite(B)):raise RuntimeError('Invalid fixed blue work base pose')
        position=float(np.linalg.norm(B[:2,3]-self.reference[:2,3]))
        yaw=math.atan2(B[1,0],B[0,0]);reference_yaw=math.atan2(self.reference[1,0],self.reference[0,0])
        angle=abs(math.atan2(math.sin(yaw-reference_yaw),math.cos(yaw-reference_yaw)))
        self.maximum_position_error_m=max(self.maximum_position_error_m,position)
        self.maximum_yaw_error_rad=max(self.maximum_yaw_error_rad,angle)
        diagnostic=dict(reference_base_world=self.reference.tolist(),current_base_world=B.tolist(),
            position_error_m=position,yaw_error_rad=angle,position_tolerance_m=self.position_tolerance_m,
            yaw_tolerance_rad=self.yaw_tolerance_rad,automatic_base_realignment=False)
        if position>self.position_tolerance_m or angle>self.yaw_tolerance_rad:
            raise RuntimeError('Fixed blue work base drift exceeds the stationary tolerance: '+str(diagnostic))
        return diagnostic

    def report(self):
        return dict(reference_base_world=self.reference.tolist(),automatic_base_realignment=False,
            maximum_position_error_m=self.maximum_position_error_m,maximum_yaw_error_rad=self.maximum_yaw_error_rad,
            position_tolerance_m=self.position_tolerance_m,yaw_tolerance_rad=self.yaw_tolerance_rad)


def preflight_fixed_blue_pick(m,blue,pink,out):
    """Check parked-left approach/descent/lift/carry before either arm moves."""
    saved_q=m.q.copy();left=list(m.sdk.model.left_arm_idx)
    # Match pick() planning state, rather than retaining the preceding place
    # phase's preferred torso height in the IK residual.
    m.fixed_torso_for_ik=False;m.place_z_only=False
    if hasattr(m,'place_torso_height_m'):del m.place_torso_height_m
    previous_left=getattr(m,'left_hand_box_guard',None)
    try:
        geometry=LeftHandWorkGeometry(m)
        geometry.prime(m.B,saved_q)
        if hand_state().get('pantry_table_contacts',[]):
            raise RuntimeError('Existing furniture contact at fixed blue work stance')
        parked=saved_q.copy();parked[left[3]]=math.radians(-135.)
        if abs(saved_q[left[3]]-parked[left[3]])>math.radians(6.):
            raise RuntimeError('Left elbow is outside the verified parking range')
        validate_parking_path(geometry,m.B,saved_q,parked,left)
        for fraction in np.linspace(0,1,41):m.work_table_guard.check(m.B,saved_q+fraction*(parked-saved_q))
        m.left_hand_box_guard=geometry;m.q=parked
        pre,grasp,approach,descent=natural_pick_plan(m,np.array(blue['pregrasp_pose_world']),np.array(blue['grasp_pose_world']),pink)
        (lift,carry,carry_report),rejections=plan_pick_lift_carry(m,grasp,pink,descent[-1])
        minimum=None
        for q in [parked,*approach,*descent,*lift,*carry]:
            diagnostic=m.work_table_guard.check(m.B,q)
            geometry.check(m.B,q)
            if minimum is None or diagnostic['minimum_gap_m']<minimum['minimum_gap_m']:minimum=diagnostic
        m.fixed_blue_work_base_guard.check(np.array(snapshot()['world_transforms']['base']))
        result=dict(passed=True,before_any_blue_arm_actuation=True,before_force_close=True,
            automatic_base_realignment=False,base_world=m.B.tolist(),candidate_id=blue.get('id'),
            checked_phases=['left_parking','approach','descent','lift','carry'],
            minimum_robot_table_clearance=minimum,
            minimum_body_table_clearance_lower_bound_m=minimum['minimum_gap_m'],
            clearance_scope='Planned pose samples: all enabled robot capsules and conservative right open-hand hulls versus tabletop/four legs; left hand/arm versus pink box. Intervening path checks retain the same 8mm requirement.',
            lift_rejected=rejections,object_target_unchanged=True)
        atomic_json(out/'blue_fixed_base_preflight.json',result)
        return result
    except (RuntimeError,ValueError) as exc:
        result=dict(passed=False,automatic_base_realignment=False,layout_adjustment_required=True,
            error=str(exc),base_world=m.B.tolist(),candidate_id=blue.get('id'),before_any_blue_arm_actuation=True)
        atomic_json(out/'blue_fixed_base_preflight.json',result)
        raise RuntimeError('Blue layout adjustment required: the complete camera-derived pick/lift/carry is infeasible at the fixed current base; no automatic base realignment. '+str(exc)) from exc
    finally:
        m.q=saved_q
        if hasattr(m,'ds'):
            m.ds.set_q(saved_q);m.d.compute_forward_kinematics(m.ds)
        if previous_left is None:
            if hasattr(m,'left_hand_box_guard'):del m.left_hand_box_guard
        else:m.left_hand_box_guard=previous_left


def prepare_blue_workcell(m, blue, pink, out, record, profile=None, fixed_base=False):
    """Shared ordinary-task workcell setup; never opens a second SDK owner.

    This helper consumes the already frozen camera candidate. It does not read
    a resume checkpoint, reset the scene, reacquire perception, or repeat red.
    """
    m.mobile_mode = False
    m.object_id = blue.get('object_id', 'blue_can')
    if fixed_base:
        from tools.table_work_stance import TableWorkGuard
        m.B=np.array(snapshot()['world_transforms']['base']);m.q=np.array(m.sdk.state().position)
        m.blue_work_pose=np.array([m.B[0,3],m.B[1,3],math.atan2(m.B[1,0],m.B[0,0])])
        m.fixed_blue_work_base_guard=FixedBlueWorkBaseGuard(m.B)
        m.work_table_guard=TableWorkGuard(m,table_id='table1',work_pose=m.blue_work_pose)
    if profile is not None:
        from tools.table_work_stance import TableWorkGuard
        m.B = np.array(snapshot()['world_transforms']['base'])
        m.q = np.array(m.sdk.state().position)
        if not fixed_base:m.blue_work_pose = np.asarray(profile['work_pose'], dtype=float)
        m.blue_pick_knee_candidates = tuple(profile['pick_knee_candidates_deg'])
        m.blue_approach_tilt_deg = float(profile['approach_tilt_deg'])
        m.blue_minimum_elbow_flexion_deg = float(profile['minimum_elbow_flexion_deg'])
        m.phase_time_scale = dict(getattr(m, 'phase_time_scale', {}),
                                 BLUE_PREGRASP=float(profile['source_torso_time_scale']))
        m.work_torso_time_scale = float(profile['source_torso_time_scale'])
        m.work_table_guard = TableWorkGuard(m, table_id=profile['usd_table_id'], work_pose=m.blue_work_pose)
        atomic_json(out/'blue_work_profile.json', profile)
    if not fixed_base and getattr(m, 'blue_work_pose', None) is not None:
        record('ALIGN_BLUE_WORK_STANCE', align_blue_work_stance(
            m, m.blue_work_pose, out/'blue_work_stance',
        ))
        if getattr(m, 'blue_pick_knee_candidates', None) is not None:
            m.pick_knee_candidates = m.blue_pick_knee_candidates
    if fixed_base and getattr(m,'blue_pick_knee_candidates',None) is not None:
        m.pick_knee_candidates=m.blue_pick_knee_candidates
    blue = tilted_blue_candidate(blue, getattr(m, 'blue_approach_tilt_deg', 0.))
    if getattr(m, 'blue_minimum_elbow_flexion_deg', None) is not None:
        m.pick_min_elbow_flexion_deg = m.blue_minimum_elbow_flexion_deg
    atomic_json(out/'blue_work_candidate.json', blue)
    if fixed_base:
        record('FIXED_BLUE_WORK_BASE',preflight_fixed_blue_pick(m,blue,pink,out))
    if getattr(m, 'work_table_guard', None) is not None:
        record('PARK_LEFT_CLEARANCE', park_left_hand(m, out/'left_hand_work_clearance'))
    if fixed_base:m.fixed_blue_work_base_guard.check(np.array(snapshot()['world_transforms']['base']))
    return blue


def execute_continuation(m, blue, pink, yellow, out, progress):
    events = list(progress['events'])
    start = snapshot()['simulation_time_s']

    def record(step, result):
        events.append(dict(step=step, result=result))
        atomic_json(out / 'progress.json', dict(
            progress, events=events, first_command_complete=True,
            second_command_started=True, no_reset_between_commands=True,
        ))

    # Share the normal-task adaptation without re-reading a checkpoint.
    blue = prepare_blue_workcell(m, blue, pink, out, record)
    record('PICK_BLUE', pick(m, blue, pink))
    final_objects = complete_blue_transport(m, pink, yellow, out, record)
    result = dict(
        passed=True, final_objects=final_objects, events=events,
        started_sim_s=start, finished_sim_s=snapshot()['simulation_time_s'],
        no_reset_between_commands=True, current_scene_continuation=True,
        single_sdk_owner_for_continuation=True, object_attachment=False,
        both_can_bodies_dynamic=True, continuous_final_hold=True,
    )
    atomic_json(out / 'result.json', result)
    m.phase = 'HOLD_READY'
    print('SECOND_COMMAND_COMPLETE blue -> yellow', flush=True)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--checkpoint', type=Path)
    parser.add_argument('--resume-held-from', type=Path,
                        help='Verified PICK_BLUE/lift checkpoint; continue transport without pick')
    parser.add_argument('--name', required=True)
    parser.add_argument('--detection', type=Path)
    parser.add_argument('--work-pose', type=work_pose_argument,
                        help='JSON [x,y,yaw] or path to a JSON work-pose plan')
    parser.add_argument('--pick-knees', type=float, nargs='+',
                        help='Knee candidates validated for --work-pose; default keeps 30/45')
    parser.add_argument('--approach-tilt-deg', type=float, default=0.,
                        help='Local grasp Ry tilt, retaining camera-derived centre, 0..10')
    parser.add_argument('--minimum-elbow-flexion-deg', type=float,
                        help='Optional checked-stance appearance preference, 25..35')
    parser.add_argument('--remote-profile', type=Path,
                        default=CONFIG_DIR / 'red_pink_nav2_motion.json')
    parser.add_argument('--speed-profile', type=Path,
                        default=CONFIG_DIR / 'task_speed_profile.json')
    args = parser.parse_args()
    if args.pick_knees is not None and (args.work_pose is None or any(not math.isfinite(knee) or knee < 0 for knee in args.pick_knees)):
        parser.error('--pick-knees requires --work-pose and finite nonnegative angles')
    if not math.isfinite(args.approach_tilt_deg) or not 0. <= args.approach_tilt_deg <= 10.:
        parser.error('--approach-tilt-deg must be within 0..10')
    if args.minimum_elbow_flexion_deg is not None and (args.work_pose is None or not math.isfinite(args.minimum_elbow_flexion_deg) or not 25. <= args.minimum_elbow_flexion_deg <= 35.):
        parser.error('--minimum-elbow-flexion-deg requires --work-pose and 25..35 degrees')
    if args.checkpoint is None and args.resume_held_from is None:
        parser.error('--checkpoint or --resume-held-from is required')
    held = held_checkpoint_inputs(args.resume_held_from) if args.resume_held_from else None
    progress = held[0] if held else checkpoint_progress(args.checkpoint)
    remote_profile = load_remote_profile(args.remote_profile)
    speed_profile = load_profile(args.speed_profile)
    assert_navigation_environment(remote_profile)
    effective_work_pose = args.work_pose
    if held and effective_work_pose is None:
        saved_B = np.array(held[3]['base_world'])
        effective_work_pose = np.array([saved_B[0, 3], saved_B[1, 3], math.atan2(saved_B[1, 0], saved_B[0, 0])])
    out = ROOT / 'verification/remote_can_sequence_20261028' / args.name
    out.mkdir(parents=True, exist_ok=False)
    atomic_json(out / 'checkpoint_progress.json', progress)
    atomic_json(out / 'progress.json', progress)
    atomic_json(out / 'remote_profile.json', remote_profile)
    atomic_json(out / 'speed_profile.json', speed_profile)
    stops = [RUNTIME_DIR / 'stop_frozen_blend', RUNTIME_DIR / 'stop_pick_place']

    def stopped():
        return any(path.exists() for path in stops)

    # Acquire the shared actuator lock before clearing stops or creating any sender.
    with command_lock():
        for path in stops:
            path.unlink(missing_ok=True)
        m = Manipulator(out, start_stream=False, speed_scale=2.)
        configure_manipulator(m, remote_profile, speed_profile, stops)
        m.blue_work_pose = effective_work_pose
        m.blue_approach_tilt_deg = args.approach_tilt_deg
        m.blue_minimum_elbow_flexion_deg = args.minimum_elbow_flexion_deg
        m.blue_pick_knee_candidates = None if args.pick_knees is None else tuple(args.pick_knees)
        m.sdk.start()
        m.send(m.q)
        try:
            if effective_work_pose is not None:
                from tools.table_work_stance import TableWorkGuard
                m.work_table_guard = TableWorkGuard(m, table_id='table1', work_pose=effective_work_pose)
                # The deeper knee motion needs coordination reserve for the
                # measured, unequal torso-servo lag. Other task speeds stay
                # on the established fast profile.
                m.phase_time_scale = {'BLUE_PREGRASP': 1.8}
                m.work_torso_time_scale = 1.8
            if remote_profile.get('navigation_backend') == 'nav2':
                from tools.run_nav2_stack import ensure_running
                ensure_running()
            if held:
                _, blue, camera, preflight = held
                atomic_json(out/'blue_frozen.json', blue)
                atomic_json(out/'camera_inputs.json', camera)
                atomic_json(out/'blue_can_work_preflight.json', preflight)
                atomic_json(out/'held_checkpoint_source.json', dict(path=str(args.resume_held_from.resolve())))
                execute_held_continuation(m, blue, camera['pink_box'], camera['yellow_box'],
                                          preflight, out, progress)
            else:
                blue, pink, yellow = acquire_inputs(out, args.detection)
                execute_continuation(m, blue, pink, yellow, out,
                                     json.loads((out / 'progress.json').read_text()))
            while not stopped():
                try:
                    m.wait(.3)
                except RuntimeError:
                    if not stopped():
                        raise
        except Exception as exc:
            # Clear any trajectory callback and freeze the actual joint state. Never
            # replay a moving sampler or position correction after a failure.
            m.sdk.set_command_sampler(None)
            try:
                m.q = np.array(m.sdk.state().position)
            except Exception:
                pass
            fault = dict(
                passed=False, error=str(exc), phase=m.phase,
                events=json.loads((out / 'progress.json').read_text())['events'],
                loaded=m.loaded, no_reset_between_commands=True,
                current_scene_continuation=True, object_attachment=False,
            )
            atomic_json(out / 'fault.json', fault)
            atomic_json(out / 'result.json', fault)
            print('RESUME_FAULT_HOLD ' + str(exc), flush=True)
            while not stopped():
                m.fault_hold()
                time.sleep(.05)
            raise
        finally:
            m.close()


if __name__ == '__main__':
    main()
