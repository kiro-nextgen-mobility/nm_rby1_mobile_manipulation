"""Preserved Stage1/2 pose controller + terminal torso allocation for frozen pregrasp.
One SDK stream, simultaneous base/arm motion, persistent reached hold. No grasp/close.
"""
import argparse,json,time,math,os
from hashlib import sha256
from io import BytesIO
from dataclasses import replace
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation
from pathlib import Path
import numpy as np
from tools.context import PROJECT_ROOT as ROOT,RUNTIME_DIR
from tools.scene import snapshot
from tools.pose_goal import measured_controlled_tool
from tools.visual_mobile_workspace import config
from rby1_mobile_manipulation.runtime import command_lock,atomic_json
from rby1_mobile_manipulation.adapters.sdk import LocalSdk
from rby1_mobile_manipulation.core.pose_controller import PoseController
from rby1_mobile_manipulation.core.pose_policy import rotation_quaternion
from rby1_mobile_manipulation.core.torso_yaw_policy import segment_distance
from rby1_mobile_manipulation.core.base_workspace_policy import base_pose_velocity
from rby1_mobile_manipulation.models import ControlOptions

def ease(x):x=float(np.clip(x,0,1));return x*x*(3-2*x)
def torso_facing_error_deg(base,torso,target):
    direction=(np.linalg.inv(base)@target)[:2,3]-torso[:2,3]
    error=np.arctan2(direction[1],direction[0])-np.arctan2(torso[1,0],torso[0,0])
    return float(abs(np.degrees(np.arctan2(np.sin(error),np.cos(error)))))

class FrozenBlendController(PoseController):
    activation=0.
    def tracking_weight(self,weight):return self.activation
    def arm_posture_preference(self,q,base):return np.clip(.20*(self.preferred_arm-q[self.idx]),-.20,.20)
    def bounded_arm_velocity(self,velocity,q,base,jacobian,torso_velocity,dt):
        # Refine the same frozen pose once the stance and body have settled.
        # Seed from the measured arm to retain its current IK branch.
        if not self.base_active and np.max(np.abs(q[self.torso_idx]-self.terminal_torso))<.002:
            if not hasattr(self,'terminal_arm'):
                goal=np.linalg.inv(base)@self.terminal_target
                def residual(x):
                    trial=q.copy();trial[self.idx]=x;self.ds.set_q(trial);self.dyn.compute_forward_kinematics(self.ds)
                    t=self.tool.pose(self.dyn.compute_transformation(self.ds,0,1))
                    return np.r_[4*(t[:3,3]-goal[:3,3]),Rotation.from_matrix(goal[:3,:3]@t[:3,:3].T).as_rotvec()]
                solutions=[least_squares(residual,np.clip(seed,self.lower+.03,self.upper-.03),bounds=(self.lower+.03,self.upper-.03),max_nfev=200) for seed in (q[self.idx],self.preferred_arm)]
                solved=min(solutions,key=lambda x:np.linalg.norm(residual(x.x)))
                if np.linalg.norm(residual(solved.x))<.002:
                    self.terminal_arm=solved.x
                self.ds.set_q(q);self.dyn.compute_forward_kinematics(self.ds)
            if hasattr(self,'terminal_arm'):
                return np.clip((self.terminal_arm-self.qcommand)/dt,-.30,.30)
        return velocity
    def environment_guard(self,base,right,left):
        return min(segment_distance(a,b,c,d) for a,b in zip(right,right[1:]) for c,d in zip(left,left[1:]))<.12

def plan_approach_route(base, target, desired_base):
    from tools.usv_global_path import plan

    forward=desired_base[:2,0]
    anchor=float((target[:2,3]-desired_base[:2,3])@forward)
    gate=(desired_base[:2,3]-(1.10-anchor)*forward).tolist()
    alignment=(desired_base[:2,3]-(1.60-anchor)*forward).tolist()
    offset = np.array([.228, 0.])
    start_axle = base[:2, 3] + base[:2, :2] @ offset
    alignment_axle = np.array(alignment) + desired_base[:2,:2]@offset
    gate_axle = np.array(gate) + desired_base[:2,:2]@offset
    route = plan(start_axle.tolist(), alignment_axle.tolist(), clearance=.65)
    if not route['success']:
        raise RuntimeError('Global plan failed: ' + str(route))
    final = plan(alignment_axle.tolist(), gate_axle.tolist(), clearance=.65)
    if not final['success']:
        raise RuntimeError('Aligned handoff corridor blocked')
    route['waypoints_world'] += final['waypoints_world'][1:]
    route['goal_world'] = gate
    route['alignment_world'] = alignment
    route['length_m'] += final['length_m']
    route['independent_clearance_m'] = min(route['independent_clearance_m'], final['independent_clearance_m'])
    route['reference_offset_base_m'] = offset.tolist()
    route['tracking_reference'] = 'drive_axle_midpoint'
    return route


def first_blocked_footprint_point(base, map_image):
    from tools.usv_global_path import grid

    height, width = map_image.shape
    for bx in np.linspace(-.335, .328, 28):
        for by in np.linspace(-.29, .29, 25):
            point = base[:2, 3] + base[:2, :2] @ np.array([bx, by])
            col, row = grid(point, height)
            in_bounds = 0 <= row < height and 0 <= col < width
            pixel = int(map_image[row, col]) if in_bounds else None
            if pixel != 254:
                return dict(base_xy_m=[float(bx), float(by)], world_xy_m=point.tolist(),
                            map_cell_col_row=[col, row], pixel_value=pixel, in_bounds=in_bounds)
    return None


def forward_footprint_clearance(base, map_image, horizon_m, local_points):
    """Distance to the first blocked grid cell swept along the current heading."""
    from tools.usv_global_path import ORIGIN, RES

    height, width = map_image.shape
    world = base[:2, 3] + local_points @ base[:2, :2].T
    coordinates = (world - ORIGIN) / RES
    cells = np.floor(coordinates).astype(int)
    direction = base[:2, 0] / RES
    sign = np.sign(direction).astype(int)
    with np.errstate(divide='ignore', invalid='ignore'):
        interval = np.where(sign != 0, np.abs(1. / direction), np.inf)
        crossing = np.where(sign != 0, (cells + (sign > 0) - coordinates) / direction, np.inf)
    clearance = horizon_m
    while True:
        active = np.min(crossing, axis=1) <= clearance
        if not np.any(active):
            return clearance
        # Check both neighboring cells at corner crossings as well as the diagonal.
        distances = np.min(crossing, axis=1)
        simultaneous = np.isclose(crossing, distances[:, None], atol=1e-10, rtol=0.)
        for axes in ([True, False], [False, True], [True, True]):
            hit = active & np.all(~np.asarray(axes) | simultaneous, axis=1)
            neighbor = cells[hit] + np.asarray(axes) * sign
            col, y = neighbor.T
            inside = (0 <= col) & (col < width) & (0 <= y) & (y < height)
            free = inside.copy()
            free[inside] = map_image[height - 1 - y[inside], col[inside]] == 254
            if np.any(~free):
                clearance = min(clearance, float(np.min(distances[hit][~free])))
        cells[active] += simultaneous[active] * sign
        crossing[active] += np.where(simultaneous[active], interval, 0.)



def read_footprint_map():
    from tools.usv_global_path import MAP, MAP_CONFIG, RES
    from PIL import Image
    from scipy.ndimage import distance_transform_edt

    png_path = (MAP/'pantry_map.png').resolve()
    yaml_path = (MAP/'pantry_map.yaml').resolve()
    png_bytes = png_path.read_bytes()
    with Image.open(BytesIO(png_bytes)) as image:
        map_image = np.array(image.convert('L'))
    map_clearance = distance_transform_edt(map_image==254)*RES
    map_inputs = dict(png_path=str(png_path), png_sha256=sha256(png_bytes).hexdigest(),
                      yaml_path=str(yaml_path), yaml_sha256=sha256(yaml_path.read_bytes()).hexdigest(),
                      resolution_m=RES, origin=MAP_CONFIG['origin'],
                      image_shape_rows_cols=list(map_image.shape))
    return map_image, map_clearance, map_inputs


def main(argv=None, *, prepared_sdk=None, prepared_motion=None, footprint_map=None,
         before_start=None, preflight_only=False, manipulation_executor=None):
    p=argparse.ArgumentParser();p.add_argument('--global-route',action='store_true');p.add_argument('--timeout',type=float,default=420);p.add_argument('--name',default='trial1');p.add_argument('--plan',default='facing_plan.json');p.add_argument('--progressive',action='store_true',default=True);p.add_argument('--legacy-full-pose',dest='progressive',action='store_false');p.add_argument('--yellow-place-detection',type=Path);p.add_argument('--remote-sequence',action='store_true');p.add_argument('--cart-disposal',action='store_true');p.add_argument('--speed-profile',type=Path);p.add_argument('--remote-profile',type=Path)
    p.add_argument('--descend-diagnostic-retime', action='store_true')
    p.add_argument('--skill-output', type=Path)
    p.add_argument('--command-lock-fd', type=int)
    a=p.parse_args(argv)
    if (prepared_sdk is not None or before_start is not None or preflight_only) and a.skill_output is None:
        p.error('Prepared execution requires skill output and an inherited lock')
    if (a.skill_output is None) != (a.command_lock_fd is None):
        p.error('Skill output and inherited lock must be supplied together')
    if a.descend_diagnostic_retime and (not a.yellow_place_detection or a.remote_sequence or a.cart_disposal):
        p.error('--descend-diagnostic-retime requires the short yellow-box task')
    root=ROOT/'verification/frozen_blend_20261023';out=a.skill_output or root/a.name;out.mkdir(parents=True,exist_ok=True)
    stop=Path(os.environ['RBY1_SKILL_STOP_PATH']) if a.skill_output else RUNTIME_DIR/'stop_frozen_blend'
    if not a.skill_output:stop.unlink(missing_ok=True)
    stop_paths = (stop, RUNTIME_DIR/'stop_frozen_blend', RUNTIME_DIR/'stop_pick_place') if a.skill_output else (stop,)
    def stop_requested():
        return any(path.exists() for path in stop_paths)
    frozen_path = Path(os.environ.get('RBY1_FROZEN_CANDIDATE', RUNTIME_DIR/'perception/frozen_topdown/current.json'))
    plan=json.loads((root/a.plan).read_text());selected=plan['selected'];frozen=json.loads(frozen_path.read_text())
    if os.environ.get('RBY1_GATEWAY_SOCKET') and plan['candidate_id'] != frozen['id']:
        raise RuntimeError('Blending plan and frozen ROS candidate disagree')
    target=np.array(frozen['pregrasp_pose_world']);desired_base=np.array(selected['base_world']);terminal_yaw=math.atan2(desired_base[1,0],desired_base[0,0]);cfg,pose,ref=config()
    anchor=selected['anchor_forward_m'];lateral=selected.get('anchor_lateral_m',-.30);cfg.update(preferred_target_xy_m=[anchor,lateral],base_position_tolerance_m=.002,base_yaw_tolerance_rad=.003,max_base_speed_m_s=.25,max_joint_speed_rad_s=1.0,max_joint_acceleration_rad_s2=2.0,base_command_acceleration_m_s2=.35,base_command_yaw_acceleration_rad_s2=.7,position_tolerance_m=.005,orientation_tolerance_deg=1.5,tracking_height_range_m=[.75,1.4],max_ee_linear_speed_m_s=.22,ee_reference_speed_m_s=.22,ee_reference_acceleration_m_s2=.4,orientation_reference_speed_rad_s=.50,orientation_reference_acceleration_rad_s2=.8,dls_damping=.025,sdk_send_period_s=.02,sdk_control_hold_time_s=.40)
    from tools.task_speed_profile import load_profile,apply_reach_config
    speed_profile=(load_profile(a.speed_profile) if a.yellow_place_detection or a.speed_profile else dict(base=1.,reach=1.,transport=1.,label='legacy_baseline'));apply_reach_config(cfg,speed_profile);execution_rate=speed_profile.get('execution_rate',1.);atomic_json(out/'speed_profile.json',speed_profile)
    cfg['workspace_enter']={'x':[anchor-.025,anchor+.025],'y':[lateral-.03,lateral+.03],'yaw_rad':.10};cfg['workspace_exit']={'x':[anchor-.06,anchor+.07],'y':[lateral-.09,lateral+.09],'yaw_rad':.18}
    samples=[];first_arm=None;first_reach=None;first_base_stop=None;overlap=0;failure=None;sdk=None;last=None;m=None
    footprint_fault = None
    remote_wired = bool(os.environ.get('RBY1_GATEWAY_SOCKET'))
    approach_ticks = []
    short_preparation = None
    with command_lock(a.command_lock_fd):
      try:
        sdk=prepared_sdk if prepared_sdk is not None else LocalSdk(cfg)
        if prepared_sdk is not None:
            sdk.config = cfg
            sdk.initial = sdk.state()
        q0=np.asarray(sdk.initial.position).copy();ai=list(sdk.model.right_arm_idx);ti=list(sdk.model.torso_idx);scene=snapshot();scene['visual_goal']=dict(scene['visual_goal'],world_position_m=target[:3,3].tolist(),orientation_xyzw=rotation_quaternion(target[:3,:3]))
        controller_type=FrozenBlendController
        if a.progressive:
            from tools.progressive_pregrasp import ProgressivePregraspController
            controller_type=ProgressivePregraspController
        if a.yellow_place_detection:
            from tools.clearance_pregrasp import ClearancePregraspController
            controller_type=ClearancePregraspController
        core=controller_type(sdk.dynamics,sdk.model,sdk.initial,scene,cfg,pose,ref,ControlOptions(False,False,False),now=scene['simulation_time_s'],wall_time=time.time());core.reference_yaw=terminal_yaw;core.base_active=True;core.preferred_arm=np.array(selected['right_arm_rad']);torso_goal=np.array(selected['torso_joint_rad']);torso_cmd=q0[ti].copy();body_progress=0.;core.terminal_target=target;core.terminal_torso=torso_goal
        from tools.smooth_base_stop import SmoothBaseStop
        base_stop = SmoothBaseStop(cruise=cfg['max_base_speed_m_s'],
                                   stop_tolerance_m=cfg['base_position_tolerance_m'],
                                   **cfg['terminal_base_braking_provisional'])
        previous_sim=scene['simulation_time_s'];handoff=None;handoff_status={}
        footprint_points = np.array([(x, y) for x in np.linspace(-.335, .328, 28)
                                     for y in np.linspace(-.29, .29, 25)])

        if a.global_route:
            from tools.global_handoff import GlobalHandoff
            route = plan_approach_route(np.array(scene['world_transforms']['base']), target, desired_base)
            if not preflight_only:
                atomic_json(RUNTIME_DIR/'usv_global/navigation_path.json',route)
            atomic_json(out/'global_plan.json',route)
            handoff=GlobalHandoff(route,target[:3,3],desired_base,speed_scale=speed_profile['base'],execution_rate=execution_rate)
            from tools.usv_global_path import grid
            map_image, map_clearance, map_inputs = footprint_map if footprint_map is not None else read_footprint_map()
        if a.yellow_place_detection:
            # Initialize once before driving, on the existing owner's SDK.
            # Arrival must not import the executor or connect a disposable SDK.
            preparation_started=time.time()
            from tools.physical_pick_place import Manipulator
            from tools.yellow_can_trial import execute_integrated
            if a.remote_sequence:
                from tools.remote_can_sequence import execute_remote_sequence as execute_integrated
            if a.cart_disposal:
                from tools.cart_disposal import execute_integrated
            if manipulation_executor is not None:execute_integrated=manipulation_executor
            from tools.remote_motion_profile import load as load_remote_profile
            physical_out=out/'pick_place';physical_out.mkdir(exist_ok=True)
            m=Manipulator(physical_out,start_stream=False,speed_scale=2.,sdk=sdk)
            m.descend_diagnostic_retime = a.descend_diagnostic_retime
            m.enable_adaptive_descent = not a.descend_diagnostic_retime
            m.stop_paths=stop_paths;m.speed_profile=speed_profile;m.remote_profile=load_remote_profile(a.remote_profile)
            atomic_json(physical_out/'remote_profile.json',m.remote_profile)
            atomic_json(physical_out/'executor_preparation.json',dict(started_wall_time_unix=preparation_started,finished_wall_time_unix=time.time(),before_base_motion=True,shared_sdk=True))
        if remote_wired and m is not None and m.remote_profile.get('unified_motion_speed'):
            from tools.short_motion_preparation import ShortMotionPreparation
            probe_q = q0.copy()
            probe_q[ai], probe_q[ti] = selected['right_arm_rad'], selected['torso_joint_rad']
            if prepared_motion is None:
                short_preparation = ShortMotionPreparation(sdk, probe_q)
            else:
                prepared_motion.verify_model(sdk, m.q, probe_q)
            m.short_motion_preparation = prepared_motion if prepared_motion is not None else short_preparation
        if remote_wired:
            from tools.thor_wired_path import check_wired_path
            check_wired_path(out/'wired_path_executor.json', sdk.address, require_sdk_socket=True)
            sdk.send_start_times = []
            manager = sdk.robot.get_control_manager_state()
            if manager.control_state != sdk.rby.ControlManagerState.ControlState.Idle:
                raise RuntimeError('SDK already has an active control owner')
        if a.skill_output:
            from tools.short_remote_io import check_target_age
            payload = json.loads((out.parent/'request.json').read_text())
            if stop_requested():
                raise RuntimeError('Skill stop requested')
            if before_start is not None:
                before_start()
            check_target_age(payload, Path(os.environ['RBY1_SOURCE_CLOCK_CALIBRATION']),
                             out/'target_age_before_sdk.json')
            if stop_requested():
                raise RuntimeError('Skill stop requested')
            sdk.stop_requested = stop_requested
            sdk.verify_final_hold = True
        if preflight_only:
            return
        sdk.start();start=time.monotonic();last_wall=start;last_log=0.;last_sim=None;stable=0;last_hand_check=0.
        ds=sdk.dynamics.make_state(['base','link_torso_5'],sdk.model.robot_joint_names);ds.set_q(q0);sdk.dynamics.compute_forward_kinematics(ds);initial_torso=np.array(sdk.dynamics.compute_transformation(ds,0,1))
        atomic_json(out/'status.json',{'phase':'STARTING','candidate_id':frozen['id'],'wall_time_unix':time.time()})
        last_advance = start
        while not stop_requested():
            tick=time.monotonic()
            if remote_wired:
                approach_ticks.append(tick)
            scene=snapshot()
            state_age_s = time.time() - scene['wall_time_unix']
            base_stop.require_fresh_state(state_age_s)
            if scene['simulation_time_s'] == last_sim:
                if tick - last_advance > .5:
                    raise RuntimeError('Simulation state stopped advancing during base approach')
                time.sleep(.01)
                continue
            last_advance = tick
            sim_dt=float(np.clip(scene['simulation_time_s']-previous_sim,0.,.15));previous_sim=scene['simulation_time_s']
            last_sim=scene['simulation_time_s'];dt=min(.15,max(.01,tick-last_wall));last_wall=tick;q=np.asarray(sdk.state().position);B=np.array(scene['world_transforms']['base']);rho=float(np.linalg.norm(target[:2,3]-B[:2,3]))
            if B[2,2]<.995 or abs(B[2,3])>.02:raise RuntimeError('Integrated base upright guard')
            if a.yellow_place_detection and tick-last_hand_check>.15:
                from tools.gripper import state as hand_state
                if hand_state().get('pantry_table_contacts'):raise RuntimeError('Hand contacts pantry furniture or box')
                last_hand_check=tick
            if a.yellow_place_detection and handoff is not None:
                blocked = first_blocked_footprint_point(B, map_image)
                if blocked is not None:
                    footprint_fault = dict(wall_time_unix=time.time(),
                                           scene_wall_time_unix=scene.get('source_wall_time_unix', scene['wall_time_unix']),
                                           simulation_time_s=scene['simulation_time_s'],
                                           base_world=B.tolist(), point=blocked, map=map_inputs)
                    raise RuntimeError('Base oriented footprint map overlap')
            local_base=desired_base[:2,:2].T@(B[:2,3]-desired_base[:2,3])
            if (handoff is None or handoff.weight>.99) and (local_base[0]>.04 or not -.10<local_base[1]<1.15):raise RuntimeError('Outside bounded table approach envelope')
            core.activation=ease((.90-rho)/.25) if a.yellow_place_detection else (ease((1.25-rho)/.40) if a.progressive else ease((1.70-rho)/.60))
            if handoff is not None:
                nav_v,nav_w,handoff_status=handoff.step(B,sim_dt)
                col,row=grid(B[:2,3],len(map_image))
                clearance=float(map_clearance[row,col]) if 0<=row<len(map_image) and 0<=col<map_image.shape[1] else 0.
                if clearance<.33:raise RuntimeError('Measured base map clearance below 33cm')
                handoff_status['measured_map_clearance_m']=clearance
                core.activation*=handoff.weight
            scene['visual_goal']=dict(scene['visual_goal'],world_position_m=target[:3,3].tolist(),orientation_xyzw=rotation_quaternion(target[:3,:3]))
            command=core.step(q,scene,now=scene['simulation_time_s'],wall_time=time.time())
            body_rate=.30*speed_profile['reach']*execution_rate/max(float(np.max(np.abs(torso_goal-q0[ti]))),1e-6)
            body_progress+=float(np.clip(core.previous_weight-body_progress,-body_rate*sim_dt,body_rate*sim_dt))
            torso_cmd=q0[ti]+body_progress*(torso_goal-q0[ti]);command=replace(command,torso=torso_cmd.copy())
            ds.set_q(q);sdk.dynamics.compute_forward_kinematics(ds);torso_pose=np.array(sdk.dynamics.compute_transformation(ds,0,1))
            torso_xy_error = float(np.linalg.norm(torso_pose[:2,3]-initial_torso[:2,3]))
            if torso_xy_error>.03:raise RuntimeError('Torso XY alignment guard')
            cap=.25*speed_profile['base']*execution_rate if a.progressive else (.08+.17*ease((rho-1.0)/.4))
            vdes,wdes,_,_,_=base_pose_velocity(B,target[:3,3],terminal_yaw,cfg)
            brake_limit = None
            footprint_clearance = None
            if a.progressive:
                # Finish lateral steering early and blend continuously into the
                # final heading while the arm takes over; no terminal yaw phase.
                remaining=-float(local_base[0]);dx=float(local_base[1])
                yaw=np.arctan2(B[1,0],B[0,0]);steer=ease((remaining-.10)/.9)
                heading=terminal_yaw-np.arctan2(dx,.65)*steer
                error=np.arctan2(np.sin(heading-yaw),np.cos(heading-yaw))
                if a.yellow_place_detection and handoff is not None:
                    brake_horizon = base_stop.stopping_distance(base_stop.cruise, state_age_s) + base_stop.footprint_reserve_m
                    footprint_clearance = forward_footprint_clearance(B, map_image, brake_horizon, footprint_points)
                measured_speed = max(core.raw_v, core.measured_v) if remaining > cfg['base_position_tolerance_m'] else max(
                    (core.raw_v, core.measured_v), key=abs)
                brake_limit = base_stop.step(remaining, measured_speed, state_age_s=state_age_s,
                                             footprint_clearance_m=footprint_clearance)
                vdes = brake_limit * max(0., np.cos(error))**2
                wdes=float(np.clip(1.8*execution_rate*error,-.35*execution_rate,.35*execution_rate))
                if base_stop.stopped:
                    core.base_active=False;vdes=wdes=0.
                else:core.base_active=True
            if handoff is not None:
                alpha=handoff.weight;vdes=(1-alpha)*nav_v+alpha*vdes;wdes=(1-alpha)*nav_w+alpha*wdes
                if alpha<.999:core.base_active=True
            if not core.base_active or command.status.get('torso_guard_active') or command.status.get('environment_guard_active'):vdes=wdes=0.
            previous_v=getattr(core,'executed_v',0.);previous_w=getattr(core,'executed_w',0.)
            base_accel=cfg['base_command_acceleration_m_s2'];yaw_accel=cfg['base_command_yaw_acceleration_rad_s2'];yaw_cap=min(.7,.35*speed_profile['base'])*execution_rate
            vx = float(np.clip(np.clip(vdes,-cap,cap),previous_v-base_accel*dt,previous_v+base_accel*dt))
            if brake_limit is not None:
                vx = min(vx, brake_limit)
            command=replace(command,vx=vx,wz=float(np.clip(np.clip(wdes,-yaw_cap,yaw_cap),previous_w-yaw_accel*dt,previous_w+yaw_accel*dt)));core.executed_v=command.vx;core.executed_w=command.wz
            sdk.send(command)
            actual=measured_controlled_tool(scene);pe=float(np.linalg.norm(actual[:3,3]-target[:3,3]));ae=float(np.degrees(np.arccos(np.clip((np.trace(actual[:3,:3].T@target[:3,:3])-1)/2,-1,1))));arm_change=float(np.max(np.abs(q[ai]-q0[ai])));base_err=float(np.linalg.norm(B[:2,3]-desired_base[:2,3]))
            record={'joint_position_rad':q.tolist(),'right_arm_target_rad':np.asarray(command.right_arm).tolist(),'torso_target_rad':np.asarray(command.torso).tolist(),'sender_count':len(sdk.sender_times),'sender_recent_gap_s':(sdk.sender_times[-1]-sdk.sender_times[-2]) if len(sdk.sender_times)>1 else None,'elapsed_s':tick-start,'simulation_time_s':scene['simulation_time_s'],'wall_time_unix':time.time(),'phase':command.status['phase'],'base_xy_m':B[:2,3].tolist(),'horizontal_target_distance_m':rho,'position_error_m':pe,'orientation_error_deg':ae,'base_position_error_m':base_err,'arm_weight':core.previous_weight,'arm_joint_change_max_deg':float(np.degrees(arm_change)),'vx_m_s':command.vx,'wz_rad_s':command.wz,'base_active':core.base_active,'torso_height_m':float(torso_pose[2,3]),'torso_target_facing_error_deg':torso_facing_error_deg(B,torso_pose,target),'torso_yaw_joint_deg':float(np.degrees(q[ti[-1]])),'collision_guard':bool(command.status.get('torso_guard_active',False) or command.status.get('environment_guard_active',False)),'controller_status':command.status,'handoff_progress':getattr(core,'handoff_progress',1.),'orientation_weight':getattr(core,'orientation_weight',1.),'reference_error_m':float(np.linalg.norm(core.ee_reference.position-target[:3,3]))}
            if remote_wired:
                record.update(monotonic_s=tick, torso_xy_error_m=torso_xy_error,
                              torso_progress=body_progress, base_raw_speed_m_s=core.raw_v,
                              base_measured_speed_m_s=core.measured_v)
            if brake_limit is not None:
                record['base_braking'] = dict(remaining_m=remaining, footprint_clearance_m=footprint_clearance,
                                              speed_limit_m_s=brake_limit, state_age_s=state_age_s)
            record.update(handoff_status);samples.append(record);last=record
            if first_reach is None:
                with (out/'motion.jsonl').open('a') as motion_log:motion_log.write(json.dumps(record)+'\n')
            if first_arm is None and arm_change>np.deg2rad(2):first_arm=dict(record)
            if abs(command.vx)>.01 and arm_change>np.deg2rad(2):overlap+=1
            if first_base_stop is None and first_arm and not record['base_active'] and abs(command.vx)<.005:first_base_stop=dict(record)
            good=pe<.005 and ae<1.5 and not record['base_active'] and abs(command.vx)<.005
            if a.yellow_place_detection:good=good and abs(core.measured_v)<.01 and abs(core.measured_w)<.03
            if a.progressive:good=good and core.handoff_progress>=1.
            stable=stable+1 if good else 0
            if stable>=8 and first_reach is None:
                first_reach=dict(record);result={'passed':True,'candidate_id':frozen['id'],'approach_policy':'progressive_reach' if a.progressive else 'legacy_full_pose','selected_terminal':selected,'first_arm_motion':first_arm,'first_base_stop':first_base_stop,'first_reached':first_reach,'base_arm_overlap_samples':overlap,'scope':'Measured frozen full-pose pregrasp arrival with overlapping base/arm motion; no grasp or finger close; controller remains holding.'};atomic_json(out/'result.json',result);print('REACHED '+json.dumps(result),flush=True)
                if a.yellow_place_detection:
                    m.q=np.array(sdk.state().position);m.B=np.array(snapshot()['world_transforms']['base'])
                    atomic_json(physical_out/'pregrasp_handoff.json',dict(reached_wall_time_unix=first_reach['wall_time_unix'],handoff_wall_time_unix=time.time(),executor_preinitialized=True,shared_sdk=True))
                    try:
                        placed=execute_integrated(m,a.yellow_place_detection)
                        if m.remote_profile.get('cart_sink_session_file'):
                            from tools.cart_sink_session import continue_after_cart
                            continue_after_cart(m,Path(m.remote_profile['cart_sink_session_file']))
                        m.phase='HOLD_READY'
                        atomic_json(out/'integrated_result.json',dict(passed=placed['passed'],blending=result,pick_place=placed,same_sdk_stream=True));print('PLACED '+json.dumps(placed),flush=True)
                        while not os.environ.get('RBY1_GATEWAY_SOCKET') and not a.cart_disposal and not (stop.exists() or (RUNTIME_DIR/'stop_pick_place').exists()):
                            try:m.wait(.3)
                            except RuntimeError:
                                if stop.exists() or (RUNTIME_DIR/'stop_pick_place').exists():break
                                raise
                    finally:m.log.close()
                    break
            if tick-last_log>2:print(json.dumps(record),flush=True);atomic_json(out/'status.json',record);last_log=tick
            if first_reach is None and tick-start>a.timeout:raise RuntimeError('Pregrasp approach timeout')
            if first_reach is not None and (pe>.03 or ae>10):raise RuntimeError('Reached hold drift')
            if frozen_path.exists() and json.loads(frozen_path.read_text())['id']!=frozen['id']:raise RuntimeError('Frozen target explicitly revised; rearm required')
            time.sleep(max(0,.05-(time.monotonic()-tick)))
      except Exception as exc:
        failure = str(exc)
        result = dict(passed=False, error=failure, last=last, first_arm_motion=first_arm,
                      base_arm_overlap_samples=overlap)
        if footprint_fault is not None:
            result['footprint_fault'] = footprint_fault
        atomic_json(out/'result.json', result)
        print('ERROR '+failure, flush=True)
      finally:
        had_stream = sdk is not None and sdk.stream is not None
        try:
            try:
                if a.skill_output:
                    from tools.skill_stop import record_shutdown_phase
                    record_shutdown_phase(out.parent, 'SDK_CLEANUP', motion_active=had_stream)
            finally:
                if sdk is not None:
                    sdk.close()
            if sdk is not None:
                (out/'sender_times.json').write_text(json.dumps(sdk.sender_times))
                if hasattr(sdk, 'send_start_times'):
                    atomic_json(out/'sender_start_times.json', sdk.send_start_times)
        finally:
            try:
                if m is not None and not m.log.closed:
                    m.log.close()
            finally:
                if short_preparation is not None:
                    short_preparation.close()
        if remote_wired:
            atomic_json(out/'approach_loop_times.json', approach_ticks)
            if m is not None and hasattr(m, 'stage_timings'):
                atomic_json(m.out/'stage_timings.json', m.stage_timings)
        (out/'history.json').write_text(json.dumps(samples));atomic_json(out/'stopped.json',{'error':failure,'wall_time_unix':time.time()})
        if a.skill_output:
            atomic_json(out/'skill_cleanup.json', dict(
                sdk_cleanup_complete=True, sdk_stream_started=had_stream,
                measured_hold_confirmed=had_stream and getattr(sdk, 'verify_final_hold', False),
                holding_object_possible=m is not None and (m.loaded or m.phase.startswith(('CLOSE', 'RELEASE')))))
    if failure:raise RuntimeError(failure)
if __name__=='__main__':main()
