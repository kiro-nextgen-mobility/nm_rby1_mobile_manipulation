"""Can-to-cart extension of the verified table pick, Nav2 transfer, and SDK blend."""
from rby1_mobile_manipulation.adapters.sim_json import read_sim_json
import json,math,time
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from tools.context import CONFIG_DIR,RUNTIME_DIR
from tools.scene import snapshot
from tools.pose_goal import measured_controlled_tool
from tools.gripper import command as hand_command,state as hand_state
from tools.weekend_manipulation import endpoint_candidates,checked_joint_path
from tools.cart_collision_guard import CartWorkGuard
from tools.docked_place_blend import DockedPlaceBlend
from tools.apply_yaw_z_place import body
from rby1_mobile_manipulation.runtime import atomic_json


def station_from_camera(cavity):
    point=np.array(cavity['position_world_m'],float)
    if point.shape!=(3,) or not np.all(np.isfinite(point)) or cavity.get('source_camera')!='cart' or cavity.get('uses_simulator_object_poses') is not False:
        raise ValueError('Current calibrated cart camera evidence is required')
    # Approach from the open north side. Facing south puts the left bin on
    # the right shoulder side and avoids a trip around the cart to its rear.
    work=np.r_[point[:2]+[.22,.74],-np.pi/2];gate=work.copy();gate[1]+=.412
    # Preserve the nominal entry used by the completed rate-1 episode.
    return dict(work_pose=work.tolist(),gate_pose=gate.tolist(),nav2_entry_distance_m=.25)


class CartDockBlend(DockedPlaceBlend):
    """Use the existing cubic base/arm blend with a checked downward-leaning wrist."""
    def __init__(self,m,cavity,start_base,work_pose):
        self.start=np.array(start_base).copy();self.finish=self.start.copy();self.finish[:2,3]=work_pose[:2]
        self.finish[:3,:3]=Rotation.from_euler('z',work_pose[2]).as_matrix();self.delta=self.finish[:2,3]-self.start[:2,3];self.length2=float(self.delta@self.delta)
        if self.length2<.03**2:raise RuntimeError('No remaining cart docking segment for blending')
        saved_B=m.B.copy();saved_guard=getattr(m,'work_table_guard',None);start_q=m.q.copy();self.torso_yaw_fixed=False
        m.fixed_torso_for_ik=False;m.place_z_only=False;m.torso_posture_limits_deg=[2,35,70,35,2,40]
        # The mouth is already reachable from carry height. An unconstrained
        # knee seed unnecessarily lowered the torso and amplified unequal
        # joint tracking lag during docking; keep this feasible height.
        m.place_torso_height_m=float(body(m,start_q)[2,3])
        # Keep the held can clear of the near rim throughout the moving blend,
        # including measured grasp/arm tracking error at the faster setting.
        target=np.array(cavity['position_world_m']);target[2]+=.18
        rejected=[];chosen=None
        try:
            m.B=self.finish;station=station_from_camera(cavity);guard=CartWorkGuard(m,work_pose,station['gate_pose']);guard.check_held_can=True
            m.work_table_guard=guard
            for tilt in (50.,45.,55.):
                try:solutions=endpoint_candidates(m,target,seed=start_q,tilt_deg=tilt)
                except RuntimeError as exc:rejected.append(str(exc));continue
                for _,end,pose in solutions:
                    checks=[]
                    try:
                        for a in np.linspace(0,1,81):
                            B=self.start.copy();B[:2,3]=(1-a)*self.start[:2,3]+a*self.finish[:2,3]
                            q=start_q+a*a*(3-2*a)*(end-start_q);diagnostic=guard.check(B,q);torso=body(m,q)
                            if np.linalg.norm(torso[:2,3]-m.torso_xy_reference)>.004 or torso[2,2]<math.cos(math.radians(1.2)):raise RuntimeError('Cart blend torso XY/level constraint')
                            checks.append(dict(progress=float(a),minimum_gap_m=min(diagnostic['minimum_gap_m'],diagnostic.get('held_can_capsule_gap_m',float('inf'))),robot_gap_m=diagnostic['minimum_gap_m'],held_can_gap_m=diagnostic.get('held_can_capsule_gap_m')))
                        chosen=(end,pose,checks,guard,tilt);break
                    except RuntimeError as exc:rejected.append(str(exc))
                if chosen is not None:break
            if chosen is None:raise RuntimeError('No natural native-surface-clear cart dock blend: '+str(rejected))
            end,pose,self.checks,guard,self.tilt_deg=chosen;self.progress=np.linspace(0,1,81)
            self.q=np.array([start_q+a*a*(3-2*a)*(end-start_q) for a in self.progress]);self.above=pose.copy();self.release=pose.copy()
            m.place_torso_height_m=float(body(m,end)[2,3]);m.destination_work_guard=guard
            atomic_json(m.out/'cart_dock_candidate.json',dict(tilt_deg=self.tilt_deg,rejections=rejected,end_joint_rad=end.tolist(),above_world=pose.tolist(),source='Camera mouth center; downward wrist lean shortens reach without chest translation'))
        finally:m.B=saved_B;m.work_table_guard=saved_guard


def place_cart(m,cavity,defer_return=False):
    m.B=np.array(snapshot()['world_transforms']['base']);m.q=np.array(m.sdk.state().position);m.fixed_torso_for_ik=False;m.place_z_only=False
    current=measured_controlled_tool(snapshot());above,release=m.pending_place_poses;del m.pending_place_poses
    correction=m.cartesian(current,above,m.q)
    for q in correction:m.work_table_guard.check(m.B,q)
    if np.linalg.norm(current[:3,3]-above[:3,3])>.003:m.execute(correction,'CART_FINAL_ARM_CORRECTION')
    m.phase='RELEASE_CART';m.loaded=False;hand_command('open');m.wait(1.0);m.work_table_guard.check_held_can=False
    from tools.remote_can_sequence import ready_goal
    ready=ready_goal(m);start=m.q.copy();rejections=[]
    try:back=checked_joint_path(m,ready)
    except RuntimeError as exc:
        rejections.append(str(exc));pose=measured_controlled_tool(snapshot());high=pose.copy();high[2,3]+=.08
        up=m.cartesian(pose,high,m.q)
        for q in up:m.work_table_guard.check(m.B,q)
        back=checked_joint_path(m,ready,start=up[-1]);back=up+back
    atomic_json(m.out/'cart_ready_return.json',dict(rejections=rejections,path=[q.tolist() for q in back]))
    if defer_return:
        m.cart_return_path=back
    else:
        m.execute(back,'CART_READY_RETURN');m.wait(.6)
    from tools.cart_outcome import evaluate
    qa=read_sim_json('rby1_pantry_state.json','rby1-research-isaac61');can=next(o for o in qa['two_tables']['objects']if o['id']==m.object_id)
    result=dict(evaluate(cavity,can,object_attachment=hand_state().get('object_attachment')),camera_target=cavity['position_world_m'],ready_return_deferred_to_moving_exit=bool(defer_return))
    atomic_json(m.out/'cart_place_result.json',result)
    if not result['passed']:raise RuntimeError('Released can is not settled inside the observed left cart cavity')
    return result


def execute_integrated(m,detection):
    """Called by the original blended source approach with the same SDK owner."""
    from tools.remote_can_sequence import rows_at,box_at,pick,ready_goal
    from tools.loaded_table_transfer import transfer
    profile=m.remote_profile;cavity=json.loads(Path(profile['cart_cavity_file']).read_text());station=station_from_camera(cavity)
    m.torso_posture_limits_deg=[2,22.5,45,22.5,2,40];m.cartesian_step_m=.004;m.speed_scale=2.;m.settle_time_s=.12
    m.minimum_grasp_confirmation_s=m.speed_profile.get('grip_confirm_s',.45);m.phase_speed_multiplier={}
    from tools.task_speed_profile import apply_reach_config
    from tools.task_speed_profile import apply_manipulation_policy
    apply_manipulation_policy(m)
    apply_reach_config(m.sdk.config,m.speed_profile);m.torso_xy_reference=body(m,ready_goal(m))[:2,3].copy()
    inputs=rows_at(detection);red=json.loads(Path(__import__('os').environ.get('RBY1_FROZEN_CANDIDATE',RUNTIME_DIR/'perception/frozen_topdown/current.json')).read_text());red['object_id']='red_can';source_box=box_at(inputs,'yellow box')
    m.navigation_config=json.loads((CONFIG_DIR/'base_navigation.json').read_text());m.navigation_config['stations']['cart']=station;m.dock_blend_factory=CartDockBlend
    events=[];m.object_id='red_can';start=snapshot()['simulation_time_s']
    try:
        events.append(dict(step='PICK_RED',result=pick(m,red,source_box,already_pregrasp=True)));atomic_json(m.out/'cart_progress.json',dict(events=events))
        events.append(dict(step='NAV2_AND_BLENDED_CART_DOCK',result=transfer(m,'table1','cart',m.out/'cart_transport',place_box=cavity)))
        events.append(dict(step='DISPOSE_LEFT_BIN',result=place_cart(m,cavity,defer_return=bool(profile.get('cart_sink_session_file')))))
        result=dict(passed=True,events=events,started_simulation_time_s=start,finished_simulation_time_s=snapshot()['simulation_time_s'],same_sdk_stream=True,object_attachment=False,destination='left cart trash bin')
        atomic_json(m.out/'cart_result.json',result);return result
    except Exception as exc:
        atomic_json(m.out/'cart_result.json',dict(passed=False,error=str(exc),events=events,object_attachment=False));m.fault_hold();raise
