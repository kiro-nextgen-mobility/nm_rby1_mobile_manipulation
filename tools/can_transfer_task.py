"""Compose the existing pick, checked Nav2 transfer and place capabilities."""
import json,math,os
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from tools.context import CONFIG_DIR
from tools.scene import snapshot
from tools.apply_yaw_z_place import body
from tools.docked_place_blend import DockedPlaceBlend
from tools.remote_can_sequence import rows_at,box_at,ready_goal,pick,place
from tools.loaded_table_transfer import transfer
from tools.task_speed_profile import apply_manipulation_policy,apply_reach_config
from tools.weekend_manipulation import StationGuard
from rby1_mobile_manipulation.runtime import atomic_json

class SourceStationGuard(StationGuard):
    """Preserve the table-only departure mask and check all nearby 3D furniture."""
    def __init__(self,m):
        from tools.table_work_stance import TableWorkGuard
        super().__init__(m)
        stance=[m.B[0,3],m.B[1,3],math.atan2(m.B[1,0],m.B[0,0])]
        self.table=TableWorkGuard(m,table_id='table1',work_pose=stance)
    @property
    def target_table_xy_bounds(self):return self.table.target_table_xy_bounds
    def target_table_map_mask(self,points,resolution=.05):return self.table.target_table_map_mask(points,resolution)
    def can_replace_map_check(self,B):return self.table.can_replace_map_check(B)

def configure(m):
    m.torso_posture_limits_deg=[2,22.5,45,22.5,2,40];m.cartesian_step_m=.004;m.speed_scale=2.;m.settle_time_s=.12
    m.minimum_grasp_confirmation_s=m.speed_profile.get('grip_confirm_s',.45);m.phase_speed_multiplier={}
    apply_manipulation_policy(m);apply_reach_config(m.sdk.config,m.speed_profile)
    m.torso_xy_reference=body(m,ready_goal(m))[:2,3].copy()

def observed_source_station(station,approach,candidate_id,B):
    """Keep the original attained-pose guard around the checked approach goal."""
    from tools.loaded_table_transfer import measured_departure_station
    if approach.get('candidate_id')!=candidate_id:
        raise RuntimeError('Departure station and observed pick candidate disagree')
    planned=np.asarray(approach['selected']['base_world'],float)
    if planned.shape!=(4,4) or not np.all(np.isfinite(planned)) or not np.allclose(planned[3],[0,0,0,1],atol=1e-9):
        raise ValueError('Invalid checked source base transform')
    if not np.allclose(planned[:3,:3].T@planned[:3,:3],np.eye(3),atol=1e-6) or np.linalg.det(planned[:3,:3])<.999999:
        raise ValueError('Checked source transform is not rigid')
    work=np.asarray(station['work_pose'],float);gate=np.asarray(station['gate_pose'],float)
    reverse=-float((gate[:2]-work[:2])@np.array([math.cos(work[2]),math.sin(work[2])]))
    selected=np.r_[planned[:2,3],math.atan2(planned[1,0],planned[0,0])]
    end=selected.copy();end[:2]-=reverse*np.array([math.cos(selected[2]),math.sin(selected[2])])
    return measured_departure_station(dict(station,work_pose=selected.tolist(),gate_pose=end.tolist()),B)

def destination(m,step,detection):
    nav=json.loads((CONFIG_DIR/'base_navigation.json').read_text());key=step['place_object_id'];guard=None
    if key=='sink_basket':
        from tools.cart_sink_session import WORK,GATE,SinkDockGuard,base_at
        path=Path(detection)/'sink_frozen.json';box=json.loads(path.read_text())['objects']['sink basket']['container_geometry']
        nav['stations']['sink']=dict(work_pose=WORK,gate_pose=GATE,nav2_entry_distance_m=.35)
        saved=m.B;m.B=base_at(WORK)
        try:guard=SinkDockGuard(m)
        finally:m.B=saved
    elif key=='cart_left_bin':
        from tools.cart_disposal import station_from_camera
        box=json.loads(Path(m.remote_profile['cart_cavity_file']).read_text());nav['stations']['cart']=station_from_camera(box)
    else:box=box_at(rows_at(detection),key.replace('_',' '))
    return box,nav,guard

class SinkPlaceBlend(DockedPlaceBlend):
    """Existing cubic blend with the full sink station collision guard."""
    def __init__(self,m,box,start_base,work_pose):
        super().__init__(m,box,start_base,work_pose,allow_torso_yaw=True)
        guard=m.destination_work_guard
        for a,q in zip(self.progress,self.q):
            B=self.start.copy();B[:2,3]+=a*self.delta
            guard.check(B,q)

def preflight_destination(m,step,detection,carry_q):
    """Check the destination approach, release and common return before motion."""
    saved_B=m.B.copy();saved_q=m.q.copy();saved_guard=getattr(m,'work_table_guard',None)
    try:
        box,nav,guard=destination(m,step,detection);station=nav['stations'][step['destination_station_id']]
        m.q=np.asarray(carry_q).copy();B=np.eye(4);B[:2,3]=station['gate_pose'][:2]
        B[:3,:3]=Rotation.from_euler('z',station['gate_pose'][2]).as_matrix();m.B=B
        if step['place_object_id']=='cart_left_bin':
            from tools.cart_disposal import CartDockBlend
            blend=CartDockBlend(m,box,B,np.array(station['work_pose']))
        else:
            if guard is not None:m.destination_work_guard=guard
            blend=(SinkPlaceBlend if guard is not None else DockedPlaceBlend)(m,box,B,np.array(station['work_pose']))
        m.B=blend.finish;m.q=blend.q[-1].copy()
        if guard is not None:
            m.work_table_guard=guard
            lower=m.cartesian(blend.above,blend.release,m.q)
            for q in lower:guard.check(m.B,q)
            from tools.sink_fruit_task import ready_return_plan
            m.q=lower[-1].copy();m.ready_q=ready_goal(m);m.place_z_only=False
            margin=guard.minimum_gap_m
            try:
                guard.minimum_gap_m=margin+.003
                ready_return_plan(m)
            finally:guard.minimum_gap_m=margin
        atomic_json(m.out/'destination_preflight.json',dict(passed=True,before_motion=True,destination=step['place_object_id'],
          camera_derived_container=box,release_world=blend.release.tolist(),common_speed_profile=True))
    finally:
        m.B=saved_B;m.q=saved_q;m.work_table_guard=saved_guard

def place_sink(m,box):
    """Existing arm descent and counter-clear return, with the common ready goal."""
    from tools.pose_goal import measured_controlled_tool
    from tools.gripper import command as hand_command
    from tools.sink_fruit_task import ready_return_plan,return_ready
    m.B=np.array(snapshot()['world_transforms']['base']);m.q=np.array(m.sdk.state().position)
    current=measured_controlled_tool(snapshot());above,release=m.pending_place_poses;del m.pending_place_poses
    m.place_z_only=True
    lower=m.cartesian(current,release,m.q)
    for q in lower:m.work_table_guard.check(m.B,q)
    before=m.q.copy();m.q=lower[-1].copy();m.ready_q=ready_goal(m);m.place_z_only=False
    try:ready_return_plan(m)
    finally:m.q=before
    m.execute(lower,'LOWER_SINK_BASKET');m.loaded=False;m.phase='RELEASE_CAN';hand_command('open');m.wait(.6)
    return_ready(m)
    point=m.obj();corners=np.array(box['outer_rim_corners_xy_world_m'])
    inside=bool(np.all(point[:2]>corners.min(0)+.02) and np.all(point[:2]<corners.max(0)-.02)
      and box['observed_lower_surface_height_world_m']-.006<point[2]<box['opening_height_world_m'])
    if not inside:raise RuntimeError('Released can is outside the camera-observed sink basket')
    return dict(inside_basket=True,position_world_m=point.tolist(),common_ready=True)

def execute(m,detection):
    plan=json.loads(Path(m.remote_profile['task_plan_file']).read_text());step=plan['steps'][0]
    configure(m);m.object_id=step['pick_object_ids'][0]
    candidate=json.loads(Path(os.environ['RBY1_FROZEN_CANDIDATE']).read_text());candidate['object_id']=m.object_id
    source_label='yellow box' if step['source_station_id']=='table1' else 'pink box'
    source_box=box_at(rows_at(detection),source_label);events=[]
    def record(name,result):
        events.append(dict(step=name,result=result));atomic_json(m.out/'task_progress.json',dict(events=events))
    if step['source_station_id']=='table2':
        m.work_table_guard=SourceStationGuard(m)
    record('PICK',pick(m,candidate,source_box,already_pregrasp=True))
    box,nav,guard=destination(m,step,detection);m.navigation_config=nav
    if guard is not None:m.destination_work_guard=guard;m.dock_blend_factory=SinkPlaceBlend
    if step['place_object_id']=='cart_left_bin':
        from tools.cart_disposal import CartDockBlend
        m.dock_blend_factory=CartDockBlend
    if step['source_station_id']!=step['destination_station_id']:
        approach=json.loads((m.out.parent.parent/'blending_plan.json').read_text())
        source=observed_source_station(nav['stations'][step['source_station_id']],approach,candidate['id'],m.B)
        atomic_json(m.out/'source_departure_station.json',dict(station=source,candidate_id=candidate['id'],
          reference='camera-derived checked approach goal',automatic_base_realignment=False))
        record('TRANSFER',transfer(m,step['source_station_id'],step['destination_station_id'],m.out/'transport',place_box=box,source_station=source))
        m.mobile_mode=False
    elif hasattr(m,'pending_carry_path'):
        m.execute(m.pending_carry_path,'COMPACT_CARRY');del m.pending_carry_path
    if step['place_object_id']=='sink_basket':result=place_sink(m,box)
    elif step['place_object_id']=='cart_left_bin':
        from tools.cart_disposal import place_cart
        result=place_cart(m,box)
    else:result=place(m,box,step['place_object_id'])
    record('PLACE',result)
    from rby1_mobile_manipulation.adapters.sim_json import read_sim_json
    state=read_sim_json('rby1_pantry_state.json','rby1-research-isaac61')
    actual=next(o for o in state['two_tables']['objects'] if o['id']==m.object_id)
    if actual.get('kinematic_enabled') is not False:raise RuntimeError('Placed can is not a dynamic physical object')
    m.phase='HOLD_READY';report=dict(passed=True,events=events,object_id=m.object_id,destination=step['place_object_id'],
      same_sdk_stream=True,placement_verified=True,object_attachment=False,position_world_m=actual['position_world_m'])
    atomic_json(m.out/'task_result.json',report);return report
