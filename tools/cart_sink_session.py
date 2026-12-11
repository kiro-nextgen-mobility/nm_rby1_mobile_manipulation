"""Two camera/DB missions in one physical episode and one SDK command stream.

Only prepare() reads before the run. continue_after_cart() drives the actual
base; it never imports the scene initializer or writes an object/base pose.
"""
from rby1_mobile_manipulation.adapters.sim_json import read_sim_json
import json,math,time,copy
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from tools.context import CONFIG_DIR
from tools.scene import snapshot
from tools.weekend_manipulation import FruitManipulator,StationGuard
from tools.cart_collision_guard import CartWorkGuard,native_cart_boxes
from rby1_mobile_manipulation.runtime import atomic_json
from rby1_mobile_manipulation.models import ControlCommand

WORK=[6.75,-2.81,-math.pi/2]
GATE=[6.75,-2.20,-math.pi/2]

def common_ready(m):
    q=m.q.copy();pose=json.loads((CONFIG_DIR/'default_pose.json').read_text())
    for group,ix in [('torso',m.ti),('right_arm',m.ai),('left_arm',list(m.sdk.model.left_arm_idx))]:
        q[ix]=np.deg2rad(pose[group+'_deg'])
    return q

def base_at(pose,z=0.):
    B=np.eye(4);B[:3,:3]=Rotation.from_euler('z',pose[2]).as_matrix();B[:3,3]=[*pose[:2],z];return B

class CartExitGuard(CartWorkGuard):
    @property
    def target_table_xy_bounds(self):
        boxes=native_cart_boxes()
        return np.array([np.min([b['lo'][:2] for b in boxes],axis=0),np.max([b['hi'][:2] for b in boxes],axis=0)])

class SinkDockGuard(StationGuard):
    """3D check only in the explicit straight gate-to-work kitchen corridor."""
    def __init__(self,m):
        super().__init__(m);self.work_pose=np.array(WORK);self.gate_pose=np.array(GATE)
    def can_replace_map_check(self,B):
        B=np.asarray(B);yaw=math.atan2(B[1,0],B[0,0]);delta=B[:2,3]-self.work_pose[:2]
        return bool(-.66<delta@np.array([0.,-1.])<.025 and abs(delta[0])<.045
            and abs(math.atan2(math.sin(yaw-WORK[2]),math.cos(yaw-WORK[2])))<.12 and abs(B[2,3])<.02)

def prepare(out,text,database,*,frozen=None,speed_profile=None):
    """Freeze camera targets, resolve next command, preflight nominal branches."""
    from tools.weekend_semantic_session import sink_resolution
    from tools.sink_fruit_task import pick_plan,prepare_sequence
    out=Path(out);out.mkdir(parents=True,exist_ok=True)
    if frozen is None:
        from tools.weekend_perception import observe_sink
        frozen=observe_sink(out/'perception')
    resolution,dispatch=sink_resolution(text,frozen,out/'semantic',WORK,database_path=database)
    if set(resolution['selected_object_ids'])!={'apple','orange','lime'}:raise ValueError('This queued scenario requires the resolved three-fruit collection')
    folder=out/'nominal_preflight';folder.mkdir();m=FruitManipulator(folder,start_stream=False)
    try:
        if speed_profile is not None:
            from tools.task_speed_profile import apply_reach_config
            m.speed_profile=copy.deepcopy(speed_profile);apply_reach_config(m.sdk.config,m.speed_profile)
        atomic_json(out/'speed_profile.json',m.speed_profile)
        m.B=base_at(WORK);m.q=common_ready(m);m.ready_q=m.q.copy();m.work_table_guard=StationGuard(m)
        m.work_table_guard.check(m.B,m.q);m.endpoint_seed_records={}
        prior_path=CONFIG_DIR/'fruit_endpoint_priors.json'
        if prior_path.exists():
            prior=json.loads(prior_path.read_text())
            if np.max(abs(np.asarray(prior['nominal_work_pose'])-np.asarray(WORK)))<1e-6:
                m.endpoint_seed_priors={tuple(r['key']):[(x['score'],np.array(x['q']),np.array(x['pose'])) for x in r['solutions']] for r in prior['candidates']}
        first=pick_plan(m,dispatch['objects']['apple']);prepare_sequence(m,dispatch,('apple','orange','lime'),first)
        seeds=[dict(key=list(key),solutions=[dict(score=float(score),q=q.tolist(),pose=T.tolist()) for score,q,T in values]) for key,values in m.endpoint_seed_records.items()]
        atomic_json(out/'endpoint_seeds.json',seeds)
        from tools.cart_sink_motion import sink_approach_plan
        atomic_json(out/'first_approach.json',sink_approach_plan(m,first))
    finally:m.close()
    session=out/'session.json';atomic_json(session,dict(command=text,dispatch=str(out/'semantic/dispatch.json'),semantic=str(out/'semantic/resolution.json'),seeds=str(out/'endpoint_seeds.json'),first_approach=str(out/'first_approach.json'),work_pose=WORK,gate_pose=GATE,uses_simulator_object_poses_for_targets=False))
    return session

def require_common_left(m):
    goal=common_ready(m);indices=list(m.sdk.model.left_arm_idx)
    if np.max(abs(np.array(m.sdk.state().position)[indices]-goal[indices]))>math.radians(1.):
        raise RuntimeError('Start the episode in the single common ready pose; no late left-arm conversion is permitted')
    m.sdk.left_arm_hold=goal[indices].copy()


def finish_blended_pregrasp(m,approach):
    """Finish the already moving arm at actual arrival, without replaying folding."""
    from tools.weekend_manipulation import checked_joint_path
    grasp=np.array(approach.release);seed=np.array(approach.grasp_seed)
    end=m.solve(grasp,seed,torso_yaw=float(seed[m.ti[-1]]));m.work_table_guard.check(m.B,end)
    pre=grasp.copy();pre[2,3]+=.09;up=m.cartesian(grasp,pre,end)
    for q in up:m.work_table_guard.check(m.B,q)
    checked_joint_path(m,up[-1]);finish=[up[-1].copy()]
    return dict(grasp=grasp,pre=pre,approach=finish,descent=list(reversed([end]+up[:-1])),
        approach_stages=[('FINISH_PREGRASP',finish)],score=0.,rejections=[],approach_started_during_navigation=True)


def continue_after_cart(m,session_path):
    from tools.loaded_table_transfer import transfer
    from tools.sink_fruit_task import pick_plan,prepare_sequence,transfer_one
    await_prepared_session(m,session_path)
    session=json.loads(session_path.read_text());out=m.out/'cart_sink';out.mkdir();result=dict(passed=False,same_sdk_stream=True,base_teleport_between_missions=False,object_reset_between_missions=False)
    sink=None
    def transition(phase,**details):
        s=snapshot();row=dict(phase=phase,simulation_time_s=s['simulation_time_s'],wall_time_unix=s['wall_time_unix'],base_world=s['world_transforms']['base'],**details)
        with (out/'events.jsonl').open('a') as log:log.write(json.dumps(row,ensure_ascii=False)+'\n')
        atomic_json(out/'status.json',row)
    try:
        transition('CART_COMPLETED_NEXT_COMMAND_DISPATCH',command=session['command'],semantic=session['semantic'])
        m.sdk.set_command_sampler(None);m.loaded=False
        for name in ('grasp_relative','offset','fixed_blue_work_base_guard','left_hand_box_guard','dock_blend_factory','pending_carry_path','pending_place_poses','place_torso_height_m'):
            if hasattr(m,name):delattr(m,name)
        m.offset=None;m.q=np.array(m.sdk.state().position);m.B=np.array(snapshot()['world_transforms']['base'])
        source=np.r_[m.B[:2,3],math.atan2(m.B[1,0],m.B[0,0])];gate=source.copy();reverse=float(m.remote_profile.get('cart_exit_reverse_m',.85))
        if not .05<=reverse<=.85:raise ValueError('Cart reverse corridor out of bounds')
        gate[1]+=reverse
        m.work_table_guard=CartExitGuard(m,source,gate);require_common_left(m)
        if not hasattr(m,'cart_return_path'):raise RuntimeError('Cart return must be deferred to the moving exit')
        from tools.cart_sink_motion import CartReturnExit,SinkPickApproach
        moving_return=CartReturnExit(m,m.cart_return_path);del m.cart_return_path
        nav=copy.deepcopy(m.navigation_config);nav['stations']['cart']=dict(work_pose=source.tolist(),gate_pose=gate.tolist())
        nav['stations']['sink']=dict(work_pose=WORK,gate_pose=GATE,nav2_entry_distance_m=.35);m.navigation_config=nav
        prior_B=m.B.copy();m.B=base_at(WORK);m.destination_work_guard=SinkDockGuard(m)
        approach_plan=json.loads(Path(session['first_approach']).read_text());approach=SinkPickApproach(m,approach_plan,m.destination_work_guard,GATE,WORK,out)
        m.B=prior_B
        # Keep enough straight exit clearance for the forward-only Nav2 join.
        # Arm return still overlaps the first reverse prefix; this is motion,
        # never a stationary readiness or heading wait.
        m.remote_profile={**m.remote_profile,'preplan_docking':False,'curved_departure_lead_s':1.2}
        transition('EMPTY_HAND_NAV2_TO_SINK')
        result['navigation']=transfer(m,'cart','sink',out/'navigation',empty_hand=True,empty_return=moving_return,dock_approach=approach)
        if (result['navigation']['return_arm_base_overlap_samples']<3 or
                result['navigation']['arm_base_overlap_samples']<3 or
                not result['navigation']['common_ready_reached_during_exit']):
            raise RuntimeError('Required moving ready return / sink approach overlap was not achieved')
        transition('ACTUAL_SINK_ARRIVAL')
        # A new manipulation object borrows the SAME live command owner, with
        # clean per-task constraints. No simulator restart or initialization.
        folder=out/'sink';folder.mkdir();sink=FruitManipulator(folder,start_stream=False,sdk=m.sdk)
        if getattr(m,'short_motion_preparation',None) is not None:
            sink.short_motion_preparation=m.short_motion_preparation
        from tools.task_speed_profile import apply_reach_config
        sink.speed_profile=copy.deepcopy(m.speed_profile);apply_reach_config(sink.sdk.config,sink.speed_profile)
        planned_profile_path=Path(session_path).parent/'speed_profile.json'
        if planned_profile_path.exists() and json.loads(planned_profile_path.read_text())!=sink.speed_profile:
            raise RuntimeError('Sink preflight and execution must use the same shared speed profile')
        atomic_json(folder/'speed_profile.json',sink.speed_profile)
        sink.q=np.array(sink.sdk.state().position);sink.B=np.array(snapshot()['world_transforms']['base']);sink.ready_q=common_ready(sink)
        sink.work_table_guard=StationGuard(sink);sink.stop_paths=getattr(m,'stop_paths',[])
        sink._full_body_furniture_event_baseline_count=m._full_body_furniture_event_baseline_count
        frozen=json.loads(Path(session['dispatch']).read_text());seeds=json.loads(Path(session['seeds']).read_text())
        sink.endpoint_seed_cache={tuple(r['key']):[(x['score'],np.array(x['q']),np.array(x['pose'])) for x in r['solutions']] for r in seeds}
        sink.endpoint_seed_cache_only=True
        # Use the shared checked trajectory limits for carrying and the next
        # pick. Do not stretch these phases merely because they are at a sink.
        sink.phase='SINK_ARRIVAL_PREFLIGHT';sink.check();first=finish_blended_pregrasp(sink,approach);prepare_sequence(sink,frozen,('apple','orange','lime'),first)
        sink.pending_pick_plan=dict(object_id='apple',plan=first,future_place=sink.first_place_options)
        transition('FRUIT_COLLECTION_DISPATCH',objects=['apple','orange','lime'])
        items=[];start=snapshot()['simulation_time_s']
        for i,name in enumerate(('apple','orange','lime')):
            items.append(transfer_one(sink,frozen,name,i,next_object_id=('apple','orange','lime')[i+1] if i<2 else None))
        state=read_sim_json('rby1_sink_station_state.json','rby1-research-isaac61');box=frozen['objects']['sink basket']['container_geometry'];corners=np.array(box['outer_rim_corners_xy_world_m']);outcomes=[]
        for fruit in state['fruits']:
            point=np.array(fruit['position_world_m']);radius=frozen['objects'][fruit['id']]['fruit_geometry']['radius_m'];speed=float(np.linalg.norm(fruit['linear_velocity_m_s']))
            inside=bool(np.all(point[:2]>corners.min(0)+radius) and np.all(point[:2]<corners.max(0)-radius) and point[2]-radius>box['observed_lower_surface_height_world_m']-.006 and point[2]+radius<box['opening_height_world_m']+.006 and speed<.02)
            outcomes.append(dict(fruit,inside_basket=inside,speed_m_s=speed))
        if not all(row['inside_basket'] and row.get('kinematic_enabled') is False for row in outcomes):raise RuntimeError('Final dynamic fruit containment failed')
        actual=np.array(sink.sdk.state().position);error=float(np.max(abs(actual[sink.ix+list(sink.sdk.model.left_arm_idx)]-sink.ready_q[sink.ix+list(sink.sdk.model.left_arm_idx)])))
        if error>math.radians(.5):raise RuntimeError('Final common ready joint error')
        from tools.gripper import state as hand_state
        qa=hand_state()
        if qa.get('object_attachment') is not False or qa.get('full_body_furniture_contact_event_count')!=0:raise RuntimeError('Attachment/furniture outcome audit failed')
        result.update(passed=True,objects=items,final_outcomes=outcomes,final_common_ready_error_rad=error,full_body_furniture_events=0,sink_actual_base_world=sink.B.tolist(),sink_manipulation_duration_sim_s=snapshot()['simulation_time_s']-start,semantic_resolution=session['semantic'],finished_wall_time_unix=time.time())
        transition('ALL_OUTCOMES_VERIFIED')
        atomic_json(folder/'result.json',result)
    except Exception as exc:
        result['error']=str(exc)
        if sink is not None:sink.fault_hold()
        else:m.fault_hold()
        raise
    finally:
        if sink is not None:sink.log.close()
        atomic_json(out/'result.json',result)


def await_prepared_session(m,path,timeout=120.):
    """Join read-only preflight work; never dispatch the next mission early."""
    path=Path(path);deadline=time.monotonic()+timeout
    while not path.exists():
        failed=path.parent/'preparation_failed.json'
        if failed.exists():raise RuntimeError('Next-task preflight failed: '+failed.read_text())
        if time.monotonic()>deadline:raise RuntimeError('Next-task preflight timeout')
        m.phase='WAIT_NEXT_TASK_PREFLIGHT';m.wait(.1)


if __name__=='__main__':
    import argparse
    from tools.task_speed_profile import load_profile
    p=argparse.ArgumentParser();p.add_argument('--prepare-output',type=Path,required=True);p.add_argument('--frozen',type=Path,required=True);p.add_argument('--text',required=True);p.add_argument('--database',type=Path,required=True);p.add_argument('--speed-profile',type=Path,required=True);args=p.parse_args()
    try:prepare(args.prepare_output,args.text,args.database,frozen=json.loads(args.frozen.read_text()),speed_profile=load_profile(args.speed_profile))
    except Exception as exc:
        atomic_json(args.prepare_output/'preparation_failed.json',dict(error=str(exc)))
        raise
