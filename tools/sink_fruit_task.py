"""Camera-frozen fixed-base fruit transfer using the existing physical SDK controller."""
from rby1_mobile_manipulation.adapters.sim_json import read_sim_json
import argparse,json,time,re
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from tools.weekend_manipulation import FruitManipulator,StationGuard,endpoint_candidates,checked_joint_path
from tools.context import CONFIG_DIR
from rby1_mobile_manipulation.runtime import atomic_json,command_lock
from tools.scene import snapshot
from tools.pose_goal import measured_controlled_tool
from tools.gripper import state as hand_state,command as hand_command
from tools.gripper_contact_geometry import ContactGeometry
from tools.sink_transition import tcp


def pick_center(observation):
    center=np.array(observation['fruit_geometry']['center_world_m'])
    # The orange's shallow fingertip contact can unload during lift. Move
    # 4 mm closer to its observed equator, retaining the full counter guard.
    center[2]+=.004 if observation['label']=='orange' else .008
    return center


def next_pick_plan(m,observation,destination):
    """Go directly from the basket to the next pregrasp, with an empty open hand."""
    center=pick_center(observation)
    rejected=[]
    cached=getattr(m,'next_endpoint_options',{}).get(observation['label'])
    candidates=cached if cached is not None else [(score,end,grasp,None) for score,end,grasp in endpoint_candidates(m,center,seed=m.q,tilt_deg=15.)]
    candidates=sorted(candidates,key=lambda row:np.linalg.norm(row[1][m.ix]-m.q[m.ix]))
    q0=m.q.copy();start=tcp(m,q0)
    # Build alternatives only if the preceding one cannot connect. Solving
    # all unused exits during release otherwise adds a visible idle interval.
    exits={}
    for score,end,grasp,precomputed_place in candidates:
        try:
            # Choose a grasp branch that can also reach the following place.
            # A comfortable grasp alone can leave the wrist on a poor branch.
            future_place=precomputed_place if precomputed_place is not None else place_candidates(m,destination,end)
            pre=grasp.copy();pre[2,3]+=.09
            up=m.cartesian(grasp,pre,end)
            for q in up:m.work_table_guard.check(m.B,q)
            errors=[];approach=None;stages=None
            for height,retreat in ((.10,.04),(.10,.08),(.14,.08),(.18,.08),(.10,0.)):
                try:
                    key=(height,retreat)
                    if key not in exits:
                        try:
                            high=start.copy();high[2,3]+=height
                            direction=m.B[:2,3]-start[:2,3]
                            high[:2,3]+=retreat*direction/max(np.linalg.norm(direction),1e-6)
                            exit_path=m.cartesian(start,high,q0)
                            for q in exit_path:m.work_table_guard.check(m.B,q)
                            exits[key]=exit_path
                        except RuntimeError as exc:exits[key]=exc
                    if isinstance(exits[key],RuntimeError):raise exits[key]
                    exit_path=exits[key]
                    checked_joint_path(m,up[-1],start=exit_path[-1])
                    connector=[up[-1].copy()]
                    approach=exit_path+connector
                    stages=[('BASKET_EXIT',exit_path),('NEXT_PREGRASP',connector)];break
                except RuntimeError as exc:errors.append(str(exc))
            if approach is None:raise RuntimeError(str(errors))
            return dict(grasp=grasp,pre=pre,approach=approach,
                descent=list(reversed([end]+up[:-1])),score=score,rejections=rejected,
                future_place=future_place,
                approach_stages=stages)
        except RuntimeError as exc:rejected.append(str(exc))
    raise RuntimeError('No complete direct next-fruit path: '+str(rejected))


def place_center(frozen,slot):
    box=frozen['objects']['sink basket']['container_geometry'];center=np.array(box['position_world_m'])
    # Three separated landing regions. Keep the far point inboard so a
    # continuous right-arm grasp branch can also place without a wrist flip.
    center[:2]+=np.array([[-.07,.045],[0.,0.],[-.07,-.045]])[slot]
    center[2]=box['opening_height_world_m']+.105
    return center


def prepare_sequence(m,frozen,sequence,first_plan):
    """Resolve pick/place branch choices before any task motion, not at release."""
    first=place_candidates(m,place_center(frozen,0),first_plan['descent'][-1])
    m.first_place_options=first;m.next_endpoint_options={}
    seed=first[0][1]
    for slot,name in enumerate(sequence[1:],start=1):
        point=pick_center(frozen['objects'][name])
        options=[];errors=[]
        for score,end,grasp in endpoint_candidates(m,point,seed=seed,tilt_deg=15.):
            try:options.append((score,end,grasp,place_candidates(m,place_center(frozen,slot),end)))
            except RuntimeError as exc:errors.append(str(exc))
        if not options:raise RuntimeError('No complete pick/place branch for '+name+': '+str(errors))
        m.next_endpoint_options[name]=options;seed=options[0][3][0][1]
    atomic_json(m.out/'sequence_preflight.json',dict(
        sequence=list(sequence),base_fixed=True,uses_simulator_object_poses_for_targets=False,
        pick_place_branches={name:len(options) for name,options in m.next_endpoint_options.items()},
        place_centers_world_m={name:place_center(frozen,i).tolist() for i,name in enumerate(sequence)},
        place_height_above_observed_rim_m=.105))


def pick_plan(m,observation):
    center=pick_center(observation)
    rejections=[];clear_path=None
    # Keep the torso still until the open fingers have cleared the counter.
    # A small elbow lift avoids asking for an infeasible vertical motion with
    # the initial tilted wrist orientation held exactly fixed.
    for elbow in (-148.,-147.,-145.):
        for shoulder in (-10.,-20.,0.):
            folded=m.q.copy();folded[m.ai[3]]=np.deg2rad(elbow)
            raised=folded.copy();raised[m.ai[0]]=np.deg2rad(shoulder)
            try:
                folding=checked_joint_path(m,folded);raising=checked_joint_path(m,raised,start=folded);prefix=folding+raising
                clear_path=prefix;break
            except RuntimeError as exc:rejections.append(str(exc))
        if clear_path is not None:break
    if clear_path is None:raise RuntimeError('No counter-clear initial arm lift: '+str(rejections))
    candidates=[]
    for tilt in (15.,):
        try:candidates+=endpoint_candidates(m,center,seed=clear_path[-1],tilt_deg=tilt)
        except RuntimeError as exc:rejections.append(str(exc))
    for score,end,grasp in candidates:
        try:
            pre=grasp.copy();pre[2,3]+=.09
            up=m.cartesian(grasp,pre,end)
            for q in up:m.work_table_guard.check(m.B,q)
            final=checked_joint_path(m,up[-1],start=clear_path[-1]);approach=clear_path+final;down=list(reversed([end]+up[:-1]))
            return dict(grasp=grasp,pre=pre,approach=approach,descent=down,score=score,rejections=rejections,
                approach_stages=[('CLEARANCE_ELBOW',folding),('RAISE_CLEAR',raising),('PREGRASP',final)])
        except RuntimeError as exc:rejections.append(str(exc))
    raise RuntimeError('No complete furniture-clear fruit approach: '+str(rejections))


def opposing_contacts(object_id):
    g=hand_state();cs=g.get('pantry_object_contacts',{}).get(object_id,[])
    fingers={int(re.search(r'l_dg_(\d)_',c['body']).group(1)) for c in cs if '/DG3FB_right/' in c['body'] and re.search(r'l_dg_(\d)_',c['body'])}
    return 1 in fingers and bool(fingers&{2,3}),sorted(fingers),g


def close_fruit(m,grasp):
    force_n=7. if m.object_id=='orange' else 5.
    geometry=ContactGeometry();m.phase='CLOSE_'+m.object_id.upper();hand_command('grasp_force',force_n=force_n,wait=False)
    start=snapshot()['simulation_time_s'];stable=None;rows=[]
    while snapshot()['simulation_time_s']-start<2.:
        scene=m.check();ok,fingers,g=opposing_contacts(m.object_id)
        right=next(h for h in g['hands'] if h['side']=='right');shift=geometry.center_in_tcp(right['positions_deg'])
        if np.linalg.norm(shift)>.025:raise RuntimeError('Unexpected fruit contact-center shift')
        target=grasp.copy();target[:3,3]-=grasp[:3,:3]@shift
        q=m.solve(target,m.q);m.work_table_guard.hand_posture(right['positions_deg']);m.work_table_guard.check(m.B,q)
        m.q=q;m.send(q);now=scene['simulation_time_s'];stable=(now if stable is None else stable) if ok else None
        rows.append(dict(simulation_time_s=now,fingers=fingers,shift_tcp_m=shift.tolist(),tcp_target=target.tolist(),hand_positions_deg=right['positions_deg']))
        if stable is not None and now-stable>.35:
            # Let the last contact-center correction arrive before lifting.
            # Seed the lift from measured joints, not an in-flight IK target.
            m.wait(.2)
            ok,fingers,g=opposing_contacts(m.object_id)
            if not ok:stable=None;continue
            m.q=np.array(m.sdk.state().position)
            atomic_json(m.out/(m.object_id+'_grasp_settled.json'),dict(
                opposing_fingers=fingers,settle_s=.2,commanded_pinch_force_n=force_n,joint_position_rad=m.q.tolist(),
                lift_seed_source='Measured SDK joints after final contact-center correction'))
            atomic_json(m.out/(m.object_id+'_closure.json'),rows);return measured_controlled_tool(snapshot())
        time.sleep(.03)
    atomic_json(m.out/(m.object_id+'_closure.json'),rows);raise RuntimeError('No sustained opposing fruit contacts')


def ready_return_plan(m):
    """Withdraw above the counter edge before lowering into the approved ready pose."""
    start=tcp(m,m.q);ready=tcp(m,m.ready_q);q0=m.q.copy();rejected=[]
    for height,retreat in ((.10,.04),(.10,.08),(.14,.08),(.18,.08)):
        try:
            high=start.copy();high[2,3]+=height
            direction=m.B[:2,3]-start[:2,3]
            high[:2,3]+=retreat*direction/max(np.linalg.norm(direction),1e-6)
            up=m.cartesian(start,high,q0)
            for q in up:m.work_table_guard.check(m.B,q)
            for extra in (.04,.08,0.):
                try:
                    hover=high.copy();hover[:2,3]=ready[:2,3]+[0.,extra]
                    hover[:3,:3]=ready[:3,:3]
                    m.ds.set_q(up[-1]);m.d.compute_forward_kinematics(m.ds)
                    body=np.array(m.d.compute_transformation(m.ds,0,2))
                    yaw=float(np.arctan2(body[1,0],body[0,0]))
                    m.ds.set_q(m.ready_q);m.d.compute_forward_kinematics(m.ds)
                    body=np.array(m.d.compute_transformation(m.ds,0,2));goal_yaw=float(np.arctan2(body[1,0],body[0,0]));ready_height=float(body[2,3])
                    midway=yaw+.5*np.arctan2(np.sin(goal_yaw-yaw),np.cos(goal_yaw-yaw))
                    # Restore height while withdrawing, rather than allowing
                    # redundant IK to squat here and stand in the last phase.
                    previous_height=getattr(m,'place_torso_height_m',None)
                    lower,upper=m.lo.copy(),m.hi.copy()
                    try:
                        m.place_torso_height_m=ready_height
                        # The same chest height also has an opposite knee
                        # flexion solution. Keep the approved ready branch,
                        # rather than crossing straight legs and reversing.
                        for index in m.ti[1:4]:
                            if m.ready_q[index]>.03:m.lo[index]=max(m.lo[index],0.)
                            elif m.ready_q[index]<-.03:m.hi[index]=min(m.hi[index],0.)
                        hover_q=m.solve(hover,m.ready_q,torso_yaw=midway)
                    finally:
                        m.lo,m.hi=lower,upper
                        if previous_height is None:del m.place_torso_height_m
                        else:m.place_torso_height_m=previous_height
                    # Each joint line is fully checked, then represented by
                    # its endpoint. Redundant FK samples must not warp the
                    # time parameter of this same geometric joint line.
                    checked_joint_path(m,hover_q,start=up[-1]);retract=[hover_q]
                    checked_joint_path(m,m.ready_q,start=hover_q);finish=[m.ready_q.copy()]
                    return [('RIM_CLEARANCE',up),('RETRACT_CLEAR',retract),('COORDINATED_READY',finish)],rejected
                except RuntimeError as exc:rejected.append(dict(lift_m=height,retreat_m=retreat,hover_extra_m=extra,error=str(exc)))
        except RuntimeError as exc:rejected.append(dict(lift_m=height,retreat_m=retreat,error=str(exc)))
    raise RuntimeError('No complete counter-clear ready return: '+str(rejected))


def return_ready(m):
    m.q=np.array(m.sdk.state().position)
    right=next(h for h in hand_state()['hands'] if h['side']=='right')
    m.work_table_guard.hand_posture(right['positions_deg'])
    margin=m.work_table_guard.minimum_gap_m
    try:
        m.work_table_guard.minimum_gap_m=margin+.003
        chosen,rejected=ready_return_plan(m)
    finally:m.work_table_guard.minimum_gap_m=margin
    atomic_json(m.out/(m.object_id+'_ready_return_plan.json'),dict(rejected=rejected,planning_margin_m=margin+.003,
        joint_paths={k.lower():[q.tolist() for q in p] for k,p in chosen}))
    for phase,points in chosen:
        name=phase+'_'+m.object_id.upper()
        if phase in ('RETRACT_CLEAR','COORDINATED_READY'):
            # Both withdrawal and final alignment move the loaded leg
            # mechanism. Retain the measured torso guard while giving its
            # coupled joints time to track the same arm/body phase clock.
            m.phase_time_scale={**getattr(m,'phase_time_scale',{}),name:min(1.5,m.speed_profile.get('motion_reserve',1.5))}
        m.execute(points,name)
    m.wait(.3)


def place_candidates(m,center,seed):
    choices=[];failures=[]
    for tilt in (30.,35.,45.,15.):
        try:choices+=endpoint_candidates(m,center,seed=seed,tilt_deg=tilt)
        except RuntimeError as exc:failures.append(str(exc))
    if not choices:raise RuntimeError('No natural fruit place endpoint: '+str(failures))
    return choices


def arm_only_lift_plan(m,grasp,lift,seed):
    """Use the established can-lift solver without moving the loaded torso."""
    from tools.remote_can_sequence import fixed_torso_vertical_lift,check_work_joint_path
    rejected=[]
    for fixed in (5,None):
        try:
            path=fixed_torso_vertical_lift(m,grasp,lift,seed,fixed_arm_joint=fixed)
            check_work_joint_path(m,path,start=seed)
            return path,dict(torso_fixed=True,fixed_arm_joint=fixed,rejected=rejected)
        except RuntimeError as exc:
            rejected.append(dict(fixed_arm_joint=fixed,error=str(exc)))
    raise RuntimeError('No continuous furniture-clear arm-only fruit lift: '+str(rejected))


def transfer_one(m,frozen,object_id,slot=0,lift_only=False,next_object_id=None):
    from concurrent.futures import ThreadPoolExecutor
    pool=ThreadPoolExecutor(max_workers=1,thread_name_prefix='fruit-transport-preflight')
    try:return _transfer_one(m,frozen,object_id,slot,lift_only,next_object_id,pool)
    finally:
        # A failed motion must reach the owner's fault hold immediately. A
        # remaining planner has no live SDK or mutable controller state.
        pool.shutdown(wait=False,cancel_futures=True)


def _transfer_one(m,frozen,object_id,slot,lift_only,next_object_id,pool):
    from tools.fruit_transport import planning_copy,nominal_transfer,prepare_transfer,await_transfer
    m.object_id=object_id;m.loaded=False
    if hasattr(m,'grasp_relative'):del m.grasp_relative
    m.q=np.array(m.sdk.state().position);m.work_table_guard.hand_posture()
    pending=getattr(m,'pending_pick_plan',None)
    if pending is not None:
        if pending['object_id']!=object_id:raise RuntimeError('Queued next-fruit plan does not match command')
        plan=pending['plan'];m.pending_pick_plan=None
    else:plan=pick_plan(m,frozen['objects'][object_id])
    box=frozen['objects']['sink basket']['container_geometry'];center=place_center(frozen,slot)
    # Establish a natural destination configuration before the first arm or
    # gripper command; a failed destination may never trigger base alignment.
    future_place=pending['future_place'] if pending is not None else getattr(m,'first_place_options',None)
    if future_place is None:future_place=place_candidates(m,center,plan['descent'][-1])
    atomic_json(m.out/(object_id+'_approach_preflight.json'),dict(
        uses_simulator_object_poses_for_targets=False,base_world=m.B.tolist(),
        grasp=plan['grasp'].tolist(),joint_paths={k:[q.tolist() for q in plan[k]] for k in ('approach','descent')}))
    nominal=None
    if not lift_only:
        planner=planning_copy(m,plan['descent'][-1],m.out/(object_id+'_nominal_transport'))
        nominal=pool.submit(nominal_transfer,planner,plan,future_place)
    hand_command('open')
    for phase,points in plan['approach_stages']:m.execute(points,phase+'_'+object_id.upper())
    m.execute(plan['descent'],'DESCEND_'+object_id.upper())
    grasp=close_fruit(m,plan['grasp']);before=m.obj();m.offset=before-grasp[:3,3];m.grasp_relative=grasp[:3,:3].T@m.offset;m.loaded=True
    lift=grasp.copy();lift[2,3]=max(grasp[2,3]+.11,1.09)
    lift_path,lift_plan=arm_only_lift_plan(m,grasp,lift,m.q)
    atomic_json(m.out/(object_id+'_lift_plan.json'),dict(**lift_plan,
        start=grasp.tolist(),end=lift.tolist(),joint_path=[q.tolist() for q in lift_path]))
    prepared=None
    if not lift_only:
        # The measured contact-centered grasp determines the exact lift end.
        # The worker owns separate FK/guard states and cannot send commands.
        right=next(h for h in hand_state()['hands'] if h['side']=='right')
        m.work_table_guard.hand_posture(right['positions_deg'])
        planner=planning_copy(m,lift_path[-1],m.out/(object_id+'_transport_preparation'))
        prepared=pool.submit(prepare_transfer,planner,lift,future_place,nominal)
    m.execute(lift_path,'LIFT_'+object_id.upper());lift_finished=time.time();gain=float(m.obj()[2]-before[2])
    if gain<.08:raise RuntimeError('Physical fruit lift below 8 cm')
    retained,fingers,_=opposing_contacts(object_id)
    if not retained:raise RuntimeError('Fruit lift lost opposing finger contacts')
    atomic_json(m.out/(object_id+'_lift_confirmation.json'),dict(
        passed=True,lift_gain_m=gain,opposing_fingers=fingers,
        confirmation='Measured lift and retained opposing contact after the shared trajectory settle; no extra fixed dwell'))
    if lift_only:
        return dict(passed=True,scope='Diagnostic physical fruit lift only',object_id=object_id,lift_gain_m=gain,object_attachment=False)
    transfer=await_transfer(m,prepared);path,above=transfer['path'],transfer['above']
    atomic_json(m.out/(object_id+'_lift_transfer_handoff.json'),dict(
        lift_finished_wall_time_unix=lift_finished,
        preparation_started_wall_time_unix=transfer['started_wall_time_unix'],
        preparation_finished_wall_time_unix=transfer['finished_wall_time_unix'],
        remaining_preparation_after_lift_wall_s=max(0.,transfer['finished_wall_time_unix']-lift_finished),
        ready_before_lift_finished=transfer['finished_wall_time_unix']<=lift_finished,
        nominal_finished_wall_time_unix=transfer['nominal_finished_wall_time_unix'],
        nominal_rejections=transfer['nominal_rejections'],nominal_error=transfer['nominal_error'],
        prepared_timing_exact_start=True,live_interpolant_and_contact_checks_retained=True))
    atomic_json(m.out/(object_id+'_transfer_preflight.json'),dict(above=above.tolist(),joint_path=[q.tolist() for q in path],rejections=transfer['rejections'],
        orientation_selection='Full nominal connection checked during approach; exact measured-lift connection and timing prepared while lifting',
        target_orientation_change_deg=float(np.rad2deg(Rotation.from_matrix(above[:3,:3]@lift[:3,:3].T).magnitude())),
        open_hand_release_checked_before_transfer=True))
    m.execute(path,'TRANSFER_'+object_id.upper());m.loaded=False;m.phase='RELEASE_'+object_id.upper()
    released_at=snapshot()['simulation_time_s'];hand_command('open')
    if next_object_id is not None:
        # Plan during the existing release/settlement interval, rather than
        # adding a full ready-return and initial clearance before every fruit.
        m.q=np.array(m.sdk.state().position);m.work_table_guard.hand_posture()
        following=next_pick_plan(m,frozen['objects'][next_object_id],place_center(frozen,slot+1))
        next_place=following['future_place']
        atomic_json(m.out/(object_id+'_next_pregrasp_plan.json'),dict(next_object_id=next_object_id,
            prepared_from_current_place=True,ready_pose_visited=False,
            grasp=following['grasp'].tolist(),pre=following['pre'].tolist(),
            joint_path=[q.tolist() for q in following['approach']],rejections=following['rejections']))
        remaining=.8-(snapshot()['simulation_time_s']-released_at)
        if remaining>0:m.wait(remaining)
        for phase,points in following['approach_stages']:
            name=phase+'_'+next_object_id.upper()
            if phase=='NEXT_PREGRASP':
                # Loaded torso joints must track their coupled posture during
                # this empty-hand transition. The 1.0 trial exceeded the same
                # measured 8mm chest-XY guard; carrying keeps the shared rate.
                m.phase_time_scale={**getattr(m,'phase_time_scale',{}),name:1.3}
            m.execute(points,name)
        following['approach_stages']=[]
        m.pending_pick_plan=dict(object_id=next_object_id,plan=following,future_place=next_place)
    else:
        remaining=.8-(snapshot()['simulation_time_s']-released_at)
        if remaining>0:m.wait(remaining)
        return_ready(m)
    pos=m.obj();corners=np.array(box['outer_rim_corners_xy_world_m']);radius=frozen['objects'][object_id]['fruit_geometry']['radius_m']
    lower=box['observed_lower_surface_height_world_m']
    inside=bool(np.all(pos[:2]>corners.min(0)+radius) and np.all(pos[:2]<corners.max(0)-radius)
                and pos[2]-radius>lower-.006 and pos[2]+radius<box['opening_height_world_m']+.006)
    result=dict(passed=inside,object_id=object_id,lift_gain_m=gain,released_position_world_m=pos.tolist(),inside_basket=inside,object_attachment=False,
        next_object_id=next_object_id,return_mode='direct_next_pregrasp' if next_object_id is not None else 'final_ready',
        place_height_above_observed_rim_m=.105)
    atomic_json(m.out/(object_id+'_result.json'),result)
    if not inside:raise RuntimeError('Fruit did not remain inside basket')
    return result


def main():
    p=argparse.ArgumentParser();p.add_argument('--frozen',type=Path,required=True);p.add_argument('--output',type=Path,required=True)
    p.add_argument('--object',choices=['apple','orange','lime'],default='apple');p.add_argument('--execute',action='store_true');p.add_argument('--all',action='store_true');p.add_argument('--lift-only',action='store_true');p.add_argument('--slot',type=int,choices=[0,1,2],default=0);a=p.parse_args()
    a.output.mkdir(parents=True,exist_ok=True);m=None;result=dict(passed=False,object_attachment=False)
    with command_lock():
        try:
            m=FruitManipulator(a.output,start_stream=False);m.work_table_guard=StationGuard(m);m.object_id=a.object
            frozen=json.loads(a.frozen.read_text());plan=pick_plan(m,frozen['objects'][a.object])
            report=dict(passed=True,mode='preflight_only',base_world=m.B.tolist(),uses_simulator_object_poses_for_targets=False,
                        **{k:([q.tolist() for q in v] if k in ('approach','descent') else v.tolist() if isinstance(v,np.ndarray) else v) for k,v in plan.items() if k!='approach_stages'})
            atomic_json(a.output/'preflight.json',report)
            if a.execute:
                sequence=('apple','orange','lime') if a.all else (a.object,)
                if a.all:prepare_sequence(m,frozen,sequence,plan)
                m.sdk.start();m.send(m.q);m.check();items=[]
                for index,object_id in enumerate(sequence):
                    slot=index if a.all else a.slot
                    next_id=sequence[index+1] if index+1<len(sequence) and not a.lift_only else None
                    items.append(transfer_one(m,frozen,object_id,slot,a.lift_only,next_id))
                if a.all and not a.lift_only:
                    state=read_sim_json('rby1_sink_station_state.json','rby1-research-isaac61');box=frozen['objects']['sink basket']['container_geometry'];corners=np.array(box['outer_rim_corners_xy_world_m']);outcomes=[]
                    for fruit in state['fruits']:
                        point=np.array(fruit['position_world_m']);radius=frozen['objects'][fruit['id']]['fruit_geometry']['radius_m'];speed=float(np.linalg.norm(fruit['linear_velocity_m_s']))
                        contained=bool(np.all(point[:2]>corners.min(0)+radius) and np.all(point[:2]<corners.max(0)-radius)
                            and point[2]-radius>box['observed_lower_surface_height_world_m']-.006
                            and point[2]+radius<box['opening_height_world_m']+.006 and speed<.02)
                        outcomes.append(dict(fruit,inside_basket=contained,speed_m_s=speed))
                    result['final_outcomes']=outcomes
                    if not all(f['inside_basket'] for f in outcomes):raise RuntimeError('Final all-fruit containment/settlement failed')
                result.update(passed=True,objects=items,base_fixed=True,uses_simulator_object_poses_for_targets=False)
                atomic_json(a.output/'result.json',result);print(json.dumps(result,indent=2))
            else:print(json.dumps({k:v for k,v in report.items() if k not in ('approach','descent')},indent=2))
        except Exception as exc:
            result.update(error=str(exc));atomic_json(a.output/'result.json',result)
            if m and m.sdk.stream is not None:m.fault_hold()
            raise
        finally:
            if m:m.close()

if __name__=='__main__':main()
