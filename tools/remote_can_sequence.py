"""Integrate the existing camera, grasp, carry and table navigation components.
Two language tasks share one SDK owner and one uninterrupted simulator episode.
"""
import json,subprocess,sys,time,math
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from scipy.optimize import least_squares
from tools.context import PROJECT_ROOT as ROOT,CONFIG_DIR,RUNTIME_DIR
from tools.freeze_topdown_candidate import build
from tools.stable_observations import acquire_stable_window
from tools.pose_goal import measured_controlled_tool
from tools.scene import snapshot
from tools.gripper import command as hand_command
from tools.yellow_can_trial import wait_for_opposing_contacts
from tools.apply_yaw_z_place import place_endpoint,body
from tools.compact_ready_return import compact_ready_return
from tools.loaded_table_transfer import transfer
from rby1_mobile_manipulation.runtime import atomic_json

def rows_at(folder):return [json.loads(l) for l in (folder/'history.jsonl').read_text().splitlines()]
def box_at(rows,label):
 for row in reversed(rows):
  for camera in row['cameras']:
   for hit in camera['detections']:
    if hit['label']==label and hit.get('container_geometry',{}).get('ok'):return hit['container_geometry']
 raise RuntimeError('No camera-derived box geometry: '+label)
def ready_goal(m):
 ready=json.loads((CONFIG_DIR/'default_pose.json').read_text());q=m.q.copy();q[m.ai]=np.deg2rad(ready['right_arm_deg']);q[m.ti]=np.deg2rad(ready['torso_deg']);return q

def fixed_torso_vertical_lift(m,start,end,seed,fixed_arm_joint=None):
 """Keep the grasp torso posture while the arm alone clears the tabletop."""
 q=seed.copy();points=[];indices=np.array([j for i,j in enumerate(m.ai) if i!=fixed_arm_joint])
 for alpha in np.linspace(0,1,max(3,int(abs(end[2,3]-start[2,3])/.006)+1))[1:]:
  target=start.copy();target[:3,3]=(1-alpha)*start[:3,3]+alpha*end[:3,3];target=np.linalg.inv(m.B)@target;initial=q[indices].copy()
  def residual(x):
   q[indices]=x;m.ds.set_q(q);m.d.compute_forward_kinematics(m.ds);a=np.array(m.d.compute_transformation(m.ds,0,1))@m.tool
   pose=np.r_[5*(a[:3,3]-target[:3,3]),Rotation.from_matrix(target[:3,:3]@a[:3,:3].T).as_rotvec()]
   return np.r_[pose,.001*(x-initial)] if fixed_arm_joint is None else pose
  solved=least_squares(residual,np.clip(initial,m.lo[indices]+.031,m.hi[indices]-.031),bounds=(m.lo[indices]+.03,m.hi[indices]-.03),max_nfev=250);error=residual(solved.x)
  if np.linalg.norm(error[:3])/5>.003 or np.linalg.norm(error[3:6])>math.radians(1.5) or np.max(abs(solved.x-initial))>.25:raise RuntimeError('Fixed-torso vertical arm lift is not continuous/reachable')
  points.append(q.copy())
 return points


def check_work_joint_path(m,points,start=None):
 """Check all planned robot links, including between sparse joint waypoints."""
 guard=getattr(m,'work_table_guard',None)
 if guard is None:return
 left_guard=getattr(m,'left_hand_box_guard',None)
 previous=m.q.copy() if start is None else np.asarray(start).copy()
 guard.check(m.B,previous)
 if left_guard is not None:left_guard.check(m.B,previous)
 for target in points:
  target=np.asarray(target)
  steps=max(1,int(math.ceil(float(np.max(abs(target[m.ix]-previous[m.ix])))/.02)))
  for a in np.linspace(0.,1.,steps+1)[1:]:
   checked=previous+a*(target-previous);guard.check(m.B,checked)
   if left_guard is not None:left_guard.check(m.B,checked)
  previous=target


def plan_pick_lift_carry(m,grasp,source_box,start):
 """Build and check escape paths without moving or closing the hand."""
 saved=m.q.copy();chosen=None;rejections=[]
 heights=([grasp[2,3]+.10,grasp[2,3]+.13,source_box['opening_height_world_m']+.09] if m.object_id=='blue_can' else [max(grasp[2,3]+.10,source_box['opening_height_world_m']+.09)])
 try:
  for height in heights:
   # Fix wrist pitch when six remaining joints can maintain the same TCP
   # pose. This removes redundant IK drift; all limits/guards stay intact.
   for fixed in (5,None):
    try:
     m.q=saved.copy();lift=grasp.copy();lift[2,3]=height;lift_path=fixed_torso_vertical_lift(m,grasp,lift,start,fixed_arm_joint=fixed);check_work_joint_path(m,lift_path,start=start);m.q=lift_path[-1].copy();path,report=compact_ready_return(m,m.q,ready_goal(m),source_box);check_work_joint_path(m,path,start=m.q);report={**report,'lift_fixed_arm_joint':fixed};chosen=(lift_path,path,report);break
    except RuntimeError as exc:rejections.append(dict(lift_height_m=float(height),fixed_arm_joint=fixed,error=str(exc)))
   if chosen is not None:break
 finally:m.q=saved
 if chosen is None:raise RuntimeError('No reachable collision-checked lift/carry transition: '+str(rejections))
 return chosen,rejections


def natural_pick_plan(m,pre,grasp,source_box):
 from tools.docked_place_blend import checked_joint_approach
 current=measured_controlled_tool(snapshot());solutions=[];audit=[]
 # Candidate knees are opt-in per checked working stance. The original two
 # candidates remain the default for already validated scene/controller runs.
 knees=tuple(float(knee) for knee in getattr(m,'pick_knee_candidates',(30.,45.)))
 if not knees or any(not math.isfinite(knee) or knee<0 for knee in knees):
  raise ValueError('Pick knee candidates must be finite nonnegative angles')
 minimum_elbow=float(getattr(m,'pick_min_elbow_flexion_deg',35.))
 if not math.isfinite(minimum_elbow) or not 25.<=minimum_elbow<=35.:raise ValueError('Minimum elbow flexion must be within 25..35 degrees')
 missing=object();original_fixed=getattr(m,'fixed_torso_for_ik',missing);original_limits=getattr(m,'torso_posture_limits_deg',missing)
 try:
  # Keep chest XY and yaw fixed while knee coordination changes its height.
  m.fixed_torso_for_ik=True
  for knee in knees:
   m.torso_posture_limits_deg=[2,max(22.5,knee/2),max(45.,knee),max(22.5,knee/2),2,1]
   for flip in (False,True):
    g=grasp.copy();p=pre.copy()
    if flip:g[:3,:3]=g[:3,:3]@np.diag([-1,-1,1]);p[:3,:3]=p[:3,:3]@np.diag([-1,-1,1])
    try:
     seed=m.q.copy();seed[m.ti[1:4]]=np.deg2rad([knee/2,-knee,knee/2]);seed[m.ai[6]]=math.radians(-60 if flip else 120);p[:3,3]=g[:3,3]-.10*g[:3,2];end=m.solve(g,seed);up=m.cartesian(g,p,end);q=up[-1];down=list(reversed([end]+up[:-1]));arm=np.rad2deg(end[m.ai]);torso=body(m,end);yaw=math.atan2(torso[1,0],torso[0,0]);natural=bool(arm[3]<=-minimum_elbow and abs(arm[2])<=70 and abs(arm[6])<=100 and abs(yaw)<=math.radians(1))
     audit.append(dict(flip=flip,torso_knee_deg=knee,arm_deg=arm.tolist(),torso_yaw_deg=math.degrees(yaw),accepted=natural))
     if not natural:continue
     path=checked_joint_approach(m,p,source_box,end_q=q);check_work_joint_path(m,path);check_work_joint_path(m,down,start=path[-1]);score=np.linalg.norm(end[m.ix]-m.q[m.ix])+.5*abs(math.radians(arm[3]+70))+.01*knee;solutions.append((score,p,g,path,down))
    except RuntimeError as exc:audit.append(dict(flip=flip,torso_knee_deg=knee,accepted=False,error=str(exc)))
 finally:
  for name,original in [('fixed_torso_for_ik',original_fixed),('torso_posture_limits_deg',original_limits)]:
   if original is missing:
    if hasattr(m,name):delattr(m,name)
   else:setattr(m,name,original)
 atomic_json(m.out/(m.object_id+'_posture_candidates.json'),audit)
 if not solutions:raise RuntimeError('No natural full-path right-hand grasp; refine base stance instead of twisting the arm')
 return min(solutions,key=lambda row:row[0])[1:]

def pick(m,candidate,source_box,already_pregrasp=False):
 m.fixed_torso_for_ik=False;m.place_z_only=False
 if hasattr(m,'place_torso_height_m'):del m.place_torso_height_m
 m.object_id=candidate['object_id'];m.loaded=False;pre=np.array(candidate['pregrasp_pose_world']);grasp=np.array(candidate['grasp_pose_world']);m.B=np.array(snapshot()['world_transforms']['base']);m.q=np.array(m.sdk.state().position)
 descent=None;approach=None;prechecked=None;rejections=[]
 if not already_pregrasp:pre,grasp,approach,descent=natural_pick_plan(m,pre,grasp,source_box)
 if getattr(m,'work_table_guard',None) is not None:
  # Validate the complete approach, grasp descent and escape while the camera
  # target is frozen and before any arm command or force closure is issued.
  descent_seed=approach[-1] if approach else m.q
  if descent is None:descent=m.cartesian(pre,grasp,descent_seed)
  if approach:check_work_joint_path(m,approach)
  check_work_joint_path(m,descent,start=descent_seed)
  prechecked,rejections=plan_pick_lift_carry(m,grasp,source_box,descent[-1])
  atomic_json(m.out/(m.object_id+'_work_preflight.json'),dict(passed=True,before_arm_actuation=True,before_force_close=True,base_world=m.B.tolist(),candidate_id=candidate.get('id'),checked_phases=['approach','descent','lift','carry'],lift_rejected=rejections,object_target_unchanged=True))
 if prechecked is None:
  if descent is None:descent=m.cartesian(pre,grasp,m.q)
  prechecked,rejections=plan_pick_lift_carry(m,grasp,source_box,descent[-1])
 if getattr(m,'remote_profile',{}).get('unified_motion_speed',False):
  from tools.unified_motion import prepare_timed_motion
  prepare_timed_motion(m,prechecked[0],'LIFT_'+m.object_id.upper(),descent[-1])
  # The blue approach has a known terminal joint target and a fixed base.
  # Retiming its descent here removes computation after reaching the object.
  # The exact-start/base/limit fingerprint still rejects stale preparations.
  prepare_timed_motion(m,descent,'DESCEND_'+m.object_id.upper(),approach[-1] if approach else m.q)
 if approach:m.execute(approach,'BLUE_PREGRASP')
 if descent is None:descent=m.cartesian(pre,grasp,m.q)
 m.execute(descent,'DESCEND_'+m.object_id.upper());m.phase='CLOSE_'+m.object_id.upper();hand_command('grasp_force',force_n=5.,wait=False);dwell=wait_for_opposing_contacts(m);tcp=measured_controlled_tool(snapshot());object_before=m.obj();m.offset=object_before-tcp[:3,3];m.grasp_relative=tcp[:3,:3].T@m.offset;m.loaded=True
 chosen=prechecked
 if chosen is None:chosen,rejections=plan_pick_lift_carry(m,grasp,source_box,m.q.copy())
 lift_path,path,report=chosen;atomic_json(m.out/(m.object_id+'_carry_plan.json'),dict(report,lift_rejected=rejections));m.execute(lift_path,'LIFT_'+m.object_id.upper());gain=float(m.obj()[2]-object_before[2])
 if gain<.08:raise RuntimeError('Physical can lift not established')
 if getattr(m,'remote_profile',{}).get('departure_blend',False):m.pending_carry_path=path
 else:m.execute(path,'COMPACT_CARRY');m.wait(.25)
 return dict(object_id=m.object_id,lift_gain_m=gain,grasp_confirmation_sim_s=dwell)

def place(m,box,label):
 m.fixed_place_torso=False;m.fixed_torso_for_ik=False;m.place_z_only=True;m.place_torso_height_m=getattr(m,'place_torso_height_m',body(m,m.q)[2,3]-.025)
 m.B=np.array(snapshot()['world_transforms']['base']);m.q=np.array(m.sdk.state().position);current=measured_controlled_tool(snapshot());corners=np.array(box['outer_rim_corners_xy_world_m']);from tools.docked_place_blend import place_target,checked_joint_approach
 above,release=m.pending_place_poses if hasattr(m,'pending_place_poses') else place_target(m,box)
 if hasattr(m,'pending_place_poses'):del m.pending_place_poses
 m.fixed_place_torso=False;m.fixed_torso_for_ik=False;m.place_z_only=True;m.place_torso_height_m=getattr(m,'place_torso_height_m',body(m,m.q)[2,3]-.025);m.phase_speed_multiplier['ABOVE_'+label.upper()]=getattr(m,'speed_profile',{}).get('transport',1.);near=np.linalg.norm(current[:3,3]-above[:3,3])<.02 and np.linalg.norm(Rotation.from_matrix(above[:3,:3]@current[:3,:3].T).as_rotvec())<math.radians(2);approach=[] if near else checked_joint_approach(m,above,box);lower=m.cartesian(above if approach else current,release,approach[-1] if approach else m.q);back,report=compact_ready_return(m,lower[-1],ready_goal(m),box);atomic_json(m.out/(m.object_id+'_place_plan.json'),dict(box=box,release=release.tolist(),return_plan=report));
 if approach:m.execute(approach,'ABOVE_'+label.upper())
 m.execute(lower,'LOWER_'+label.upper());m.phase='RELEASE_'+m.object_id.upper();m.loaded=False;hand_command('open');m.wait(.6)
 left_ready=None
 if getattr(m,'left_arm_parked',False):
  left_ready=np.deg2rad(json.loads((CONFIG_DIR/'default_pose.json').read_text())['left_arm_deg'])
  # Restore the unused hand concurrently with the ordinary ready return,
  # after leaving the source box's tall rim behind.
  m.sdk.left_arm_hold=left_ready.copy()
 m.execute(back,'COMPACT_READY_RETURN');m.wait(.4)
 if left_ready is not None:
  left_indices=list(m.sdk.model.left_arm_idx);actual_left=np.array(m.sdk.state().position)[left_indices]
  if np.max(abs(actual_left-left_ready))>math.radians(1.):raise RuntimeError('Left hand did not return to approved ready')
  m.q[left_indices]=actual_left;m.left_arm_parked=False
 p=m.obj();inside=bool(np.all(p[:2]>corners.min(0)+.02) and np.all(p[:2]<corners.max(0)-.02) and .76<p[2]<box['opening_height_world_m']);result=dict(object_id=m.object_id,box=label,inside_box=inside,position_world_m=p.tolist(),continuous_ready_hold=True)
 if not inside:raise RuntimeError('Released '+m.object_id+' not inside '+label)
 return result

def verify_pair_outcomes(pink,yellow):
 from rby1_mobile_manipulation.adapters.sim_json import read_sim_json
 scene=read_sim_json('rby1_pantry_state.json','rby1-research-isaac61');objects={o['id']:o for o in scene['two_tables']['objects']};results={}
 for name,box in (('red_can',pink),('blue_can',yellow)):
  o=objects[name];p=np.array(o['position_world_m']);corners=np.array(box['outer_rim_corners_xy_world_m']);inside=bool(np.all(p[:2]>corners.min(0)+.02) and np.all(p[:2]<corners.max(0)-.02) and .76<p[2]<box['opening_height_world_m']);results[name]=dict(inside_box=inside,position_world_m=p.tolist(),kinematic_enabled=o['kinematic_enabled'])
 if not all(r['inside_box'] and not r['kinematic_enabled'] for r in results.values()):raise RuntimeError('Final two-object physical outcome check failed: '+str(results))
 return results

def execute_remote_sequence(m,detection,skip_pregrasp=True):
 out=m.out/'remote_sequence';out.mkdir(exist_ok=True);profile=getattr(m,'speed_profile',{});transport=profile.get('transport',1.);return_speed=profile.get('return',1.);m.torso_posture_limits_deg=[2,22.5,45,22.5,2,40];m.cartesian_step_m=.004;m.speed_scale=2.;m.settle_time_s=.12;m.minimum_grasp_confirmation_s=profile.get('grip_confirm_s',.45);m.phase_speed_multiplier={'BLUE_PREGRASP':profile.get('reach',1.),'COMPACT_CARRY':getattr(m,'remote_profile',{}).get('carry_multiplier',.8),'COMPACT_READY_RETURN':return_speed};m.sdk.config.update(max_joint_speed_rad_s=1.2*max(transport,return_speed),max_joint_acceleration_rad_s2=min(8.,3.2*max(transport,return_speed)**2))
 if getattr(m,'remote_profile',{}).get('unified_motion_speed',False):
  from tools.task_speed_profile import apply_reach_config
  apply_reach_config(m.sdk.config,profile)
 from tools.task_speed_profile import apply_manipulation_policy
 apply_manipulation_policy(m)
 m.torso_xy_reference=body(m,ready_goal(m))[:2,3].copy();initial=rows_at(detection);red=json.loads(Path(__import__('os').environ.get('RBY1_FROZEN_CANDIDATE',RUNTIME_DIR/'perception/frozen_topdown/current.json')).read_text());red['object_id']='red_can';pink=box_at(initial,'pink box');yellow=box_at(initial,'yellow box');start=snapshot()['simulation_time_s'];events=[]
 from tools.demo_command_session import session_from_profile
 demo=session_from_profile(getattr(m,'remote_profile',{}));red_route=None;blue_route=None
 if demo is not None:
  red_route=demo.resolve(0,initial,detection/'history.jsonl');red['object_id']=red_route['pick']['object_id'];demo.check_frozen_pick(red_route,red);pink=red_route['place']['observation']['container_geometry']
  demo.event('COMMAND_EXECUTION_STARTED',command_index=0,simulation_time_s=start,same_sdk_stream=True)
 def record_step(step,result):
  events.append(dict(step=step,result=result));atomic_json(out/'progress.json',dict(events=events,first_command_complete=any(e['step']=='PLACE_RED_PINK' for e in events)))
  if demo is not None:demo.event('EXECUTION_STAGE_COMPLETE',step=step,result=result,simulation_time_s=snapshot()['simulation_time_s'])
 try:
  record_step('PICK_RED',pick(m,red,yellow,already_pregrasp=True))
  red_source,red_destination=('table1','table2') if red_route is None else (red_route['source_station'],red_route['destination_station'])
  record_step('CARRY_TO_TABLE2',transfer(m,red_source,red_destination,out/'red_transport',place_box=pink))
  record_step('PLACE_RED_PINK',place(m,pink,'pink_box'));first_done=snapshot()['simulation_time_s'];atomic_json(out/'progress.json',dict(events=events,first_command_complete=True));print('FIRST_COMMAND_COMPLETE red -> pink',flush=True)
  if demo is not None:demo.event('COMMAND_EXECUTION_FINISHED',command_index=0,simulation_time_s=first_done,passed=True)
  if getattr(m,'remote_profile',{}).get('study_scope')=='first_command':
   result=dict(passed=True,scope='first_command_ablation_only',events=events,started_sim_s=start,finished_sim_s=first_done,continuous_final_hold=True);atomic_json(out/'result.json',result);m.phase='HOLD_READY';return result
  def acquire(attempt):
   text='파란색 캔을 노란색 박스에 넣어줘' if demo is None else demo.command(1)['text']
   folder=out/f'blue_detection_{attempt}'
   if __import__('os').environ.get('RBY1_TASK_PLAN_CAPTURE'):
    from tools.task_capture_io import capture_to_folder
    capture_to_folder(['table1','table2'],folder,pick_label='blue can',place_label='yellow box',freeze_pair=('blue_can','yellow_box'))
    return folder
   if __import__('os').environ.get('RBY1_CAMERA_TRANSPORT') == 'ros2':
    from tools.ros_process import run
    run('tools.two_camera_detection', '--ros-cameras', 'table1', 'table2', '--pick-label', 'blue can', '--place-label', 'yellow box', '--max-updates', '10', '--confidence', '.15', '--device', __import__('os').environ.get('RBY1_DETECTION_DEVICE','cpu'), '--no-debug-images', '--semantic-db', '--output', folder)
   else:subprocess.run([sys.executable,'-m','tools.two_camera_detection',text,'--max-updates','10','--confidence','.10','--no-debug-images','--output',str(folder)],cwd=ROOT,check=True)
   return folder
  from tools.rgbd_render_policy import live_camera_window
  with live_camera_window():
   blue_folder,rejected=acquire_stable_window(acquire,build)
  second=rows_at(blue_folder)
  response_file=blue_folder/'capture_response.json'
  blue=json.loads(response_file.read_text())['frozen_candidate'] if response_file.exists() else build(second)
  blue['object_id']='blue_can';pink=box_at(second,'pink box');yellow=box_at(second,'yellow box');atomic_json(out/'blue_frozen.json',blue);atomic_json(out/'camera_inputs.json',dict(detection=str(blue_folder.resolve()),rejected_windows=rejected,pink_box=pink,yellow_box=yellow,uses_simulator_object_poses_for_targets=False));atomic_json(Path(__import__('os').environ.get('RBY1_FROZEN_CANDIDATE',RUNTIME_DIR/'perception/frozen_topdown/current.json')),blue)
  if demo is not None:
   blue_route=demo.resolve(1,second,blue_folder/'history.jsonl');blue['object_id']=blue_route['pick']['object_id'];demo.check_frozen_pick(blue_route,blue);yellow=blue_route['place']['observation']['container_geometry']
   demo.event('COMMAND_EXECUTION_STARTED',command_index=1,simulation_time_s=snapshot()['simulation_time_s'],same_sdk_stream=True)
  def record_blue(step,result):
   record_step(step,result)
  # Import after the shared pick/place module is initialized. Only normal-task
  # helpers are reused: no checkpoint/resume entry or second SDK is started.
  from tools.resume_remote_can_sequence import current_blue_work_profile,prepare_blue_workcell,complete_blue_transport
  work_profile=current_blue_work_profile(blue,getattr(m,'remote_profile',{}).get('blue_work_stance_profile'))
  blue=prepare_blue_workcell(m,blue,pink,out,record_blue,work_profile,fixed_base=True)
  record_blue('PICK_BLUE',pick(m,blue,pink))
  final_objects=complete_blue_transport(m,pink,yellow,out,record_blue,**({} if blue_route is None else dict(route=blue_route)))
  result=dict(passed=True,final_objects=final_objects,events=events,first_command_complete_sim_s=first_done,finished_sim_s=snapshot()['simulation_time_s'],started_sim_s=start,no_reset_between_commands=True,same_sdk_stream=True,object_attachment=False,both_can_bodies_dynamic=True,continuous_final_hold=True);atomic_json(out/'result.json',result);m.phase='HOLD_READY'
  if demo is not None:
   demo.event('COMMAND_EXECUTION_FINISHED',command_index=1,simulation_time_s=result['finished_sim_s'],passed=True)
   demo.event('DEMO_COMPLETE',passed=True,continuous_final_hold=True,simulation_time_s=result['finished_sim_s'])
  return result
 except Exception as exc:
  result=dict(passed=False,error=str(exc),events=events,object_id=getattr(m,'object_id',None),loaded=m.loaded,no_reset_between_commands=True);atomic_json(out/'result.json',result);print('REMOTE_FAULT_HOLD '+str(exc),flush=True)
  if demo is not None:demo.event('EXECUTION_FAULT_HOLD',error=str(exc),object_id=getattr(m,'object_id',None))
  while not __import__('os').environ.get('RBY1_GATEWAY_SOCKET') and not any(p.exists() for p in getattr(m,'stop_paths',[])) and not (RUNTIME_DIR/'stop_pick_place').exists():m.fault_hold();time.sleep(.05)
  raise
