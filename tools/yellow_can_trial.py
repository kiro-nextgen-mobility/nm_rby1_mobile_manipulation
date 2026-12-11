"""Camera-derived red-can to yellow-box trial with torso XY fixed throughout."""
import argparse,json,time,math,re,os
from contextlib import contextmanager
from pathlib import Path
import numpy as np
from tools.context import PROJECT_ROOT,CONFIG_DIR,RUNTIME_DIR
from tools.physical_pick_place import Manipulator
from tools.apply_yaw_z_place import body,place_endpoint
from tools.freeze_topdown_candidate import build
from tools.scene import snapshot
from tools.pose_goal import measured_controlled_tool
from tools.gripper import state as hand_state,command as hand_command
from rby1_mobile_manipulation.runtime import command_lock,atomic_json

@contextmanager
def record_stage_timing(m, stage):
 start = time.monotonic()
 sim_start = m.last_checked_simulation_time_s
 completed = False
 try:
  yield
  completed = True
 finally:
  sim_end = m.last_checked_simulation_time_s
  m.stage_timings.append(dict(stage=stage, completed=completed, start_monotonic_s=start,
   elapsed_wall_s=time.monotonic()-start, last_simulation_time_at_entry_s=sim_start,
   last_simulation_time_at_exit_s=sim_end, observed_simulation_elapsed_s=sim_end-sim_start))

def make_plan(m,detection,frozen=None,already_pregrasp=False,planned_pregrasp=None,*,measured_pregrasp=None):
 rows=[json.loads(x) for x in (detection/'history.jsonl').read_text().splitlines()];candidate=dict(frozen) if frozen is not None else build(rows);R=np.array(candidate['grasp_pose_world'])[:3,:3]
 if planned_pregrasp is not None:
  orientation_reference=planned_pregrasp[:3,:3]
 elif already_pregrasp:
  orientation_pose=measured_pregrasp if measured_pregrasp is not None else measured_controlled_tool(snapshot())
  orientation_reference=orientation_pose[:3,:3]
 else:
  old=json.loads((PROJECT_ROOT/'verification/orange_grasp_20261023/previous_can_candidate.json').read_text());orientation_reference=np.array(old['grasp_pose_world'])[:3,:3]
 if np.linalg.norm(R-orientation_reference)>np.linalg.norm(R@np.diag([-1,-1,1])-orientation_reference):
  for k in ('grasp_pose_world','pregrasp_pose_world'):
   T=np.array(candidate[k]);T[:3,:3]=T[:3,:3]@np.diag([-1,-1,1]);candidate[k]=T.tolist()
 grasp=np.array(candidate['grasp_pose_world']);pre=np.array(candidate['pregrasp_pose_world']);box=rows[-1]['matches']['place'][0]['container_geometry'];initial=planned_pregrasp if planned_pregrasp is not None else measured_pregrasp;ready=json.loads((CONFIG_DIR/'default_pose.json').read_text());qr=m.q.copy();qr[m.ti]=np.deg2rad(ready['torso_deg']);reference=body(m,qr)
 if already_pregrasp or planned_pregrasp is not None:
  from scipy.spatial.transform import Rotation
  if initial is None:initial=measured_controlled_tool(snapshot())
  position_error=float(np.linalg.norm(initial[:3,3]-pre[:3,3]));angle_error=float(Rotation.from_matrix(initial[:3,:3]@pre[:3,:3].T).magnitude())
  if position_error>.012 or angle_error>math.radians(2.):raise RuntimeError('Integrated pregrasp handoff not reached')
  # The blended approach already selected and physically attained this IK
  # branch. Continue its measured joints rather than resolving an old seed.
  qpre=m.q.copy();pre=initial.copy()
 else:
  seed=m.q.copy();prior=json.loads((PROJECT_ROOT/'verification/frozen_blend_20261023/facing_plan.json').read_text())['selected'];seed[m.ti]=prior['torso_joint_rad'];seed[m.ai]=prior['right_arm_rad'];qpre=m.solve(pre,seed)
 # Joint motion from ready is checked below, including chest XY at substeps.
 approach=[qpre];descend=m.cartesian(pre,grasp,qpre);lift=grasp.copy();lift[2,3]=max(grasp[2,3]+.10,box['opening_height_world_m']+.09)
 lift_path=m.cartesian(grasp,lift,descend[-1])
 corners=np.array(box['outer_rim_corners_xy_world_m']);xy=np.clip(m.B[:2,3],corners.min(0)+.075,corners.max(0)-.075);_,release=place_endpoint(m,np.r_[xy,box['opening_height_world_m']+.08],lift_path[-1]);above=release.copy();above[2,3]=lift[2,3];transfer=m.cartesian(lift,above,lift_path[-1]);lower=m.cartesian(above,release,transfer[-1]);qready=lower[-1].copy();qready[m.ti]=np.deg2rad(ready['torso_deg']);qready[m.ai]=np.deg2rad(ready['right_arm_deg'])
 from tools.compact_ready_return import compact_ready_return
 back,return_report=compact_ready_return(m,lower[-1],qready,box)
 phases=[('PREGRASP',approach),('DESCEND',descend),('LIFT',lift_path),('TRANSFER',transfer),('LOWER',lower),('COORDINATED_RETURN',back)];checks=[];q=m.q.copy()
 for phase,points in phases:
  for end in points:
   for a in np.linspace(0,1,16):
    qt=q+(end-q)*a;b=body(m,qt);error=float(np.linalg.norm(b[:2,3]-reference[:2,3]));angle=math.degrees(math.acos(float(np.clip(b[2,2],-1,1))))
    if error>.004 or angle>1.2:raise RuntimeError(f'Interpolated torso constraint failed in {phase}: {error:.4f}m')
    m.ds.set_q(qt);m.d.compute_forward_kinematics(m.ds);T=m.B@np.array(m.d.compute_transformation(m.ds,0,1))@m.tool
    if T[2,3]<.765:raise RuntimeError('TCP below tabletop envelope')
    distance_to_bin=np.linalg.norm(np.maximum(np.maximum(np.r_[corners.min(0),.752]-T[:3,3],T[:3,3]-np.r_[corners.max(0),box['opening_height_world_m']]),0))
    # Return uses the stricter per-link/individual-wall audit above, rather
    # than treating the hollow bin as a solid TCP-radius obstacle.
    if phase!='COORDINATED_RETURN' and distance_to_bin<.055:raise RuntimeError(f'Open hand envelope too close to bin in {phase}')
    checks.append(dict(phase=phase,xy_error_m=error,level_error_deg=angle,body_height_m=float(b[2,3]),body_yaw_deg=math.degrees(math.atan2(b[1,0],b[0,0]))))
   q=end
 return phases,dict(candidate=candidate,box=box,ready_return=return_report,release_pose_world=release.tolist(),torso_reference_xy=reference[:2,3].tolist(),initial_joint_position_rad=m.q.tolist(),base_world_at_planning=m.B.tolist(),pregrasp_seed_source='planned_blended_arrival' if planned_pregrasp is not None else 'measured_blended_arrival' if already_pregrasp else 'standalone_prior',checks=checks,joint_paths={k:[q.tolist() for q in v] for k,v in phases},no_simulator_truth_for_targets=True)

def wait_for_opposing_contacts(m,maximum_s=1.5):
 start=snapshot()['simulation_time_s'];wall_start=time.time();since=None
 while True:
  scene=m.check();m.send(m.q);now=scene['simulation_time_s'];cs=hand_state().get('pantry_object_contacts',{}).get(getattr(m,'object_id','red_can'),[]);fingers={int(re.search(r'l_dg_(\d)_',c['body']).group(1)) for c in cs if '/DG3FB_right/' in c['body'] and re.search(r'l_dg_(\d)_',c['body'])};opposing=1 in fingers and bool(fingers & {2,3});since=(now if since is None else since) if opposing else None
  if since is not None and now-since>=getattr(m,'speed_profile',{}).get('contact_stable_s',.12) and now-start>=getattr(m,'minimum_grasp_confirmation_s',.25):
   atomic_json(m.out/(getattr(m,'object_id','red_can')+'_grasp_confirmation.json'),dict(started_wall_time_unix=wall_start,finished_wall_time_unix=time.time(),duration_sim_s=now-start,stable_contact_sim_s=now-since,opposing_fingers=sorted(fingers),minimum_confirmation_s=getattr(m,'minimum_grasp_confirmation_s',.25)))
   return now-start
  if now-start>maximum_s:raise RuntimeError('Opposing contacts not established')
  time.sleep(.025)

def open_with_trace(m, label):
 if not os.environ.get('RBY1_GATEWAY_SOCKET'):
  return hand_command('open')
 trace = {}
 try:
  result = hand_command('open', trace=trace)
  trace['completed'] = True
  return result
 except Exception as exc:
  trace.update(completed=False, error=str(exc))
  raise
 finally:
  atomic_json(m.out/f'{label}_gripper_open_trace.json', trace)


def execute_integrated(m,detection,skip_pregrasp=True,prepared=None):
 """Continue on the caller's existing SDK stream and command lock."""
 m.torso_posture_limits_deg=[2,22.5,45,22.5,2,40]
 m.fast_ready_return_search=True
 short_config=CONFIG_DIR/'short_can_motion.json'
 if short_config.exists():
  motion_config = json.loads(short_config.read_text())
  m.ready_return_schedule_candidates = motion_config.get('ready_return_schedule_candidates', [])
  if getattr(m, 'descend_diagnostic_retime', False):
   m.descend_time_scale = float(motion_config['descend_timing_provisional']['time_scale'])
  elif getattr(m, 'enable_adaptive_descent', False):
   m.adaptive_descent_config = motion_config['descend_adaptive_provisional']
 frozen=json.loads(Path(os.environ.get('RBY1_FROZEN_CANDIDATE', RUNTIME_DIR/'perception/frozen_topdown/current.json')).read_text())
 preparation=getattr(m,'short_motion_preparation',None)
 if prepared is None:
  if preparation is not None and skip_pregrasp:
   phases,report=preparation.plan(m,detection,frozen,measured_controlled_tool(snapshot()))
  else:
   phases,report=make_plan(m,detection,frozen=frozen,already_pregrasp=skip_pregrasp)
 else:
  phases,report=prepared
  if report['candidate']['id']!=frozen['id'] or np.max(abs(np.array(report['initial_joint_position_rad'])[m.ix]-m.q[m.ix]))>.002 or np.max(abs(np.array(report['base_world_at_planning'])-m.B))>.001:raise RuntimeError('Prepared short path no longer matches measured arrival')
 atomic_json(m.out/'plan.json',report);m.torso_xy_reference=np.array(report['torso_reference_xy']);m.speed_scale=2.;m.settle_time_s=.12;transport=getattr(m,'speed_profile',{}).get('transport',1.);return_speed=getattr(m,'speed_profile',{}).get('return',transport);m.minimum_grasp_confirmation_s=getattr(m,'speed_profile',{}).get('grip_confirm_s',.25);m.phase_speed_multiplier={'LIFT_AND_TRANSFER':1.25*transport,'COORDINATED_RETURN':return_speed};m.sdk.config.update(max_joint_speed_rad_s=1.2*max(transport,return_speed),max_joint_acceleration_rad_s2=min(8.,3.2*max(transport,return_speed)**2));result=dict(passed=False,object_attachment=False,motion_speed_scale=2.,speed_profile=getattr(m,'speed_profile',{}),integrated_sdk_stream=True,candidate_id=frozen['id'])
 m.phase_time_scale={**getattr(m,'phase_time_scale',{}),'COORDINATED_RETURN':1.35}
 if m.remote_profile.get('unified_motion_speed',False):
  from tools.unified_motion import limits
  motion_limits=limits(m.speed_profile);m.sdk.config.update(max_joint_speed_rad_s=motion_limits['joint_speed_rad_s'],max_joint_acceleration_rad_s2=motion_limits['joint_acceleration_rad_s2'])
 from tools.task_speed_profile import apply_manipulation_policy
 apply_manipulation_policy(m)
 if skip_pregrasp:
  pre=np.array(report['candidate']['pregrasp_pose_world']);actual=measured_controlled_tool(snapshot())
  if np.linalg.norm(actual[:3,3]-pre[:3,3])>.012:raise RuntimeError('Integrated pregrasp handoff not reached')
  phases=[p for p in phases if p[0]!='PREGRASP']
 merged=[]
 for phase,points in phases:
  if phase=='LIFT' and not m.remote_profile.get('unified_motion_speed',False):merged.append(('LIFT_AND_TRANSFER',list(points)))
  elif phase=='TRANSFER' and not m.remote_profile.get('unified_motion_speed',False):merged[-1][1].extend(points)
  else:merged.append((phase,points))
 if preparation is not None:
  preparation.queue_timings(m,merged)
 open_with_trace(m, 'pregrasp');lift_reference=None;started=snapshot()['simulation_time_s']
 m.stage_timings = []
 m.last_checked_simulation_time_s = started
 for phase,points in merged:
  with record_stage_timing(m, phase):
   m.execute(points,phase)
   if phase in ('LIFT','LIFT_AND_TRANSFER'):
    result['lift_gain_m']=float(m.obj()[2]-lift_reference[2])
    if result['lift_gain_m']<.08:raise RuntimeError('Can did not physically lift')
  if phase=='DESCEND':
   with record_stage_timing(m, 'CLOSE'):
    m.phase='CLOSE';hand_command('grasp_force',force_n=5.,wait=False);result['grasp_confirmation_sim_s']=wait_for_opposing_contacts(m);tcp=measured_controlled_tool(snapshot());lift_reference=m.obj();m.offset=lift_reference-tcp[:3,3];m.grasp_relative=tcp[:3,:3].T@m.offset;m.loaded=True
  if phase=='LOWER':
   with record_stage_timing(m, 'RELEASE'):
    m.phase='RELEASE';m.loaded=False;open_with_trace(m, 'release');m.wait(.15)
 m.wait(.2);can=m.obj();corners=np.array(report['box']['outer_rim_corners_xy_world_m']);inside=bool(np.all(can[:2]>corners.min(0)+.02) and np.all(can[:2]<corners.max(0)-.02) and .76<can[2]<report['box']['opening_height_world_m']);ready=json.loads((CONFIG_DIR/'default_pose.json').read_text());actual=np.array(m.sdk.state().position);error=max(float(np.max(np.abs(np.degrees(actual[ix])-ready[group+'_deg']))) for group,ix in [('torso',m.ti),('right_arm',m.ai),('left_arm',list(m.sdk.model.left_arm_idx))]);result.update(passed=inside and error<2.,can_world_m=can.tolist(),inside_box=inside,torso_xy_fixed=True,returned_to_compact_ready=error<2.,ready_error_deg=error,manipulation_sim_s=snapshot()['simulation_time_s']-started,continuous_final_hold=True);atomic_json(m.out/'result.json',result)
 if not result['passed']:raise RuntimeError('Placement or compact ready return failed')
 m.phase='HOLD_READY';return result

def main():
 p=argparse.ArgumentParser();p.add_argument('--name',required=True);p.add_argument('--execute',action='store_true');p.add_argument('--speed-scale',type=float,default=1.);p.add_argument('--timing-reference',type=Path);p.add_argument('--detection-dir',type=Path,default=PROJECT_ROOT/'verification/pick_place_20261027/yellow_restart_detection');a=p.parse_args();out=PROJECT_ROOT/'verification/pick_place_20261027'/a.name;out.mkdir(parents=True,exist_ok=True);m=Manipulator(out,start_stream=False,speed_scale=a.speed_scale);result={'passed':False,'object_attachment':False,'motion_speed_scale':a.speed_scale,'grasp_release_waits_scaled':False}
 if a.timing_reference:
  first={};last={}
  for line in a.timing_reference.open():
   r=json.loads(line);first.setdefault(r['phase'],r['simulation_time_s']);last[r['phase']]=r['simulation_time_s']
  waits={'DESCEND':.4,'LIFT':1.4,'TRANSFER':.4,'LOWER':.4,'RETREAT':3.4};m.phase_duration_reference={phase:last[phase]-first[phase]-wait for phase,wait in waits.items()};result['phase_duration_reference_s']=m.phase_duration_reference
 try:
  phases,report=make_plan(m,a.detection_dir);report.update(motion_speed_scale=a.speed_scale,phase_duration_reference_s=getattr(m,'phase_duration_reference',{}));atomic_json(out/'plan.json',report);print('PLAN_OK',flush=True)
  if not a.execute:return
  with command_lock():
   (RUNTIME_DIR/'stop_pick_place').unlink(missing_ok=True);m.torso_xy_reference=np.array(report['torso_reference_xy']);m.sdk.start();m.send(m.q);hand_command('open');before=m.obj();lift_reference=None
   try:
    for phase,points in phases:
     m.execute(points,phase)
     if phase=='DESCEND':
      m.phase='CLOSE';hand_command('grasp_force',force_n=5.,wait=False);m.wait(2.);cs=hand_state().get('pantry_object_contacts',{}).get(getattr(m,'object_id','red_can'),[]);fingers={int(re.search(r'l_dg_(\d)_',c['body']).group(1)) for c in cs if '/DG3FB_right/' in c['body'] and re.search(r'l_dg_(\d)_',c['body'])}
      if not (1 in fingers and fingers & {2,3}):raise RuntimeError('Opposing contacts absent')
      tcp=measured_controlled_tool(snapshot());lift_reference=m.obj();m.offset=lift_reference-tcp[:3,3];m.grasp_relative=tcp[:3,:3].T@m.offset;m.loaded=True
     if phase=='LIFT':
      m.wait(1.);gain=float(m.obj()[2]-lift_reference[2]);result['lift_gain_m']=gain
      if gain<.08:raise RuntimeError('Can did not physically lift')
     if phase=='LOWER':m.phase='RELEASE';m.loaded=False;hand_command('open');m.wait(3.)
    m.wait(3.);can=m.obj();corners=np.array(report['box']['outer_rim_corners_xy_world_m']);inside=bool(np.all(can[:2]>corners.min(0)+.02) and np.all(can[:2]<corners.max(0)-.02) and .76<can[2]<report['box']['opening_height_world_m']);result.update(passed=inside,can_world_m=can.tolist(),inside_box=inside,torso_xy_fixed=True,continuous_final_hold=True);atomic_json(out/'result.json',result);print(json.dumps(result),flush=True);m.phase='HOLD'
    while not (RUNTIME_DIR/'stop_pick_place').exists():m.wait(.3)
   except Exception as exc:
    result.update(passed=False,error=str(exc),safe_hold=True);atomic_json(out/'result.json',result);print('FAULT_HOLD '+str(exc),flush=True)
    while not (RUNTIME_DIR/'stop_pick_place').exists():m.fault_hold();time.sleep(.03)
 finally:m.close()
if __name__=='__main__':main()
