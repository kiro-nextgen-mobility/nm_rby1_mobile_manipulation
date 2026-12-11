"""Physical can grasp: contact, 5cm lift, lower, release and retreat."""
import json,time,re,subprocess,sys
from dataclasses import replace
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation
from tools.context import CONFIG_DIR,RUNTIME_DIR,PROJECT_ROOT
from tools.scene import snapshot
from tools.pose_goal import measured_controlled_tool
from tools.visual_mobile_workspace import config
from tools.live_arm_follow import FixedLiveController
from tools.gripper import state as hand_state,command as hand_command
from tools.gripper_contact_geometry import ContactGeometry
from rby1_mobile_manipulation.adapters.sdk import LocalSdk
from rby1_mobile_manipulation.core.pose_policy import rotation_quaternion
from rby1_mobile_manipulation.models import ControlOptions
from rby1_mobile_manipulation.runtime import atomic_json,command_lock

def main():
 object_id=sys.argv[sys.argv.index('--object')+1] if '--object' in sys.argv else 'red_can'
 if object_id not in ('red_can','orange','apple'):raise ValueError('Unsupported contact test object')
 resume='--resume-contact' in sys.argv;recover='--recover-only' in sys.argv;contact_only='--contact-only' in sys.argv;force_grasp='--position-close-only' not in sys.argv
 out=PROJECT_ROOT/('verification/physical_can_contact_hold_20261023' if resume else 'verification/physical_can_axial_comp_20261023');out=PROJECT_ROOT/'verification/physical_can_loaded_hold_20261023' if contact_only else (PROJECT_ROOT/'verification/physical_can_recovery_20261023' if recover else out);
 if '--evidence-name' in sys.argv:
  name=sys.argv[sys.argv.index('--evidence-name')+1]
  if not re.fullmatch(r'[a-z0-9_]+',name):raise ValueError('Invalid evidence name')
  out=PROJECT_ROOT/'verification'/name
 out.mkdir(exist_ok=True);stop=RUNTIME_DIR/'stop_physical_can';stop.unlink(missing_ok=True)
 f=json.loads((RUNTIME_DIR/'perception/frozen_topdown/current.json').read_text());pre=np.array(f['pregrasp_pose_world']);grasp=np.array(f['grasp_pose_world']);cfg,pose,ref=config();cfg.update(tracking_height_range_m=[.75,1.4],max_joint_speed_rad_s=.4,max_joint_acceleration_rad_s2=.8,max_ee_linear_speed_m_s=.04,ee_reference_speed_m_s=.03,ee_reference_acceleration_m_s2=.06,orientation_reference_speed_rad_s=.2,orientation_reference_acceleration_rad_s2=.3,position_tolerance_m=.003,orientation_tolerance_deg=1.,sdk_send_period_s=.02,sdk_control_hold_time_s=.4)
 sdk=None;result={'passed':False,'physical_grasp_tested':False};history=[]
 with command_lock():
  try:
   sdk=LocalSdk(cfg);q0=np.array(sdk.initial.position);ai=list(sdk.model.right_arm_idx);ti=list(sdk.model.torso_idx);scene=snapshot();B0=np.array(scene['world_transforms']['base']);initial=measured_controlled_tool(scene)
   if np.linalg.norm(initial[:3,3]-pre[:3,3])>(.19 if resume else .16):raise RuntimeError('Must start near the frozen pregrasp corridor')
   g=hand_state()
   if g['mode']!='physical_articulated' or not g['collision_enabled']:raise RuntimeError('Physical hand required')
   def object_state():
    raw=json.loads(subprocess.check_output(['docker','exec','rby1-research-isaac61','cat','/tmp/rby1_pantry_state.json'],text=True,timeout=3));return next(o for o in raw['two_tables']['objects'] if o['id']==object_id)
   obj=object_state()
   if obj.get('kinematic_enabled',True):raise RuntimeError('Can must be dynamic from startup')
   initial_can=np.array(obj['position_world_m']);lift_reference=None;closed_time=None;lift_time=None;release_time=None;contacts_seen=set();lift_samples=[]
   right=next(h for h in g['hands'] if h['side']=='right')
   if not resume and (right['command']!='open' or right['moving']):raise RuntimeError('Right hand must already be open and settled')
   if grasp[2,3]<.775:raise RuntimeError('Grasp TCP lower than tabletop clearance envelope')
   scene['visual_goal']=dict(scene['visual_goal'],world_position_m=pre[:3,3].tolist(),orientation_xyzw=rotation_quaternion(pre[:3,:3]));core=FixedLiveController(sdk.dynamics,sdk.model,sdk.initial,scene,cfg,pose,ref,ControlOptions(False,False,True),now=scene['simulation_time_s'],wall_time=time.time());core.preferred_arm=q0[ai].copy()
   ds=sdk.dynamics.make_state(['base','ee_right'],sdk.model.robot_joint_names);ds.set_q(q0);sdk.dynamics.compute_forward_kinematics(ds);lo=np.array(sdk.dynamics.get_limit_q_lower(ds)).ravel()[ai]+.03;hi=np.array(sdk.dynamics.get_limit_q_upper(ds)).ravel()[ai]-.03;seed=q0[ai].copy();checks=[]
   path=[]
   if not resume and not recover:
    for start_pose,end_pose in ((initial,pre),(pre,grasp)):
     for alpha in np.linspace(0,1,16):
      desired=pre.copy();desired[:3,3]=(1-alpha)*start_pose[:3,3]+alpha*end_pose[:3,3];path.append((float(alpha),desired))
   for alpha,desired in path:
    local=np.linalg.inv(B0)@desired
    def residual(x):
     trial=q0.copy();trial[ai]=x;ds.set_q(trial);sdk.dynamics.compute_forward_kinematics(ds);t=core.tool.pose(sdk.dynamics.compute_transformation(ds,0,1));return np.r_[4*(t[:3,3]-local[:3,3]),Rotation.from_matrix(local[:3,:3]@t[:3,:3].T).as_rotvec()]
    sol=least_squares(residual,seed,bounds=(lo,hi),max_nfev=150);err=np.linalg.norm(residual(sol.x));delta=np.max(np.abs(sol.x-seed));checks.append(dict(alpha=float(alpha),residual=float(err),joint_step_rad=float(delta)))
    if err>.004 or delta>.35:raise RuntimeError('Continuous fixed-base descent IK failed')
    seed=sol.x.copy()
   atomic_json(out/'preflight.json',dict(candidate_id=f['id'],checks=checks,gripper_mode=g['mode'],gripper_collision_enabled=g['collision_enabled'],planned_descent_m=float(pre[2,3]-grasp[2,3])))
   scene=snapshot();scene['visual_goal']=dict(scene['visual_goal'],world_position_m=(initial if resume else pre)[:3,3].tolist(),orientation_xyzw=rotation_quaternion(pre[:3,:3]));sdk.start();sdk.send(replace(core.step(q0,scene,now=scene['simulation_time_s'],wall_time=time.time()),vx=0.,wz=0.,torso=q0[ti]));phase='INITIAL_PREGRASP';target=pre.copy();geometry=ContactGeometry();hand_physics=json.loads((PROJECT_ROOT/'assets/grippers/dg3f_b/physics.json').read_text());closed_flexion=hand_physics['closed_flexion_deg'];contact_since=None;closure=0.;contact_base=grasp.copy();stable=0;bottom_time=None;phase_start=time.monotonic();start=time.monotonic();last_sim=None;last_hand=0.;descended=None
   if resume:
    if np.linalg.norm(initial[:3,3]-grasp[:3,3])>.035:raise RuntimeError('Contact resume must start at grasp')
    phase='CLOSE';closure=float(np.clip((right['target_positions_deg']['j_dg_1_3']-80.)/(closed_flexion[0]-80.),0.,1.));closed_time=scene['simulation_time_s'];result['physical_grasp_tested']=True;target=initial.copy();grasp=initial.copy();contact_base=initial.copy()
   with (out/'history.jsonl').open('w') as log:
    while not stop.exists():
     scene=snapshot()
     if scene['simulation_time_s']==last_sim:time.sleep(.01);continue
     last_sim=scene['simulation_time_s'];q=np.array(sdk.state().position);B=np.array(scene['world_transforms']['base']);actual=measured_controlled_tool(scene);drift=np.linalg.norm(B[:2,3]-B0[:2,3]);torso=float(np.max(abs(q[ti]-q0[ti])))
     if drift>.003 or torso>np.deg2rad(2):raise RuntimeError('Fixed base/torso drift guard')
     if np.linalg.norm(actual[:2,3]-pre[:2,3])>.035 or actual[2,3]<.75:raise RuntimeError('Vertical approach corridor guard')
     if time.monotonic()-last_hand>.05:
      g=hand_state();right=next(h for h in g['hands'] if h['side']=='right');last_hand=time.monotonic()
      if g.get('pantry_table_contacts'):raise RuntimeError('Hand contacts pantry furniture')
     if phase=='CLOSE' and not resume and not force_grasp:
      nominal=dict(geometry.ready)
      for finger in (1,2,3):
       nominal[f'j_dg_{finger}_3']=80.+(closed_flexion[0]-80.)*closure;nominal[f'j_dg_{finger}_4']=15.+(closed_flexion[1]-15.)*closure
      shift=geometry.center_in_tcp(nominal);target=grasp.copy();target[2,3]-=(grasp[:3,:3]@shift)[2]
     scene['visual_goal']=dict(scene['visual_goal'],world_position_m=target[:3,3].tolist(),orientation_xyzw=rotation_quaternion(target[:3,:3]));cmd=core.step(q,scene,now=last_sim,wall_time=time.time());sdk.send(replace(cmd,vx=0.,wz=0.,torso=q0[ti]))
     pe=float(np.linalg.norm(actual[:3,3]-target[:3,3]));ae=float(np.degrees(np.linalg.norm(Rotation.from_matrix(target[:3,:3]@actual[:3,:3].T).as_rotvec())));obj=object_state();can=np.array(obj['position_world_m']);
     if obj.get('kinematic_enabled',True):raise RuntimeError('Can unexpectedly became kinematic')
     active=[c for c in g.get('pantry_object_contacts',{}).get(object_id,g.get('pantry_contacts',[]) if object_id=='red_can' else []) if '/DG3FB_right/' in c['body']];fingers={int(re.search(r'l_dg_(\d)_',c['body']).group(1)) for c in active if re.search(r'l_dg_(\d)_',c['body'])};contacts_seen.update(fingers)
     opposing=1 in fingers and bool(fingers & {2,3})
     contact_since=(last_sim if contact_since is None else contact_since) if opposing else None
     record=dict(object_id=object_id,kinematic_enabled=obj.get('kinematic_enabled'),can_world_m=can.tolist(),contact_fingers=sorted(fingers),contacts=active,gripper_max_effort_nm=g.get('drive_max_effort_nm'),phase=phase,wall_time_unix=time.time(),simulation_time_s=last_sim,elapsed_s=time.monotonic()-start,tcp_world=actual.tolist(),target_world=target.tolist(),position_error_m=pe,orientation_error_deg=ae,base_drift_m=float(drift),torso_drift_rad=torso,hand_command=right['command'],closure=closure,hand_positions_deg=right['positions_deg'],hand_targets_deg=right['target_positions_deg'],drive_debug=g.get('debug'),guard=bool(cmd.status.get('torso_guard_active') or cmd.status.get('environment_guard_active')));history.append(record);log.write(json.dumps(record)+'\n');log.flush();atomic_json(out/'status.json',record)
     if not cmd.status.get('height_ok',True):raise RuntimeError('Target rejected by tracking height policy')
     if record['guard']:raise RuntimeError('Arm collision guard')
     pose_tolerance=.008 if phase=='CLOSE' and opposing else .003
     stable=stable+1 if pe<pose_tolerance and ae<1 else 0
     if phase=='INITIAL_PREGRASP' and stable>=8:
      if recover:
       phase='HOLD_PREGRASP';atomic_json(out/'result.json',dict(passed=True,scope='Open hand return to pregrasp and continuous hold only',physical_grasp_tested=False,returned=record))
      else:phase='DESCEND_OPEN';target=grasp.copy();stable=0;phase_start=time.monotonic()
     if phase=='DESCEND_OPEN' and stable>=8:phase='OBSERVE_OPEN';bottom_time=last_sim;descended=record;atomic_json(out/'bottom.json',record)
     if phase=='OBSERVE_OPEN' and last_sim-bottom_time>=2:
      if np.linalg.norm(can-initial_can)>.02:raise RuntimeError('Object displaced during open approach')
      result['physical_grasp_tested']=True;closure=1. if force_grasp else .1;hand_command('grasp_force' if force_grasp else 'close',wait=False,closure=closure,force_n=5.);phase='CLOSE';closed_time=last_sim;phase_start=time.monotonic()
     if not force_grasp and not resume and phase=='CLOSE' and stable>=3 and not right['moving'] and closure<.8:
      closure=min(1.,closure+.1);hand_command('close',wait=False,closure=closure);stable=0;closed_time=last_sim
     if phase=='CLOSE' and closure>=.799 and opposing and contact_since is not None and last_sim-contact_since>=.3 and last_sim-closed_time>=(2. if force_grasp else .6) and not right['moving']:
      if not opposing:raise RuntimeError('Insufficient opposing finger contact; lift not attempted')
      if contact_only:
       phase='HOLD_CONTACT';target=actual.copy();atomic_json(out/'contact_ready.json',record);continue
      grasp=actual.copy();lift_reference=can.copy();contact_base=grasp.copy();contact_base[2,3]+=.05;target=contact_base.copy();stable=0;phase='LIFT';phase_start=time.monotonic()
     if phase=='LIFT' and stable>=8:
      lift_time=last_sim;phase='HOLD_LIFT'
      subprocess.run(['docker','exec','rby1-research-isaac61','touch','/tmp/rby1_two_table_view'],check=True)
     if phase=='HOLD_LIFT':
      lift_samples.append(dict(height_gain_m=float(can[2]-lift_reference[2]),can_to_tcp_m=(can-actual[:3,3]).tolist(),contact_fingers=sorted(fingers)))
      if can[2]-lift_reference[2]<.03:raise RuntimeError('Can did not lift or slipped')
      if last_sim-lift_time>=3:
       contact_base=grasp.copy();target=contact_base.copy();stable=0;phase='LOWER';phase_start=time.monotonic()
     if phase=='LOWER' and stable>=8:
      closure=0. if force_grasp else max(0.,closure-.1);hand_command('open' if force_grasp else 'close',wait=False,closure=closure);release_time=last_sim;phase='RELEASE';stable=0
     if phase=='RELEASE' and stable>=3 and not right['moving'] and closure>0:
      closure=max(0.,closure-.1)
      if closure<.01:closure=0.;hand_command('open',wait=False)
      else:hand_command('close',wait=False,closure=closure)
      stable=0;release_time=last_sim
     if phase=='RELEASE' and closure==0 and not right['moving'] and last_sim-release_time>=2:
      if right['position_error_deg']>5 or can[2]>initial_can[2]+.015:raise RuntimeError('Open hand did not release can onto support')
      target=pre.copy();stable=0;phase='RETREAT_OPEN';phase_start=time.monotonic()
     if phase=='RETREAT_OPEN' and stable>=8:
      result=dict(passed=True,candidate_id=f['id'],object_id=object_id,bottom=descended,returned=record,gripper_mode=g['mode'],gripper_collision_enabled=g['collision_enabled'],physical_grasp_tested=True,close_commands_sent=('J-transpose fingertip force, single 5N and pair 2.5N each; tilt correction and torque caps' if force_grasp else 'Staged position closure, diagnostic only'),finger_drive_overrides=g.get('finger_drive_overrides',{}),continuous_hold=True,contact_fingers_seen=sorted(contacts_seen),lift_samples=lift_samples,initial_can_world_m=initial_can.tolist(),released_can_world_m=can.tolist(),drive_max_effort_nm=g.get('drive_max_effort_nm'),object_attachment=False,scope=f'Dynamic pantry {object_id}; fixed-base contact grasp, 5cm lift, lower, release and retreat. Simulator only, no hardware force calibration.');atomic_json(out/'result.json',result);phase='HOLD_PREGRASP';print(json.dumps(result),flush=True)
     if phase not in ('HOLD_PREGRASP','HOLD_CONTACT') and time.monotonic()-phase_start>120:raise RuntimeError('Approach phase timeout')
     time.sleep(.02)
  except Exception as e:
   result.update(passed=False,error=str(e));atomic_json(out/'result.json',result);raise
  finally:
   if sdk:sdk.close()
   atomic_json(out/'stopped.json',dict(wall_time_unix=time.time()))
if __name__=='__main__':main()
