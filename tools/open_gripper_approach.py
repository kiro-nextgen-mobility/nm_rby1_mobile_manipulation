"""Open-only vertical alignment and retreat; continuous pregrasp hold afterward."""
import json,time
from dataclasses import replace
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation
from tools.context import CONFIG_DIR,RUNTIME_DIR,PROJECT_ROOT
from tools.scene import snapshot
from tools.pose_goal import measured_controlled_tool
from tools.visual_mobile_workspace import config
from tools.live_arm_follow import FixedLiveController
from tools.gripper import state as hand_state
from rby1_mobile_manipulation.adapters.sdk import LocalSdk
from rby1_mobile_manipulation.core.pose_policy import rotation_quaternion
from rby1_mobile_manipulation.models import ControlOptions
from rby1_mobile_manipulation.runtime import atomic_json,command_lock

def main():
 out=PROJECT_ROOT/'verification/open_approach_20261023';out.mkdir(exist_ok=True);stop=RUNTIME_DIR/'stop_open_approach';stop.unlink(missing_ok=True)
 f=json.loads((RUNTIME_DIR/'perception/frozen_topdown/current.json').read_text());pre=np.array(f['pregrasp_pose_world']);grasp=np.array(f['grasp_pose_world']);cfg,pose,ref=config();cfg.update(tracking_height_range_m=[.75,1.4],max_joint_speed_rad_s=.4,max_joint_acceleration_rad_s2=.8,max_ee_linear_speed_m_s=.04,ee_reference_speed_m_s=.03,ee_reference_acceleration_m_s2=.06,orientation_reference_speed_rad_s=.2,orientation_reference_acceleration_rad_s2=.3,position_tolerance_m=.003,orientation_tolerance_deg=1.,sdk_send_period_s=.02,sdk_control_hold_time_s=.4)
 sdk=None;result={'passed':False,'physical_grasp_tested':False};history=[]
 with command_lock():
  try:
   sdk=LocalSdk(cfg);q0=np.array(sdk.initial.position);ai=list(sdk.model.right_arm_idx);ti=list(sdk.model.torso_idx);scene=snapshot();B0=np.array(scene['world_transforms']['base']);initial=measured_controlled_tool(scene)
   if np.linalg.norm(initial[:3,3]-pre[:3,3])>.01:raise RuntimeError('Must start within 1cm of frozen pregrasp')
   g=hand_state();right=next(h for h in g['hands'] if h['side']=='right')
   if right['command']!='open' or right['moving']:raise RuntimeError('Right hand must already be open and settled')
   if grasp[2,3]<.775:raise RuntimeError('Grasp TCP lower than tabletop clearance envelope')
   scene['visual_goal']=dict(scene['visual_goal'],world_position_m=pre[:3,3].tolist(),orientation_xyzw=rotation_quaternion(pre[:3,:3]));core=FixedLiveController(sdk.dynamics,sdk.model,sdk.initial,scene,cfg,pose,ref,ControlOptions(False,False,True),now=scene['simulation_time_s'],wall_time=time.time());core.preferred_arm=q0[ai].copy()
   ds=sdk.dynamics.make_state(['base','ee_right'],sdk.model.robot_joint_names);ds.set_q(q0);sdk.dynamics.compute_forward_kinematics(ds);lo=np.array(sdk.dynamics.get_limit_q_lower(ds)).ravel()[ai]+.03;hi=np.array(sdk.dynamics.get_limit_q_upper(ds)).ravel()[ai]-.03;seed=q0[ai].copy();checks=[]
   for alpha in np.linspace(0,1,16):
    desired=pre.copy();desired[:3,3]=(1-alpha)*pre[:3,3]+alpha*grasp[:3,3];local=np.linalg.inv(B0)@desired
    def residual(x):
     trial=q0.copy();trial[ai]=x;ds.set_q(trial);sdk.dynamics.compute_forward_kinematics(ds);t=core.tool.pose(sdk.dynamics.compute_transformation(ds,0,1));return np.r_[4*(t[:3,3]-local[:3,3]),Rotation.from_matrix(local[:3,:3]@t[:3,:3].T).as_rotvec()]
    sol=least_squares(residual,seed,bounds=(lo,hi),max_nfev=150);err=np.linalg.norm(residual(sol.x));delta=np.max(np.abs(sol.x-seed));checks.append(dict(alpha=float(alpha),residual=float(err),joint_step_rad=float(delta)))
    if err>.004 or delta>.35:raise RuntimeError('Continuous fixed-base descent IK failed')
    seed=sol.x.copy()
   atomic_json(out/'preflight.json',dict(candidate_id=f['id'],checks=checks,gripper_mode=g['mode'],gripper_collision_enabled=g['collision_enabled'],planned_descent_m=float(pre[2,3]-grasp[2,3])))
   sdk.start();sdk.send(replace(core.step(q0,scene,now=scene['simulation_time_s'],wall_time=time.time()),vx=0.,wz=0.,torso=q0[ti]));phase='DESCEND_OPEN';target=grasp.copy();stable=0;bottom_time=None;phase_start=time.monotonic();start=time.monotonic();last_sim=None;last_hand=0.;descended=None
   with (out/'history.jsonl').open('w') as log:
    while not stop.exists():
     scene=snapshot()
     if scene['simulation_time_s']==last_sim:time.sleep(.01);continue
     last_sim=scene['simulation_time_s'];q=np.array(sdk.state().position);B=np.array(scene['world_transforms']['base']);actual=measured_controlled_tool(scene);drift=np.linalg.norm(B[:2,3]-B0[:2,3]);torso=float(np.max(abs(q[ti]-q0[ti])))
     if drift>.003 or torso>np.deg2rad(2):raise RuntimeError('Fixed base/torso drift guard')
     if np.linalg.norm(actual[:2,3]-pre[:2,3])>.012 or actual[2,3]<.765:raise RuntimeError('Vertical approach corridor guard')
     if time.monotonic()-last_hand>1:
      right=next(h for h in hand_state()['hands'] if h['side']=='right');last_hand=time.monotonic()
      if right['command']!='open':raise RuntimeError('Hand no longer open')
     scene['visual_goal']=dict(scene['visual_goal'],world_position_m=target[:3,3].tolist(),orientation_xyzw=rotation_quaternion(target[:3,:3]));cmd=core.step(q,scene,now=last_sim,wall_time=time.time());sdk.send(replace(cmd,vx=0.,wz=0.,torso=q0[ti]))
     pe=float(np.linalg.norm(actual[:3,3]-target[:3,3]));ae=float(np.degrees(np.linalg.norm(Rotation.from_matrix(target[:3,:3]@actual[:3,:3].T).as_rotvec())));record=dict(phase=phase,wall_time_unix=time.time(),simulation_time_s=last_sim,elapsed_s=time.monotonic()-start,tcp_world=actual.tolist(),target_world=target.tolist(),position_error_m=pe,orientation_error_deg=ae,base_drift_m=float(drift),torso_drift_rad=torso,hand_command=right['command'],guard=bool(cmd.status.get('torso_guard_active') or cmd.status.get('environment_guard_active')));history.append(record);log.write(json.dumps(record)+'\n');log.flush();atomic_json(out/'status.json',record)
     if not cmd.status.get('height_ok',True):raise RuntimeError('Target rejected by tracking height policy')
     if record['guard']:raise RuntimeError('Arm collision guard')
     stable=stable+1 if pe<.003 and ae<1 else 0
     if phase=='DESCEND_OPEN' and stable>=8:phase='OBSERVE_OPEN';bottom_time=last_sim;descended=record;atomic_json(out/'bottom.json',record)
     if phase=='OBSERVE_OPEN' and last_sim-bottom_time>=3:phase='RETREAT_OPEN';target=pre.copy();stable=0;phase_start=time.monotonic()
     if phase=='RETREAT_OPEN' and stable>=8:
      result=dict(passed=True,candidate_id=f['id'],bottom=descended,returned=record,gripper_mode=g['mode'],gripper_collision_enabled=g['collision_enabled'],physical_grasp_tested=False,close_commands_sent=0,continuous_hold=True,scope='Open-only 15cm approach and retreat, fixed base/torso; no contact/force/grasp validation');atomic_json(out/'result.json',result);phase='HOLD_PREGRASP';print(json.dumps(result),flush=True)
     if phase!='HOLD_PREGRASP' and time.monotonic()-phase_start>120:raise RuntimeError('Approach phase timeout')
     time.sleep(.02)
  except Exception as e:
   result.update(passed=False,error=str(e));atomic_json(out/'result.json',result);raise
  finally:
   if sdk:sdk.close()
   atomic_json(out/'stopped.json',dict(wall_time_unix=time.time()))
if __name__=='__main__':main()
