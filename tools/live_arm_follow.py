"""Fixed-base continuous arm following of the camera-only live pregrasp provider."""
import argparse,json,time
from dataclasses import replace
from pathlib import Path
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation
from tools.context import PROJECT_ROOT,RUNTIME_DIR
from tools.scene import snapshot
from tools.pose_goal import measured_controlled_tool
from tools.visual_mobile_workspace import config
from rby1_mobile_manipulation.runtime import atomic_json,command_lock
from rby1_mobile_manipulation.adapters.sdk import LocalSdk
from rby1_mobile_manipulation.models import ControlOptions
from rby1_mobile_manipulation.core.pose_controller import PoseController
from rby1_mobile_manipulation.core.pose_policy import rotation_quaternion

class FixedLiveController(PoseController):
    def tracking_weight(self,value):return 1.
    def arm_posture_preference(self,q,base):return np.clip(.15*(self.preferred_arm-q[self.idx]),-.15,.15)

def main():
    p=argparse.ArgumentParser();p.add_argument('--park',action='store_true');a=p.parse_args();out=RUNTIME_DIR/'live_arm_follow';out.mkdir(exist_ok=True);stop=out/'stop';stop.unlink(missing_ok=True);(out/'stopped.json').unlink(missing_ok=True)
    cfg,pose,ref=config();cfg.update(max_joint_speed_rad_s=.8,max_joint_acceleration_rad_s2=1.5,max_ee_linear_speed_m_s=.15,ee_reference_speed_m_s=.15,ee_reference_acceleration_m_s2=.3,orientation_reference_speed_rad_s=.4,orientation_reference_acceleration_rad_s2=.7,position_tolerance_m=.005,orientation_tolerance_deg=1.5,sdk_send_period_s=.02,sdk_control_hold_time_s=.4)
    frozen=np.array(json.loads((RUNTIME_DIR/'perception/frozen_topdown/current.json').read_text())['pregrasp_pose_world'])
    sdk=None
    with command_lock():
      try:
        sdk=LocalSdk(cfg);q0=np.array(sdk.initial.position);ai=list(sdk.model.right_arm_idx);ti=list(sdk.model.torso_idx);scene=snapshot();B0=np.array(scene['world_transforms']['base']);accepted=measured_controlled_tool(scene)
        if a.park:accepted=frozen.copy();accepted[:3,3]+=[.12,-.08,.12]
        scene['visual_goal']=dict(scene['visual_goal'],world_position_m=accepted[:3,3].tolist(),orientation_xyzw=rotation_quaternion(accepted[:3,:3]))
        core=FixedLiveController(sdk.dynamics,sdk.model,sdk.initial,scene,cfg,pose,ref,ControlOptions(False,False,True),now=scene['simulation_time_s'],wall_time=time.time());core.preferred_arm=q0[ai].copy()
        ds=sdk.dynamics.make_state(['base','ee_right'],sdk.model.robot_joint_names);ds.set_q(q0);sdk.dynamics.compute_forward_kinematics(ds);lo=np.array(sdk.dynamics.get_limit_q_lower(ds)).reshape(-1)[ai]+.03;hi=np.array(sdk.dynamics.get_limit_q_upper(ds)).reshape(-1)[ai]-.03
        sdk.start();last_sim=None;last_goal=None;accepted_id=None;stable=0;start=time.monotonic()
        with (out/('park_history.jsonl' if a.park else 'history.jsonl')).open('a') as history:
          while not stop.exists():
            scene=snapshot()
            if scene['simulation_time_s']==last_sim:time.sleep(.01);continue
            last_sim=scene['simulation_time_s'];q=np.array(sdk.state().position);B=np.array(scene['world_transforms']['base']);drift=np.linalg.norm(B[:2,3]-B0[:2,3])
            if drift>.003:raise RuntimeError('Fixed base drift exceeded 3mm')
            state={'phase':'PARK' if a.park else 'WAITING_FOR_TARGET'}
            if not a.park:
                try:state=json.loads((RUNTIME_DIR/'perception/live_pregrasp/latest.json').read_text())
                except (OSError,ValueError):pass
                if time.time()-state.get('wall_time_unix',0)>1:state['phase']='HOLD_PROVIDER_STALE'
                goal_id=state.get('goal_id')
                if goal_id and goal_id!=last_goal and state['phase']=='TRACKING':
                    desired=np.array(state['pregrasp_pose_world']);goal=np.linalg.inv(B)@desired
                    def residual(x):
                        trial=q.copy();trial[ai]=x;ds.set_q(trial);sdk.dynamics.compute_forward_kinematics(ds);t=core.tool.pose(sdk.dynamics.compute_transformation(ds,0,1));return np.r_[4*(t[:3,3]-goal[:3,3]),Rotation.from_matrix(goal[:3,:3]@t[:3,:3].T).as_rotvec()]
                    sol=least_squares(residual,np.clip(q[ai],lo,hi),bounds=(lo,hi),max_nfev=120)
                    if np.linalg.norm(residual(sol.x))<.006:
                        accepted=desired;accepted_id=goal_id;core.preferred_arm=sol.x.copy()
                    else:state['phase']='HOLD_UNREACHABLE'
                    last_goal=goal_id
            scene['visual_goal']=dict(scene['visual_goal'],world_position_m=accepted[:3,3].tolist(),orientation_xyzw=rotation_quaternion(accepted[:3,:3]))
            command=core.step(q,scene,now=scene['simulation_time_s'],wall_time=time.time());sdk.send(replace(command,vx=0.,wz=0.,torso=q0[ti]))
            actual=measured_controlled_tool(scene);pe=np.linalg.norm(actual[:3,3]-accepted[:3,3]);ae=np.degrees(np.linalg.norm(Rotation.from_matrix(accepted[:3,:3]@actual[:3,:3].T).as_rotvec()))
            record={'wall_time_unix':time.time(),'simulation_time_s':last_sim,'elapsed_s':time.monotonic()-start,'phase':state['phase'],'accepted_goal_id':accepted_id,'provider_goal_id':state.get('goal_id'),'target_pose_world':accepted.tolist(),'measured_tcp_world':actual.tolist(),'position_error_m':float(pe),'orientation_error_deg':float(ae),'base_drift_m':float(drift),'torso_joint_drift_rad':float(np.max(np.abs(q[ti]-q0[ti]))),'guard':command.status['torso_guard_active'] or command.status['environment_guard_active'],'tracking_continues':True}
            atomic_json(out/'status.json',record);history.write(json.dumps(record)+'\n');history.flush();stable=stable+1 if pe<.005 and ae<1.5 else 0
            if a.park and stable>=8:print(json.dumps(record),flush=True);break
            if a.park and time.monotonic()-start>90:raise RuntimeError('Park timed out')
            time.sleep(.02)
      finally:
        if sdk:sdk.close()
        atomic_json(out/'stopped.json',{'wall_time_unix':time.time()})
if __name__=='__main__':main()
