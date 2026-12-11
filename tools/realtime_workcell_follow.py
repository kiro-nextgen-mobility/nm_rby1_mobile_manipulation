"""Continuous fixed-body Cartesian pre-grasp tracking with persistent FCL checks."""
import json,subprocess,time
from pathlib import Path
from types import SimpleNamespace
import numpy as np
from tools.context import CONFIG_DIR,RUNTIME_DIR,SIMULATOR_CONTAINER
from tools.scene import snapshot
from tools.pose_goal import measured_controlled_tool
from rby1_mobile_manipulation.core.pose_controller import PoseController
from tools.execute_planned_trajectory import CollisionMonitor
from rby1_mobile_manipulation.adapters.sdk import LocalSdk
from rby1_mobile_manipulation.models import ControlOptions
from rby1_mobile_manipulation.runtime import command_lock
from rby1_mobile_manipulation.core.pose_policy import rotation_quaternion

class FixedArmTracker(PoseController):
    def tracking_weight(self,weight):return 1.

def main():
    read=lambda name:json.loads((CONFIG_DIR/name).read_text())
    cfg=read('live_blending_config.json');cfg.update(read('stage2_pose_config.json'));cfg['tool_frame']=read('tool_frame.json')
    cfg.update(max_joint_speed_rad_s=.35,max_joint_acceleration_rad_s2=.7,max_ee_linear_speed_m_s=.06,ee_reference_speed_m_s=.05,ee_reference_acceleration_m_s2=.10)
    cfg['dls_damping']=max(.06,cfg['dls_damping'])
    stop=RUNTIME_DIR/'stop_realtime_workcell';stop.unlink(missing_ok=True);log=(RUNTIME_DIR/'realtime_workcell_history.jsonl').open('a',buffering=1);sdk=None;monitor=None
    with command_lock():
        try:
            sdk=LocalSdk(cfg);names=list(sdk.model.robot_joint_names);idx=sdk.model.right_arm_idx
            geometry=json.loads((RUNTIME_DIR/'moveit_model/isaac_scene.json').read_text());source=RUNTIME_DIR/'moveit_model/realtime_scene.json';source.write_text(json.dumps({'isaac_scene':geometry,'collision_margin_m':.02}));monitor=CollisionMonitor(source)
            def scene_goal():
                scene=snapshot();target=json.loads(subprocess.check_output(['docker','exec',SIMULATOR_CONTAINER,'cat','/tmp/rby1_workcell_grasp_state.json'],text=True,timeout=1))
                if max(time.time()-scene['wall_time_unix'],time.time()-target['wall_time_unix'])>1:raise RuntimeError('Telemetry stale')
                T=np.array(target['pregrasp_pose_world']);scene['visual_goal']=dict(scene['visual_goal'],world_position_m=T[:3,3].tolist(),orientation_xyzw=rotation_quaternion(T[:3,:3]));return scene,T,target['wall_time_unix']
            scene,T,_=scene_goal();initial_goal=T.copy();base0=np.array(scene['world_transforms']['base']);core=FixedArmTracker(sdk.dynamics,sdk.model,sdk.initial,scene,cfg,read('default_pose.json'),read('torso_z_reference.json'),ControlOptions(False,False,True),now=time.monotonic(),wall_time=time.time());sdk.start();cycle=0;last=time.monotonic()
            while not stop.exists():
                tick=time.monotonic();scene,T,target_stamp=scene_goal();state=sdk.state();q=np.array(state.position);core.qcommand=q[idx].copy();command=core.step(q,scene,now=tick,wall_time=time.time());reason=None
                geometry=json.loads((RUNTIME_DIR/'moveit_model/isaac_scene.json').read_text())
                if time.time()-geometry['wall_time_unix']>1:raise RuntimeError('Collision scene stale')
                monitor.process.stdin.write(json.dumps({'update_scene':{'isaac_scene':geometry,'collision_margin_m':.02}})+'\n');monitor.process.stdin.flush()
                if not monitor.read().get('updated'):raise RuntimeError('Collision geometry refresh failed')
                try:
                    if np.linalg.norm(T[:3,3]-initial_goal[:3,3])>.20:raise RuntimeError('Outside initial 20cm local tracking region')
                    if np.linalg.norm(np.array(scene['world_transforms']['base'])[:2,3]-base0[:2,3])>.01:raise RuntimeError('Base drift')
                    candidate=q.copy();candidate[idx]=command.right_arm
                    if abs(candidate[idx[6]])>np.deg2rad(60) or abs(candidate[idx[4]])>np.deg2rad(60) or abs(candidate[idx[5]])>np.deg2rad(90):raise RuntimeError('Wrist comfort limit')
                    count=max(1,int(np.ceil(np.max(np.abs(candidate-q))/.005)))
                    monitor.check(names,q)
                    for k in range(1,count+1):monitor.check(names,q+(candidate-q)*k/count)
                except RuntimeError as e:
                    reason=str(e);core.qcommand=q[idx].copy();core.previous_velocity=np.zeros(7);core.ee_reference.reset(measured_controlled_tool(scene)[:3,3]);command=SimpleNamespace(right_arm=q[idx],torso=None,vx=0.,wz=0.)
                sdk.send(command);actual=measured_controlled_tool(scene);error=float(np.linalg.norm(actual[:3,3]-T[:3,3]));status={'wall_time_unix':time.time(),'state':'holding' if reason else 'tracking','reason':reason,'target_world_m':T[:3,3].tolist(),'tcp_world_m':actual[:3,3].tolist(),'position_error_m':error,'target_age_s':time.time()-target_stamp,'cycle_dt_s':tick-last,'fixed_base':True,'fingers_closed':False,'controller_phase':command.status.get('phase') if hasattr(command,'status') else 'EXTERNAL_HOLD','actual_right_arm_rad':q[idx].tolist(),'command_right_arm_rad':np.asarray(command.right_arm).tolist(),'profile':'measured_joint_feedback_no_command_accumulation'};last=tick
                path=RUNTIME_DIR/'realtime_workcell_status.json';path.with_suffix('.tmp').write_text(json.dumps(status));path.with_suffix('.tmp').replace(path);log.write(json.dumps(status)+'\n');cycle+=1;time.sleep(max(0,.05-(time.monotonic()-tick)))
        finally:
            if sdk:sdk.close()
            if monitor:monitor.close()
            log.close()
            (RUNTIME_DIR/'realtime_workcell_status.json').write_text(json.dumps({'wall_time_unix':time.time(),'state':'stopped'}))
            (RUNTIME_DIR/'realtime_workcell_stopped.json').write_text(json.dumps({'wall_time_unix':time.time(),'stopped':True}))

if __name__=='__main__':main()
