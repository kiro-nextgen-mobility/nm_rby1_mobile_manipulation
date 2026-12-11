"""Move-stop-replan can following, local simulator only. No final grasp or finger close."""
import hashlib,json,subprocess,time
from pathlib import Path
import numpy as np
import rby1_sdk as rby
from tools.context import PROJECT_ROOT,RUNTIME_DIR,SIMULATOR_CONTAINER

FOLDER=RUNTIME_DIR/'workcell_follow'
STOP=RUNTIME_DIR/'stop_workcell_follow'

def status(state,**kw):
    data={'wall_time_unix':time.time(),'state':state,**kw};p=FOLDER/'status.json';p.with_suffix('.tmp').write_text(json.dumps(data,indent=2));p.with_suffix('.tmp').replace(p);print(json.dumps(data),flush=True)

def marker():
    d=json.loads(subprocess.check_output(['docker','exec',SIMULATOR_CONTAINER,'cat','/tmp/rby1_workcell_grasp_state.json'],text=True,timeout=3))
    if time.time()-d['wall_time_unix']>2:raise RuntimeError('Target data stale')
    return d

def difference(a,b):
    return float(np.linalg.norm(a[:3,3]-b[:3,3])),float(np.arccos(np.clip((np.trace(a[:3,:3].T@b[:3,:3])-1)/2,-1,1)))

def run(binary,*args):
    with (FOLDER/(binary+'.log')).open('w') as log:
        p=subprocess.Popen([str(RUNTIME_DIR/'moveit_model_audit_build'/binary),*map(str,args)],stdout=log,stderr=subprocess.STDOUT)
        while p.poll() is None:
            if STOP.exists():p.terminate();p.wait(timeout=3);raise RuntimeError('Stop requested')
            time.sleep(.1)
        if p.returncode:raise RuntimeError(binary+' did not pass; see '+str(FOLDER/(binary+'.log')))

def move_to(d,sequence):
    folder=FOLDER/f'run_{time.time_ns()}';folder.mkdir();scene=json.loads((RUNTIME_DIR/'moveit_model/isaac_scene.json').read_text())
    if time.time()-scene['wall_time_unix']>2:raise RuntimeError('Scene data stale')
    robot=rby.create_robot('127.0.0.1:50051','a')
    if not robot.connect():raise RuntimeError('Local simulator unavailable')
    q=np.array(robot.get_state().position);goal=np.linalg.inv(np.array(scene['base_world']))@np.array(d['pregrasp_pose_world'])
    data={'joint_positions':dict(zip(robot.model().robot_joint_names,q.tolist())),'isaac_scene':scene,'collision_margin_m':.02,'tracked_pregrasp_pose_world':d['pregrasp_pose_world'],'candidates':[{'pregrasp_pose_base':goal.tolist()}]};source=folder/'input.json';source.write_text(json.dumps(data));model=RUNTIME_DIR/'moveit_model';args=[model/'robot.urdf',model/'robot.srdf'];status('checking',sequence=sequence)
    run('grasp_candidate_audit',*args,source,folder/'ik.json');ik=json.loads((folder/'ik.json').read_text());data.update(goal_tcp_base=goal.tolist(),goal_right_arm_rad=ik['selected']['joint_positions_rad']);source.write_text(json.dumps(data));run('plan_audit',*args,source,folder/'plan.json');run('time_audit',*args,folder/'plan.json',RUNTIME_DIR/'moveit_model/pregrasp_motion_limits.json',folder/'timed.json')
    timed=json.loads((folder/'timed.json').read_text());timed.update(source_plan_path=str((folder/'plan.json').relative_to(PROJECT_ROOT)),source_plan_sha256=hashlib.sha256((folder/'plan.json').read_bytes()).hexdigest(),model_urdf_sha256=hashlib.sha256(args[0].read_bytes()).hexdigest());(folder/'timed.json').write_text(json.dumps(timed))
    if STOP.exists():return
    status('executing',sequence=sequence)
    with (folder/'execution.log').open('w') as log:
        p=subprocess.Popen([str(PROJECT_ROOT/'.venv_ros/bin/python'),'-m','tools.execute_planned_trajectory','--tracking-paced','--trajectory',str(folder/'timed.json')],stdout=log,stderr=subprocess.STDOUT)
        while p.poll() is None:
            if STOP.exists():(RUNTIME_DIR/'stop_joint_trajectory').touch()
            time.sleep(.1)
    execution=json.loads((RUNTIME_DIR/'joint_trajectory_execution.json').read_text());(folder/'execution.json').write_text(json.dumps(execution,indent=2))
    if p.returncode:raise RuntimeError(execution.get('error','Execution stopped'))
    status('reached',sequence=sequence)

def main():
    FOLDER.mkdir(exist_ok=True);STOP.unlink(missing_ok=True)
    from tools.scene import snapshot
    from tools.pose_goal import measured_controlled_tool
    last=measured_controlled_tool(snapshot());stable=np.array(marker()['pregrasp_pose_world']);since=time.monotonic();sequence=0;pending=False;status('waiting_for_stable_target')
    try:
        while not STOP.exists():
            try:
                d=marker();now=np.array(d['pregrasp_pose_world']);p,a=difference(now,stable)
                if p>.002 or a>np.deg2rad(1):stable=now;since=time.monotonic()
                moved,rotated=difference(now,last)
                if (pending or moved>.015 or rotated>np.deg2rad(5)) and time.monotonic()-since>1.0:
                    last=now.copy();sequence+=1;pending=False
                    try:move_to(d,sequence)
                    except Exception as e:
                        pending=any(term in str(e) for term in ('target changed','geometry changed','Obstacle set changed','telemetry stale','data stale'))
                        status('waiting_for_stable_target' if pending else 'holding',sequence=sequence,error=str(e))
                    stable=now;since=time.monotonic()
                time.sleep(.2)
            except Exception as e:status('holding',error=str(e));time.sleep(1)
    finally:status('stopped')

if __name__=='__main__':main()
