"""Execute only a checked local-simulator cubic reference with exclusive SDK ownership."""
import argparse,hashlib,json,select,subprocess,time
from pathlib import Path
from types import SimpleNamespace
import numpy as np
from tools.context import PROJECT_ROOT,RUNTIME_DIR,SIMULATOR_CONTAINER
from tools.scene import snapshot
from tools.gripper import state as hand_state
from rby1_mobile_manipulation.runtime import command_lock
from rby1_mobile_manipulation.adapters.sdk import LocalSdk

class CollisionMonitor:
    def __init__(self,source):
        self.log=(RUNTIME_DIR/'joint_trajectory_collision_monitor.log').open('w')
        self.process=subprocess.Popen([str(RUNTIME_DIR/'moveit_model_audit_build/collision_monitor'),str(RUNTIME_DIR/'moveit_model/robot.urdf'),str(RUNTIME_DIR/'moveit_model/robot.srdf'),str(source)],stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=self.log,text=True,bufsize=1)
        if not self.read(10).get('ready'):raise RuntimeError('Collision monitor not ready')
    def read(self,timeout=2):
        deadline=time.monotonic()+timeout
        while time.monotonic()<deadline:
            if not select.select([self.process.stdout],[],[],max(0,deadline-time.monotonic()))[0]:break
            line=self.process.stdout.readline()
            if not line:raise RuntimeError('Collision monitor exited')
            if line.startswith('{'):return json.loads(line)
        raise RuntimeError('Collision monitor timeout')
    def check(self,names,q):
        self.process.stdin.write(json.dumps({'joint_positions':dict(zip(names,map(float,q)))})+'\n');self.process.stdin.flush();result=self.read()
        if result.get('error') or result.get('collision') or not result.get('bounds_ok'):raise RuntimeError('Collision/bounds check failed: '+str(result))
    def close(self):
        self.process.stdin.close()
        try:self.process.wait(timeout=3)
        except subprocess.TimeoutExpired:self.process.terminate();self.process.wait(timeout=3)
        self.log.close()

def validate_live_scene(plan):
    tracked=plan.get('input_snapshot',{}).get('tracked_pregrasp_pose_world')
    if tracked is not None:
        marker=json.loads(subprocess.check_output(['docker','exec',SIMULATOR_CONTAINER,'cat','/tmp/rby1_workcell_grasp_state.json'],text=True,timeout=2))
        if time.time()-marker['wall_time_unix']>2:raise RuntimeError('Tracked pre-grasp telemetry stale')
        a=np.array(tracked);b=np.array(marker['pregrasp_pose_world']);angle=np.arccos(np.clip((np.trace(a[:3,:3].T@b[:3,:3])-1)/2,-1,1))
        if np.linalg.norm(a[:3,3]-b[:3,3])>.003 or angle>np.deg2rad(2):raise RuntimeError('Tracked target changed; stop and replan required')
    if 'isaac_scene' not in plan:return
    live=json.loads((RUNTIME_DIR/'moveit_model/isaac_scene.json').read_text())
    if max(time.time()-live[k] for k in ('wall_time_unix','isaac_wall_time_unix'))>2:raise RuntimeError('Isaac obstacle geometry is stale')
    expected={o['id']:o for o in plan['isaac_scene']['obstacles']};current={o['id']:o for o in live['obstacles']}
    if expected.keys()!=current.keys():raise RuntimeError('Obstacle set changed; replan required')
    for name,o in expected.items():
        now=current[name];a=np.array(o['pose_base']);b=np.array(now['pose_base'])
        angle=np.arccos(np.clip((np.trace(a[:3,:3].T@b[:3,:3])-1)/2,-1,1))
        if not now['collision_enabled'] or np.linalg.norm(a[:3,3]-b[:3,3])>.001 or angle>.005 or np.max(np.abs(np.array(o['size_m'])-now['size_m']))>1e-5:raise RuntimeError('Obstacle geometry changed; stop and replan required')

def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--tracking-paced',action='store_true',help='Advance reference only while measured joints track within 0.03 rad');parser.add_argument('--trajectory',type=Path,default=PROJECT_ROOT/'verification/timed_trajectory_20261021.json');args=parser.parse_args();data=json.loads(args.trajectory.read_text());source=PROJECT_ROOT/data['source_plan_path']
    if not data['passed'] or not data['collision_free'] or not data['joint_bounds_ok']:raise RuntimeError('Trajectory has not passed validation')
    if hashlib.sha256(source.read_bytes()).hexdigest()!=data['source_plan_sha256']:raise RuntimeError('Source plan hash mismatch')
    if hashlib.sha256((RUNTIME_DIR/'moveit_model/robot.urdf').read_bytes()).hexdigest()!=data['model_urdf_sha256']:raise RuntimeError('Robot model hash mismatch')
    if any(h['command']!='open' for h in hand_state()['hands']):raise RuntimeError('Fixed-open collision model requires open hands')
    plan=json.loads(source.read_text());points=data['points'];times=np.array([p['time_from_start_s'] for p in points]);positions=np.array([p['positions'] for p in points]);velocities=np.array([p['velocities'] for p in points]);duration=float(times[-1]);report={'passed':False,'trajectory':str(args.trajectory),'samples':[],'source_plan':str(source),'scope':'Local simulator SDK execution; imported Isaac box geometry and sampled measured-path checks; no contact validation','planned_duration_s':duration};sdk=None;monitor=None;stop=RUNTIME_DIR/'stop_joint_trajectory';stop.unlink(missing_ok=True)
    def reference(t):
        if t>=duration:return positions[-1].copy()
        i=max(0,int(np.searchsorted(times,t,side='right'))-1);dt=times[i+1]-times[i];u=np.clip((t-times[i])/dt,0,1)
        return (2*u**3-3*u**2+1)*positions[i]+(u**3-2*u**2+u)*dt*velocities[i]+(-2*u**3+3*u**2)*positions[i+1]+(u**3-u**2)*dt*velocities[i+1]
    with command_lock():
        try:
            sdk=LocalSdk(data['limits']);initial=np.array(sdk.initial.position);idx=sdk.model.right_arm_idx;names=list(sdk.model.robot_joint_names);expected=np.array([plan['input_snapshot']['joint_positions'][n] for n in names]);start_error=float(np.max(np.abs(initial[idx]-positions[0])));body_error=float(np.max(np.abs(initial-expected)));report.update(start_joint_error_rad=start_error,start_full_joint_error_rad=body_error)
            if start_error>.005 or body_error>.005:raise RuntimeError('Start state mismatch; replan from measured state')
            validate_live_scene(plan);base0=np.array(snapshot()['world_transforms']['base']);monitor=CollisionMonitor(source);monitor.check(names,initial);sdk.start();started=time.monotonic();previous=initial.copy();stable=0;cycle=0;progress=0.;last_tick=started
            deadline=duration*4+10 if args.tracking_paced else duration+5
            report['tracking_paced']=args.tracking_paced
            while time.monotonic()-started<deadline:
                tick=time.monotonic();elapsed=tick-started
                if stop.exists():raise RuntimeError('Stop requested')
                state=sdk.state();measured=np.array(state.position)
                if args.tracking_paced:
                    lag=float(np.max(np.abs(measured[idx]-reference(progress))))
                    pace=float(np.clip((.03-lag)/.02,0.,1.))
                    progress=min(duration,progress+min(.1,max(0,tick-last_tick))*pace)
                else:progress=elapsed
                last_tick=tick;target=reference(progress);error=float(np.max(np.abs(measured[idx]-target)))
                if error>.08:raise RuntimeError(f'Joint tracking error {error:.4f} rad exceeds 0.08')
                fixed=[i for i in range(len(initial)) if i not in idx and i not in sdk.model.mobility_idx] if hasattr(sdk.model,'mobility_idx') else [i for i in range(2,len(initial)) if i not in idx]
                if np.max(np.abs(measured[fixed]-initial[fixed]))>.01:raise RuntimeError('Fixed body joint drift exceeds 0.01rad')
                steps=max(1,int(np.ceil(np.max(np.abs(measured-previous))/.005)))
                for k in range(1,steps+1):monitor.check(names,previous+(measured-previous)*k/steps)
                candidate=measured.copy();candidate[idx]=target;monitor.check(names,candidate)
                if cycle%5==0:
                    validate_live_scene(plan)
                    scene=snapshot();base=np.array(scene['world_transforms']['base'])
                    if time.time()-scene['wall_time_unix']>1 or np.linalg.norm(base[:2,3]-base0[:2,3])>.01:raise RuntimeError('Base drift or stale telemetry')
                sdk.send(SimpleNamespace(right_arm=target,torso=None,vx=0.,wz=0.));report['samples'].append({'elapsed_s':elapsed,'reference_time_s':progress,'measured_joint_positions_rad':measured.tolist(),'reference_right_arm_rad':target.tolist(),'maximum_tracking_error_rad':error});previous=measured;cycle+=1
                final_error=float(np.max(np.abs(measured[idx]-positions[-1])));stable=stable+1 if progress>=duration and final_error<.005 else 0
                if stable>=5:report.update(passed=True,execution_duration_s=elapsed,final_joint_error_rad=final_error);break
                time.sleep(max(0,.05-(time.monotonic()-tick)))
            else:raise RuntimeError('Final settling deadline exceeded')
        except Exception as exc:
            report['error']=str(exc);print('FAILED',exc,flush=True)
        finally:
            if sdk is not None:
                try:sdk.close();report['sdk_stopped']=True
                except Exception as exc:report.update(passed=False,sdk_stop_error=str(exc))
            if monitor is not None:monitor.close()
            report['maximum_tracking_error_rad']=max([s['maximum_tracking_error_rad'] for s in report['samples']] or [0.]);report['measured_path_collision_free']=bool(report['samples'] and 'Collision' not in report.get('error',''));(RUNTIME_DIR/'joint_trajectory_execution.json').write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps({k:v for k,v in report.items() if k!='samples'},indent=2),flush=True)
    if not report['passed']:raise SystemExit(1)

if __name__=='__main__':main()
