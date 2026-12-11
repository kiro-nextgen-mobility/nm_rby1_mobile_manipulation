"""Explicit scene preparation before a fresh fixed-base sink trial; not part of grasp execution."""
import argparse,json,time,uuid
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from tools.context import PROJECT_ROOT
from tools.weekend_manipulation import FruitManipulator,StationGuard
from tools.scene import snapshot
from tools.gripper import state
from rby1_mobile_manipulation.runtime import atomic_json,command_lock

def initialize(out):
    out=Path(out);out.mkdir(parents=True,exist_ok=True)
    cfg=json.loads((PROJECT_ROOT/'vendor/rby1-sim-isaac/assets/research_environment/pantry/weekend_session.json').read_text())
    if cfg.get('mission')!='fruit' or not cfg.get('enabled'):raise ValueError('Fruit initial setup must be selected before simulator launch')
    with command_lock():
        m=FruitManipulator(out,start_stream=False)
        try:
            # The SDK listener/manager can be ready before the long startup
            # elbow trajectory has finished. Wait on actual joint feedback.
            deadline=time.monotonic()+90;settled=None
            while True:
                feedback=m.sdk.state();q=np.array(feedback.position);dq=np.array(feedback.velocity);ready=True
                for group,ix in [('torso',m.ti),('right_arm',m.ai),('left_arm',list(m.sdk.model.left_arm_idx))]:
                    target=np.deg2rad(cfg['initial_ready_pose'][group+'_deg'])
                    ready=ready and np.max(abs(q[ix]-target))<np.deg2rad(1) and np.max(abs(dq[ix]))<.04
                settled=(time.monotonic() if settled is None else settled) if ready else None
                if settled is not None and time.monotonic()-settled>.3:m.q=q;break
                if time.monotonic()>deadline:raise RuntimeError('Ready joint feedback did not settle before episode setup')
                time.sleep(.1)
            g=state()
            if g.get('full_body_furniture_contacts'):raise RuntimeError('Initial ready robot already contacts furniture')
            desired=np.eye(4);desired[:3,3]=cfg['fixed_work_start']['position_m']
            quat=cfg['fixed_work_start']['orientation_wxyz'];desired[:3,:3]=Rotation.from_quat([*quat[1:],quat[0]]).as_matrix()
            m.B=desired;guard=StationGuard(m);clearance=guard.check(desired,m.q)
            token='sink-'+uuid.uuid4().hex
            atomic_json(Path('/dev/shm/rby1_episode_setup_request.json'),dict(id=token,action='initialize_fixed_fruit_episode'))
            deadline=time.monotonic()+8
            while time.monotonic()<deadline:
                p=Path('/dev/shm/rby1_episode_setup_ack.json')
                if p.exists():
                    ack=json.loads(p.read_text())
                    if ack.get('id')==token:
                        if not ack.get('ok'):raise RuntimeError('Episode initialization rejected: '+ack.get('error','unknown'))
                        break
                time.sleep(.05)
            else:raise RuntimeError('Episode initialization acknowledgement timeout')
            t0=snapshot()['simulation_time_s'];wall=time.monotonic()
            while snapshot()['simulation_time_s']-t0<2:
                if time.monotonic()-wall>15:raise RuntimeError('Episode settlement timeout')
                time.sleep(.1)
            B=np.array(snapshot()['world_transforms']['base']);error=float(np.linalg.norm(B[:2,3]-desired[:2,3]))
            g=state()
            if error>.003 or g.get('full_body_furniture_contacts') or g.get('full_body_furniture_contact_event_count',0)>0:raise RuntimeError('Scene setup failed: drift %.4fm, contacts %s'%(error,g.get('full_body_furniture_recent_events')))
            result=dict(passed=True,purpose='scene preparation before task',base_world=B.tolist(),setup=ack,clearance=clearance,base_error_m=error,object_poses_changed=False)
            atomic_json(out/'initialization.json',result);return result
        finally:m.close()

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',type=Path,required=True);a=p.parse_args();print(json.dumps(initialize(a.output),indent=2))
