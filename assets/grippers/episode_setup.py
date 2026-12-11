"""Explicit one-time scene initialization before a fixed-base episode, never an IK fallback."""
import json,os,time
from pathlib import Path
import numpy as np

def consume(robot):
    request=Path('/dev/shm/rby1_episode_setup_request.json');data=json.loads(request.read_text())
    ack=dict(id=data.get('id'),ok=False,wall_time_unix=time.time(),purpose='episode_initialization_only')
    try:
        cfg=json.loads((Path(__file__).parent.parent/'research_environment/pantry/weekend_session.json').read_text())
        if not cfg.get('enabled') or cfg.get('mission')!='fruit' or data.get('action')!='initialize_fixed_fruit_episode':raise ValueError('No explicit fruit setup selected')
        marker=Path('/dev/shm/rby1_episode_setup_done.json')
        instance=str(os.getpid())+':'+Path('/proc/self/stat').read_text().split()[21]
        # The PID identifies this simulator instance; no second placement in a run.
        if marker.exists() and json.loads(marker.read_text()).get('simulator_instance')==instance:raise ValueError('Episode already initialized; runtime realignment is forbidden')
        q=np.array(robot.get_joint_positions());dq=np.array(robot.get_joint_velocities())
        for group,values in cfg['initial_ready_pose'].items():
            name=group[:-4];ix=[robot.dof_names.index(name+'_'+str(i)) for i in range(len(values))]
            if np.max(abs(q[ix]-np.deg2rad(values)))>np.deg2rad(2) or np.max(abs(dq[ix]))>.05:raise ValueError('Ready body must be settled before initial placement')
        from isaacsim.core.utils.rotations import quat_to_rot_matrix,rot_matrix_to_quat
        p,r=robot.base.get_world_pose();base=np.eye(4);base[:3,:3]=quat_to_rot_matrix(r);base[:3,3]=p
        p,r=robot.get_world_pose();root=np.eye(4);root[:3,:3]=quat_to_rot_matrix(r);root[:3,3]=p
        desired=np.eye(4);desired[:3,3]=cfg['fixed_work_start']['position_m'];desired[:3,:3]=quat_to_rot_matrix(np.array(cfg['fixed_work_start']['orientation_wxyz']))
        goal=desired@np.linalg.inv(base)@root
        robot.set_world_pose(position=goal[:3,3],orientation=rot_matrix_to_quat(goal[:3,:3]))
        robot.set_linear_velocity(np.zeros(3));robot.set_angular_velocity(np.zeros(3))
        ack.update(ok=True,base_before=base.tolist(),desired_base=desired.tolist(),simulator_instance=instance,object_poses_changed=False)
        marker.write_text(json.dumps(ack))
    except Exception as exc:ack['error']=str(exc)
    ack['wall_time_unix']=time.time();tmp=Path('/dev/shm/rby1_episode_setup_ack.tmp');tmp.write_text(json.dumps(ack));os.replace(tmp,'/dev/shm/rby1_episode_setup_ack.json')
