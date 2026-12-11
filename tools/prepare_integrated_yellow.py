"""Freeze current RGB-D target and prepare the existing blended controller's stance."""
import argparse,json
import numpy as np
from scipy.spatial.transform import Rotation
from tools.context import PROJECT_ROOT,RUNTIME_DIR
from tools.physical_pick_place import Manipulator
from tools.freeze_topdown_candidate import build
from tools.apply_yaw_z_place import body

def require_common_ready(sdk, position):
    from tools.context import CONFIG_DIR
    ready = json.loads((CONFIG_DIR/'default_pose.json').read_text())
    for group in ('torso', 'right_arm', 'left_arm'):
        indices = list(getattr(sdk.model, group+'_idx'))
        error = np.max(abs(np.rad2deg(np.asarray(position)[indices])-ready[group+'_deg']))
        if not np.isfinite(error) or error > .2:
            raise RuntimeError('SDK is outside the verified common ready pose')


def prepare_remote(detection, candidate, out, speed_profile, *, require_ready=False, sdk=None,
                   manipulation_preflight=None, work_yaw_rad=np.pi/2):
    from tools.pose_goal import measured_controlled_tool
    from tools.run_frozen_blend import plan_approach_route
    from tools.scene import snapshot
    from tools.task_speed_profile import apply_manipulation_policy
    from tools.yellow_can_trial import make_plan
    from rby1_mobile_manipulation.runtime import atomic_json

    m = Manipulator(out, start_stream=False, sdk=sdk)
    try:
        manager = m.sdk.robot.get_control_manager_state()
        if manager.control_state != m.sdk.rby.ControlManagerState.ControlState.Idle:
            raise RuntimeError('SDK already has an active control owner')
        if require_ready:
            require_common_ready(m.sdk, m.q)
        scene = snapshot()
        start_base = np.array(scene['world_transforms']['base'])
        if start_base[2, 2] < .995 or abs(start_base[2, 3]) > .02:
            raise RuntimeError('Initial base is outside the existing upright guard')
        reference = measured_controlled_tool(scene)[:3, :3]
        rotation = np.array(candidate['grasp_pose_world'])[:3, :3]
        flip = np.diag([-1., -1., 1.])
        if np.linalg.norm(rotation - reference) > np.linalg.norm(rotation @ flip - reference):
            for key in ('grasp_pose_world', 'pregrasp_pose_world'):
                pose = np.array(candidate[key])
                pose[:3, :3] = pose[:3, :3] @ flip
                candidate[key] = pose.tolist()

        target = np.array(candidate['pregrasp_pose_world'])
        base = np.eye(4)
        base[:3, :3] = Rotation.from_euler('z', work_yaw_rad).as_matrix()
        base[:2, 3] = target[:2, 3] - base[:2, :2] @ [.59, 0.]
        m.B = base
        m.torso_posture_limits_deg = [2, 22.5, 45, 22.5, 2, 40]
        m.speed_profile = speed_profile
        apply_manipulation_policy(m)
        q = m.solve(target, m.q)
        torso = body(m, q)
        selected = dict(anchor_forward_m=.59, anchor_lateral_m=0., base_world=base.tolist(),
                        torso_joint_rad=q[m.ti].tolist(), right_arm_rad=q[m.ai].tolist(),
                        torso_height_m=float(torso[2, 3]),
                        torso_yaw_deg=float(np.degrees(np.arctan2(torso[1, 0], torso[0, 0]))))
        route = plan_approach_route(start_base, target, base)
        atomic_json(out/'preflight_route.json', route)

        m.q = q
        m.ds.set_q(q)
        m.d.compute_forward_kinematics(m.ds)
        predicted = base @ np.asarray(m.d.compute_transformation(m.ds, 0, 1)) @ m.tool
        if manipulation_preflight is None:
            _, report = make_plan(m, detection, frozen=candidate, planned_pregrasp=predicted)
        else:
            report = manipulation_preflight(m, candidate, predicted)
        atomic_json(out/'preflight_manipulation.json', report)
        plan = out/'blending_plan.json'
        atomic_json(plan, dict(candidate_id=candidate['id'], target_world=target.tolist(),
                               selected=selected))
        atomic_json(out/'frozen_candidate.json', candidate)
        return plan
    finally:
        m.close()


def main():
 p=argparse.ArgumentParser();p.add_argument('--detection',required=True);p.add_argument('--natural-torso',action='store_true');a=p.parse_args();folder=PROJECT_ROOT/a.detection;rows=[json.loads(x) for x in (folder/'history.jsonl').read_text().splitlines()];f=build(rows);old=json.loads((PROJECT_ROOT/'verification/orange_grasp_20261023/previous_can_candidate.json').read_text());R=np.array(f['grasp_pose_world'])[:3,:3];priorR=np.array(old['grasp_pose_world'])[:3,:3]
 if np.linalg.norm(R-priorR)>np.linalg.norm(R@np.diag([-1,-1,1])-priorR):
  for k in ('grasp_pose_world','pregrasp_pose_world'):
   T=np.array(f[k]);T[:3,:3]=T[:3,:3]@np.diag([-1,-1,1]);f[k]=T.tolist()
 out=PROJECT_ROOT/'verification/integrated_yellow_20261027';out.mkdir(exist_ok=True);m=Manipulator(out,start_stream=False)
 try:
  T=np.array(f['pregrasp_pose_world']);B=np.eye(4);B[:3,:3]=Rotation.from_euler('z',np.pi/2).as_matrix();B[:2,3]=T[:2,3]-B[:2,:2]@np.array([.59,0.]);m.B=B;seed=m.q.copy();oldplan=json.loads((PROJECT_ROOT/'verification/frozen_blend_20261023/facing_plan.json').read_text())['selected'];seed[m.ti]=oldplan['torso_joint_rad'];seed[m.ai]=oldplan['right_arm_rad'];
  if a.natural_torso:
   from tools.remote_can_sequence import ready_goal
   m.torso_posture_limits_deg=[2,22.5,45,22.5,2,40];seed=ready_goal(m)
  q=m.solve(T,seed);torso=body(m,q);selected=dict(anchor_forward_m=.59,anchor_lateral_m=0.,base_world=B.tolist(),torso_joint_rad=q[m.ti].tolist(),right_arm_rad=q[m.ai].tolist(),torso_height_m=float(torso[2,3]),torso_yaw_deg=float(np.degrees(np.arctan2(torso[1,0],torso[0,0]))));data=dict(candidate_id=f['id'],target_world=T.tolist(),selected=selected,policy='Ready torso XY fixed; level roll/pitch, yaw and height allocated with arm IK');(PROJECT_ROOT/'verification/frozen_blend_20261023/integrated_yellow_plan.json').write_text(json.dumps(data,indent=2)+'\n');path=RUNTIME_DIR/'perception/frozen_topdown/current.json';(out/'previous_frozen.json').write_text(path.read_text());path.write_text(json.dumps(f,indent=2)+'\n');(out/'candidate.json').write_text(json.dumps(f,indent=2)+'\n');print(json.dumps(selected,indent=2))
 finally:m.close()
if __name__=='__main__':main()
