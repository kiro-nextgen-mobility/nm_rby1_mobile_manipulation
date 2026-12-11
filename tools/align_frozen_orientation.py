"""Read-only SDK posture comparison; explicitly revise frozen yaw without moving robot."""
import json,time,subprocess,hashlib
from pathlib import Path
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation
import rby1_sdk as rby
ROOT=Path(__file__).resolve().parents[1]

def main():
    file=ROOT/'runtime/perception/frozen_topdown/current.json';candidate=json.loads(file.read_text());baseline=ROOT/'verification/frozen_topdown_20261023/before_posture_alignment.json'
    if baseline.exists():
        saved=json.loads(baseline.read_text())
        if candidate['id']==saved['id'] or candidate.get('previous_candidate_id')==saved['id']:candidate=saved
    snapshot=json.loads(subprocess.check_output(['docker','exec','rby1-research-isaac61','cat','/tmp/rby1_frame_snapshot.json'],text=True))
    if time.time()-snapshot['wall_time_unix']>5:raise RuntimeError('Stale robot pose')
    robot=rby.create_robot('127.0.0.1:50051','a');assert robot.connect();model=robot.model();dyn=robot.get_dynamics();names=list(model.robot_joint_names);joint=dict(zip(snapshot['joint_names'],snapshot['joint_positions_rad']));q0=np.array([joint[n] for n in names]);arm=list(model.right_arm_idx);state=dyn.make_state(['base','ee_right'],names)
    tool=np.array(json.loads((ROOT/'ros2_ws/src/rby1_mobile_manipulation/config/tool_frame.json').read_text())['ee_to_tcp']);B=np.array(snapshot['world_transforms']['base'])
    def fk(x):
        q=q0.copy();q[arm]=x;state.set_q(q);dyn.compute_forward_kinematics(state);return np.asarray(dyn.compute_transformation(state,0,1))@tool
    current=fk(q0[arm]);world=B@current;lo=np.asarray(dyn.get_limit_q_lower(state)).reshape(-1)[arm]+.03;hi=np.asarray(dyn.get_limit_q_upper(state)).reshape(-1)[arm]-.03
    old=np.array(candidate['pregrasp_pose_world']);trials=[]
    for yaw in (0,180):
        rotation=old[:3,:3]@(np.diag([-1.,-1.,1.]) if yaw else np.eye(3));target_rotation=B[:3,:3].T@rotation
        def error(x,regularize=True):
            t=fk(x);e=np.r_[4*(t[:3,3]-current[:3,3]),Rotation.from_matrix(target_rotation@t[:3,:3].T).as_rotvec()]
            return np.r_[e,.01*(x-q0[arm])] if regularize else e
        seeds=[q0[arm].copy()]
        for shift in (-np.pi,np.pi):
            s=q0[arm].copy();s[-1]+=shift;seeds.append(np.clip(s,lo+1e-6,hi-1e-6))
        solutions=[]
        for seed in seeds:
            result=least_squares(error,np.clip(seed,lo+1e-6,hi-1e-6),bounds=(lo,hi),max_nfev=250)
            result=least_squares(lambda x:error(x,False),result.x,bounds=(lo,hi),max_nfev=250)
            t=fk(result.x);delta=result.x-q0[arm];p=float(np.linalg.norm(t[:3,3]-current[:3,3]));angle=float(np.linalg.norm(Rotation.from_matrix(target_rotation@t[:3,:3].T).as_rotvec()));cost=float(np.linalg.norm(delta)+.5*np.linalg.norm(delta[-3:]));solutions.append({'position_error_m':p,'orientation_error_deg':np.degrees(angle),'feasible':p<.005 and angle<np.deg2rad(2),'joint_change_l2_deg':float(np.degrees(np.linalg.norm(delta))),'wrist_change_l2_deg':float(np.degrees(np.linalg.norm(delta[-3:]))),'joint_delta_deg':np.degrees(delta).tolist(),'solution_rad':result.x.tolist(),'cost':cost})
        best=min(solutions,key=lambda x:(not x['feasible'],x['cost'] if x['feasible'] else x['position_error_m']+np.deg2rad(x['orientation_error_deg'])))
        best.update(yaw_flip_deg=yaw,rotation_world=rotation.tolist(),current_orientation_distance_deg=float(np.degrees(np.linalg.norm(Rotation.from_matrix(rotation@world[:3,:3].T).as_rotvec()))));trials.append(best)
    feasible=[t for t in trials if t['feasible']]
    selected=min(feasible,key=lambda t:t['cost']) if feasible else min(trials,key=lambda t:t['current_orientation_distance_deg'])
    report={'wall_time_unix':time.time(),'current_tool_world':world.tolist(),'target_distance_from_current_tcp_m':float(np.linalg.norm(old[:3,3]-world[:3,3])),'trials':trials,'selected_yaw_flip_deg':selected['yaw_flip_deg'],'selection_basis':'feasible local IK with minimum weighted joint change' if feasible else 'nearest current TCP orientation; both fixed-position IK comparisons failed thresholds','comparison_position':'Current measured TCP position, fixed base and torso','actual_pregrasp_position_ik_checked':False,'robot_command_enabled':False}
    out=ROOT/'verification/frozen_topdown_20261023';(out/'orientation_comparison.json').write_text(json.dumps(report,indent=2))
    if selected['yaw_flip_deg']:
        (out/'before_posture_alignment.json').write_text(json.dumps(candidate,indent=2));new=json.loads(json.dumps(candidate))
        for key in ('grasp_pose_world','pregrasp_pose_world'):
            t=np.array(new[key]);t[:3,:3]=selected['rotation_world'];new[key]=t.tolist()
        new['previous_candidate_id']=candidate['id'];new['orientation_selection']='Explicit user-authorized posture alignment: compare 0/180 yaw using read-only fixed-position IK';new['aligned_at_wall_time']=time.time();new['id']=hashlib.sha256(json.dumps(new,sort_keys=True).encode()).hexdigest()[:16]
        tmp=file.with_suffix('.tmp');tmp.write_text(json.dumps(new,indent=2));tmp.replace(file)
        subprocess.run(['docker','exec','-i','rby1-research-isaac61','tee','/tmp/rby1_frozen_topdown_candidate.json'],input=json.dumps(new),text=True,stdout=subprocess.DEVNULL,check=True)
    print(json.dumps(report,indent=2))
if __name__=='__main__':main()
