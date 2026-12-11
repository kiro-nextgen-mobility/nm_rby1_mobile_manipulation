"""Read-only terminal IK and timing design for one frozen top-down pregrasp."""
import json,sys,time
from pathlib import Path
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
from tools.context import CONFIG_DIR
from tools.scene import snapshot
from tools.visual_mobile_workspace import config
from rby1_mobile_manipulation.adapters.sdk import LocalSdk

def main():
    cfg,pose,ref=config();sdk=LocalSdk(cfg);dyn=sdk.dynamics;model=sdk.model;q0=np.asarray(sdk.initial.position).copy();ai=list(model.right_arm_idx);ti=list(model.torso_idx);names=list(model.robot_joint_names);ds=dyn.make_state(['base','ee_right','link_torso_5'],names);ds.set_q(q0);dyn.compute_forward_kinematics(ds);lower=np.asarray(dyn.get_limit_q_lower(ds)).reshape(-1);upper=np.asarray(dyn.get_limit_q_upper(ds)).reshape(-1);tool=np.array(cfg['tool_frame']['ee_to_tcp']);target=np.array(json.loads((ROOT/'runtime/perception/frozen_topdown/current.json').read_text())['pregrasp_pose_world']);B0=np.array(snapshot()['world_transforms']['base']);R=np.array([[0,-1,0],[1,0,0],[0,0,1]]);rows=[]
    torso0=np.array(dyn.compute_transformation(ds,0,2));body_candidates=[]
    for yaw_deg in (0,15,25,35):
      for height in (1.20,1.25,1.286):
        yaw=np.deg2rad(yaw_deg);rz=Rotation.from_euler('z',yaw).as_matrix();body_goal=torso0.copy();body_goal[2,3]=height;body_goal[:3,:3]=rz@torso0[:3,:3]
        def body_error(x):
            q=q0.copy();q[ti]=x;ds.set_q(q);dyn.compute_forward_kinematics(ds);t=np.asarray(dyn.compute_transformation(ds,0,2));return np.r_[5*(t[:3,3]-body_goal[:3,3]),Rotation.from_matrix(body_goal[:3,:3]@t[:3,:3].T).as_rotvec()]
        bs=least_squares(body_error,np.clip(q0[ti],lower[ti]+.031,upper[ti]-.031),bounds=(lower[ti]+.03,upper[ti]-.03),max_nfev=180)
        if np.linalg.norm(body_error(bs.x))<.003:body_candidates.append((yaw_deg,height,bs.x.copy()))
    for yaw_deg,height,torso_q in body_candidates:
      for anchor in (.80,.75,.70,.65,.60):
        B=np.eye(4);B[:3,:3]=R;B[:2,3]=target[:2,3]-R[:2,:2]@np.array([anchor,-.30]);g=np.linalg.inv(B)@target
        def fk(x):
            q=q0.copy();q[ti]=torso_q;q[ai]=x;ds.set_q(q);dyn.compute_forward_kinematics(ds);return np.asarray(dyn.compute_transformation(ds,0,1))@tool
        def err(x):
            t=fk(x);return np.r_[4*(t[:3,3]-g[:3,3]),Rotation.from_matrix(g[:3,:3]@t[:3,:3].T).as_rotvec()]
        solutions=[]
        for seed in [q0[ai],np.array([0,-.5,0,-1.3,0,.9,0])]:
            solved=least_squares(err,np.clip(seed,lower[ai]+.04,upper[ai]-.04),bounds=(lower[ai]+.03,upper[ai]-.03),max_nfev=220);t=fk(solved.x);p=float(np.linalg.norm(t[:3,3]-g[:3,3]));a=float(np.degrees(np.linalg.norm(Rotation.from_matrix(g[:3,:3]@t[:3,:3].T).as_rotvec())));margin=float(np.min(np.minimum(solved.x-lower[ai],upper[ai]-solved.x)));score=float(np.linalg.norm(solved.x-q0[ai])+.3*np.linalg.norm((solved.x-q0[ai])[-3:])+.5*np.linalg.norm(torso_q-q0[ti]));solutions.append(dict(position_error_m=p,orientation_error_deg=a,joint_limit_margin_deg=float(np.degrees(margin)),joint_change_score=score,right_arm_rad=solved.x.tolist(),feasible=p<.002 and a<.8 and margin>.07))
        best=min(solutions,key=lambda x:(not x['feasible'],x['joint_change_score'] if x['feasible'] else x['position_error_m']+x['orientation_error_deg']/100))
        rows.append(dict(anchor_forward_m=anchor,base_world=B.tolist(),base_edge_clearance_m=float(1.225-B[1,3]),torso_yaw_deg=yaw_deg,torso_height_m=height,torso_joint_rad=torso_q.tolist(),**best))
    feasible=[r for r in rows if r['feasible'] and r['base_edge_clearance_m']>.38]
    if not feasible:raise RuntimeError('No terminal IK found: '+json.dumps(rows))
    chosen=min(feasible,key=lambda r:r['joint_change_score']+.15/np.sin(np.radians(r['joint_limit_margin_deg'])))
    out=ROOT/'verification/frozen_blend_20261023';out.mkdir(exist_ok=True);result={'target_world':target.tolist(),'trials':rows,'selected':chosen,'arm_activation_horizontal_range_m':1.45,'arm_full_activation_range_m':1.0,'max_base_speed_m_s':.10,'terminal_base_speed_m_s':.04,'current_base_world':B0.tolist(),'scope':'Terminal torso-Z/yaw + arm IK, not global trajectory or collision proof; local finite candidate sweep, not a global optimum.'};(out/'plan.json').write_text(json.dumps(result,indent=2));print(json.dumps(result,indent=2))
if __name__=='__main__':main()
