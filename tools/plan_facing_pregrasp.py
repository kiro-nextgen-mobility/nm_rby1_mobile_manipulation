"""Choose frozen-pregrasp stance and torso Z/yaw with target-facing constraint."""
import json, math
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation
from tools.context import PROJECT_ROOT as ROOT, RUNTIME_DIR
from tools.visual_mobile_workspace import config
from tools.scene import snapshot
from rby1_mobile_manipulation.adapters.sdk import LocalSdk

def main():
 cfg,_,_=config();sdk=LocalSdk(cfg);dyn=sdk.dynamics;model=sdk.model;q0=np.asarray(sdk.initial.position).copy();ai=list(model.right_arm_idx);ti=list(model.torso_idx)
 ds=dyn.make_state(['base','ee_right','link_torso_5'],model.robot_joint_names);ds.set_q(q0);dyn.compute_forward_kinematics(ds);lo=np.asarray(dyn.get_limit_q_lower(ds)).reshape(-1);hi=np.asarray(dyn.get_limit_q_upper(ds)).reshape(-1)
 torso0=np.array(dyn.compute_transformation(ds,0,2));tool=np.array(cfg['tool_frame']['ee_to_tcp']);frozen=json.loads((RUNTIME_DIR/'perception/frozen_topdown/current.json').read_text());target=np.array(frozen['pregrasp_pose_world']);rows=[]
 for anchor,lateral in [(a,l) for a in (.56,.58,.60) for l in (-.15,0.,.15)]:
  B=np.eye(4);B[:3,:3]=Rotation.from_euler('z',math.pi/2).as_matrix();B[:2,3]=target[:2,3]-B[:2,:2]@np.array([anchor,lateral]);g=np.linalg.inv(B)@target
  bearing=math.atan2(g[1,3]-torso0[1,3],g[0,3]-torso0[0,3])
  for offset in (0.,10.,15.,20.):
   yaw=bearing+math.radians(offset)
   for height in (1.08,1.14,1.20,1.26,1.286):
    body_goal=torso0.copy();body_goal[2,3]=height;body_goal[:3,:3]=Rotation.from_euler('z',yaw).as_matrix() # level body facing object
    def body_err(x):
     q=q0.copy();q[ti]=x;ds.set_q(q);dyn.compute_forward_kinematics(ds);t=np.array(dyn.compute_transformation(ds,0,2));return np.r_[5*(t[:3,3]-body_goal[:3,3]),Rotation.from_matrix(body_goal[:3,:3]@t[:3,:3].T).as_rotvec()]
    bs=least_squares(body_err,np.clip(q0[ti],lo[ti]+.031,hi[ti]-.031),bounds=(lo[ti]+.03,hi[ti]-.03),max_nfev=140)
    if np.linalg.norm(body_err(bs.x))>.003:continue
    def fk(x):
     q=q0.copy();q[ti]=bs.x;q[ai]=x;ds.set_q(q);dyn.compute_forward_kinematics(ds);return np.array(dyn.compute_transformation(ds,0,1))@tool
    def arm_err(x):
     t=fk(x);return np.r_[4*(t[:3,3]-g[:3,3]),Rotation.from_matrix(g[:3,:3]@t[:3,:3].T).as_rotvec()]
    solutions=[least_squares(arm_err,np.clip(seed,lo[ai]+.04,hi[ai]-.04),bounds=(lo[ai]+.03,hi[ai]-.03),max_nfev=160) for seed in (q0[ai],np.array([0,-.5,0,-1.3,0,.9,0]))]
    sol=min(solutions,key=lambda s:np.linalg.norm(arm_err(s.x)));t=fk(sol.x);pe=float(np.linalg.norm(t[:3,3]-g[:3,3]));ae=float(np.degrees(np.linalg.norm(Rotation.from_matrix(g[:3,:3]@t[:3,:3].T).as_rotvec())));J=np.array(dyn.compute_body_jacobian(ds,0,1))[:,ai];sigma=float(np.linalg.svd(J,compute_uv=False)[-1]);margin=float(np.min(np.minimum(sol.x-lo[ai],hi[ai]-sol.x)))
    score=float(np.linalg.norm(sol.x-q0[ai])+.2*np.linalg.norm(bs.x-q0[ti])+.015/max(sigma,.001)+.03*abs(offset))
    rows.append(dict(anchor_forward_m=anchor,anchor_lateral_m=lateral,base_world=B.tolist(),base_edge_clearance_m=float(1.225-B[1,3]),torso_yaw_deg=math.degrees(yaw),torso_height_m=height,torso_joint_rad=bs.x.tolist(),right_arm_rad=sol.x.tolist(),position_error_m=pe,orientation_error_deg=ae,sigma_min=sigma,joint_limit_margin_deg=math.degrees(margin),target_facing_error_deg=abs(offset),score=score,feasible=pe<.002 and ae<.8 and margin>.07 and sigma>.012))
 feasible=[r for r in rows if r['feasible'] and r['base_edge_clearance_m']>.33]
 out=ROOT/'verification/frozen_blend_20261023/facing_plan.json';data={'candidate_id':frozen['id'],'target_world':target.tolist(),'initial_torso_height_m':float(torso0[2,3]),'selected':min(feasible,key=lambda r:r['score']) if feasible else None,'trials':rows,'policy':'Torso faces object within 20deg; level roll/pitch and torso XY retained; Z and stance jointly searched. Finite IK sweep, not global optimum or collision planner.'};out.write_text(json.dumps(data,indent=2));print(json.dumps(data['selected'],indent=2))
 if not feasible:raise RuntimeError('No target-facing terminal found')
if __name__=='__main__':main()
