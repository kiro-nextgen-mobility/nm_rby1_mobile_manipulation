"""Offline, joint-limited reach check for the known cylinder approach and lift."""
import numpy as np
from scipy.optimize import least_squares
from rby1_mobile_manipulation.core.tool_frame import FixedToolFrame
from rby1_mobile_manipulation.core.geometry import rotation_log
from rby1_mobile_manipulation.core.torso_yaw_policy import allocate_yaw, rotation_z
from rby1_mobile_manipulation.core.vertical_workspace_policy import allocate_height


def select_standoff(dynamics, model, initial_q, config, torso_reference, goal_height):
    dyn=dynamics
    ds=dyn.make_state(['base','ee_right','link_torso_5'],model.robot_joint_names)
    q=np.asarray(initial_q).copy()
    ds.set_q(q);dyn.compute_forward_kinematics(ds)
    lower=np.asarray(dyn.get_limit_q_lower(ds)).reshape(-1)+.10
    upper=np.asarray(dyn.get_limit_q_upper(ds)).reshape(-1)-.10
    arm=list(model.right_arm_idx);torso=list(model.torso_idx)
    tool=FixedToolFrame(config['tool_frame'])
    trials=[]
    # Farthest comfortable feasible position, with joint margin and all three
    # task positions checked. These are model predictions, verified live later.
    for distance in (.78,.74,.70,.66,.62):
        target=np.array([distance,0.,goal_height])
        yaw=allocate_yaw(target,torso_reference,config)
        height,valid,_=allocate_height(goal_height,torso_reference,config)
        desired=np.asarray(torso_reference['base_to_torso_reference']).copy()
        desired[2,3]=height;desired[:3,:3]=rotation_z(yaw)@desired[:3,:3]
        def torso_error(x):
            q[torso]=x;ds.set_q(q);dyn.compute_forward_kinematics(ds)
            T=np.asarray(dyn.compute_transformation(ds,0,2))
            return np.r_[T[:3,3]-desired[:3,3],.3*rotation_log(T[:3,:3].T@desired[:3,:3])]
        solved=least_squares(torso_error,np.clip(torso_reference['torso_joint_positions_rad'],lower[torso],upper[torso]),bounds=(lower[torso],upper[torso]),max_nfev=150)
        q[torso]=solved.x
        axis=np.array([np.cos(np.deg2rad(75)),0.,-np.sin(np.deg2rad(75))])
        positions=[target,target+.12*axis,target+.12*axis+[0,0,.10]]
        errors=[]
        for position in positions:
            def residual(x):
                q[arm]=x;ds.set_q(q);dyn.compute_forward_kinematics(ds)
                T=tool.pose(dyn.compute_transformation(ds,0,1))
                return np.r_[T[:3,3]-position,.2*(T[:3,2]-axis)]
            seeds=[q[arm].copy(),np.array([0.,-.8,0.,-1.5,0.,.7,0.]),np.array([0.,-.4,.4,-1.8,0.,.5,0.]),np.array([0.,-1.,0.,-1.2,0.,.4,0.])]
            candidates=[least_squares(residual,np.clip(seed,lower[arm]+1e-6,upper[arm]-1e-6),bounds=(lower[arm],upper[arm]),max_nfev=250) for seed in seeds]
            solution=min(candidates,key=lambda result:np.linalg.norm(result.fun))
            residual(solution.x)
            T=tool.pose(dyn.compute_transformation(ds,0,1))
            errors.append({'position_m':float(np.linalg.norm(T[:3,3]-position)),
                           'axis_deg':float(np.rad2deg(np.arccos(np.clip(T[:3,2]@axis,-1,1))))})
        passed=bool(valid and np.linalg.norm(torso_error(q[torso]))<.003 and all(e['position_m']<.0005 and e['axis_deg']<.5 for e in errors))
        trials.append({'standoff_m':distance,'passed':passed,'waypoint_errors':errors})
        if passed:
            return {'standoff_m':distance,'joint_limit_margin_rad':.10,'trials':trials,
                    'scope':'Model IK for pregrasp, grasp and lift; not a collision or global reachability proof.'}
    raise RuntimeError('No comfortable terminal stance passed pregrasp/grasp/lift IK: '+str(trials))
