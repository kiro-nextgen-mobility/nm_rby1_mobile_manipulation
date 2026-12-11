"""Checked coupled motions at cart/sink task boundaries; no SDK ownership."""
import math,time
from pathlib import Path
import numpy as np
from scipy.interpolate import CubicHermiteSpline
from scipy.spatial.transform import Rotation
from tools.scene import snapshot
from tools.unified_motion import timed_motion,limits
from rby1_mobile_manipulation.runtime import atomic_json


def sink_approach_plan(m,first):
    """Preserve verified phase timing instead of retiming all sharp corners together."""
    original_q=m.q.copy();original_phase=m.phase;times=[];positions=[];velocities=[];offset=0.
    try:
        for phase,points in first['approach_stages']:
            m.phase='SINK_APPROACH_'+phase;motion=timed_motion(m,points)
            samples=np.unique(np.r_[np.linspace(0,motion.duration,181),motion.times])
            for t in samples:
                if times and t==0:continue
                times.append(float(offset+t));positions.append(motion.curve(t).tolist());velocities.append(motion.curve.derivative()(t).tolist())
            offset+=motion.duration;m.q=np.asarray(points[-1]).copy()
        return dict(duration_s=offset,times_s=times,q_samples=positions,joint_velocity_samples=velocities,
                    grasp=first['grasp'].tolist(),pre=first['pre'].tolist(),grasp_seed=first['descent'][-1].tolist())
    finally:m.q=original_q;m.phase=original_phase


class CartReturnExit:
    """Return the arm/torso while smoothly beginning the necessary reverse exit."""
    def __init__(self,m,points):
        self.start=m.B.copy();self.goal=np.asarray(points[-1]).copy()
        previous=m.phase;m.phase='MOVING_CART_READY_RETURN'
        try:self.motion=timed_motion(m,points).scaled(min(1.35,m.speed_profile.get('motion_reserve',1.35)))
        finally:m.phase=previous
        if self.motion.duration<1.2:self.motion=self.motion.scaled(1.2/self.motion.duration)
        self.duration=self.motion.duration;self.end_velocity=-.15
        if .5*abs(self.end_velocity)*self.duration>.38:raise RuntimeError('Moving cart return needs too much straight reverse space')
    def q(self,t):return np.asarray(self.motion.curve(float(np.clip(t,0,self.duration))))
    def B(self,t):
        s=float(np.clip(t/self.duration,0,1));distance=self.end_velocity*self.duration*(s**3-.5*s**4)
        B=self.start.copy();B[:2,3]+=distance*B[:2,0];return B
    def twist(self,t,B):
        s=float(np.clip(t/self.duration,0,1));target=self.B(t);error=target[:2,3]-B[:2,3]
        v=self.end_velocity*s*s*(3-2*s)+float(np.clip(1.2*(error@B[:2,0]),-.04,.04))
        yaw=math.atan2(B[1,0],B[0,0]);ref=math.atan2(self.start[1,0],self.start[0,0]);e=math.atan2(math.sin(ref-yaw),math.cos(ref-yaw))
        w=float(np.clip(1.8*e-1.5*(error@B[:2,1]),-.08,.08));return np.array([v,w])
    def validate(self,m,operating_guard,work_guards,nav,out):
        from tools.loaded_table_transfer import checked_braking_predictions
        minimum=float('inf');xymax=0.;samples=0
        for t in np.linspace(0,self.duration,max(41,int(self.duration/.03)+1)):
            B=self.B(t);q=self.q(t);operating_guard.check_pose(B,reference='body')
            twist=self.twist(t,B);checked_braking_predictions(operating_guard,B,twist,twist,twist,nav['acceleration_m_s2'],nav['yaw_acceleration_rad_s2'])
            m.ds.set_q(q);m.d.compute_forward_kinematics(m.ds);body=np.asarray(m.d.compute_transformation(m.ds,0,2));xy=float(np.linalg.norm(body[:2,3]-m.torso_xy_reference));xymax=max(xymax,xy)
            if xy>.004 or body[2,2]<math.cos(math.radians(1.2)):raise RuntimeError('Moving return torso XY/level constraint')
            for along in (-.025,0.,.025):
                perturbed=B.copy();shift=max(0.,np.linalg.norm(B[:2,3]-self.start[:2,3])+along)
                perturbed[:2,3]=self.start[:2,3]-shift*self.start[:2,0]
                for _,guard in work_guards:
                    value=guard.check(perturbed,q);minimum=min(minimum,value['minimum_gap_m']);samples+=1
        result=dict(passed=True,duration_sim_s=self.duration,reverse_distance_m=.5*abs(self.end_velocity)*self.duration,terminal_reverse_speed_m_s=self.end_velocity,maximum_planned_torso_xy_error_m=xymax,minimum_3d_gap_m=minimum,geometry_checks=samples,base_and_arm_share_clock=True)
        atomic_json(Path(out)/'moving_cart_return_preflight.json',result);return result


class SinkPickApproach:
    """Start the frozen first-fruit pregrasp while the base decelerates to work."""
    kind='sink_pick'
    def __init__(self,m,plan,guard,gate,work,output):
        self.start=m.B.copy();self.start[:2,3]=gate[:2];self.start[:3,:3]=Rotation.from_euler('z',gate[2]).as_matrix()
        self.finish=self.start.copy();self.finish[:2,3]=work[:2];self.delta=self.finish[:2,3]-self.start[:2,3];self.length2=float(self.delta@self.delta)
        self.duration=float(plan['duration_s']);self.curve=CubicHermiteSpline(plan['times_s'],np.array(plan['q_samples']),np.array(plan['joint_velocity_samples']),axis=0)
        self.above=np.array(plan['pre']);self.release=np.array(plan['grasp']);self.grasp_seed=np.array(plan['grasp_seed']);self.guard=guard;self.output=Path(output);self.torso_yaw_fixed=False
        self.finish_fraction=None;errors=[]
        for fraction in (.70,.62,.54):
            checked=[]
            try:
                for a in np.linspace(0,1,81):
                    q=np.asarray(self.curve(a*fraction*self.duration));B=self.start.copy();B[:2,3]+=a*self.delta
                    m.ds.set_q(q);m.d.compute_forward_kinematics(m.ds);body=np.asarray(m.d.compute_transformation(m.ds,0,2))
                    if np.linalg.norm(body[:2,3]-m.torso_xy_reference)>.004 or body[2,2]<math.cos(math.radians(1.2)):raise RuntimeError('Sink blend torso XY/level')
                    gap=float('inf')
                    for lateral in (-.045,0.,.045):
                        for yaw in (-(.12*(1-a)+.01),0.,.12*(1-a)+.01):
                            b=B.copy();b[0,3]+=lateral;b[:3,:3]=B[:3,:3]@Rotation.from_euler('z',yaw).as_matrix()
                            gap=min(gap,guard.check(b,q)['minimum_gap_m'])
                    checked.append(dict(progress=float(a),minimum_gap_m=gap))
                self.finish_fraction=fraction;self.checks=checked;break
            except RuntimeError as exc:errors.append(str(exc))
        if self.finish_fraction is None:raise RuntimeError('No checked sink approach blend: '+str(errors))
        self.speed_diagnostics=dict(policy='Existing joint/TCP limits with 1.35 coordinated approach reserve',partial_arm_duration_s=self.finish_fraction*self.duration*1.35)
        atomic_json(self.output/'sink_pick_blend_preflight.json',dict(passed=True,finish_fraction=self.finish_fraction,checks=self.checks,rejected=errors,start=self.start.tolist(),finish=self.finish.tolist(),first_grasp_world=self.release.tolist(),base_stops_before_full_pregrasp=True))
    def speed_limit(self,m,acceleration):return min(limits(m.speed_profile)['base_speed_m_s'],math.sqrt(self.length2)/(self.finish_fraction*self.duration*1.35))
    def sample(self,B):
        a=float(np.clip((np.asarray(B)[:2,3]-self.start[:2,3])@self.delta/self.length2,0.,1.));return np.asarray(self.curve(a*self.finish_fraction*self.duration)),a
