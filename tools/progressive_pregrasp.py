"""Opt-in reach-first, progressively oriented frozen pregrasp controller."""
import numpy as np
from tools.run_frozen_blend import FrozenBlendController,ease
from rby1_mobile_manipulation.core.geometry import rotation_log

class ProgressivePregraspController(FrozenBlendController):
    def __init__(self,*args,**kwargs):
        super().__init__(*args,**kwargs)
        initial=self.tool.pose(self.dyn.compute_transformation(self.ds,0,1))
        self.ready_xy=initial[:2,3].copy()
        # For this reach task, retain ready elbow flexion as the lower bound.
        # The selected terminal IK extends this elbow, so deeper folding is not
        # required to reach the frozen pose. Other joint limits are unchanged.
        self.lower[3]=max(self.lower[3],self.home[3]-.02)

    handoff_progress=0.
    stationary_time=0.
    def step(self,joint_positions,scene,*args,**kwargs):
        base=np.array(scene['world_transforms']['base'])
        now=scene['simulation_time_s'];dt=float(np.clip(now-self.previous_time,0.,.15))
        # Release the reserved final reach only after measured base motion stops.
        stopped=(not self.base_active and abs(self.measured_v)<.005 and abs(self.measured_w)<.02)
        self.stationary_time=self.stationary_time+dt if stopped else 0.
        rate=self.cfg.get('phase_execution_rate',1.)
        if self.stationary_time>.20/rate:
            self.handoff_progress=min(1.,self.handoff_progress+dt*rate)
        self.orientation_weight=self.progress(base)
        return super().step(joint_positions,scene,*args,**kwargs)

    def progress(self,base):
        distance=np.linalg.norm(self.terminal_target[:2,3]-base[:2,3])
        return min(ease((.90-distance)/.32),.70+.30*ease(self.handoff_progress))

    def arm_position_target(self,world_point,base,tool_pose):
        # Start from the actual ready hand position, rather than pulling it
        # inside a smaller reach sphere. Reserve a lateral approach from the
        # right-arm side, then continuously close it after the base stops.
        local=(np.linalg.inv(base)@np.r_[world_point,1.])[:3]
        start=self.ready_xy
        alpha=ease((1.25-np.linalg.norm(local[:2]))/.65)
        side=-1. if start[1]<=local[1] else 1.
        reserved=local[:2].copy()
        reserved[0]=max(start[0],min(local[0],start[0]+.03))
        reserved[1]=local[1]+side*.115*(1-ease(self.handoff_progress))
        reserved[1]=float(np.clip(reserved[1],min(start[1],local[1]),max(start[1],local[1])))
        local[:2]=(1-alpha)*start+alpha*reserved
        if self.handoff_progress>=1.:local[:2]=(np.linalg.inv(base)@np.r_[world_point,1.])[:2]
        return (base@np.r_[local,1.])[:3]

    def arm_posture_preference(self,q,base):
        beta=self.progress(base);posture=(1-beta)*self.home+beta*self.preferred_arm
        return np.clip(.25*(posture-q[self.idx]),-.25,.25)

    def arm_task_jacobian(self,jacobian):
        weight=.015+.985*self.orientation_weight
        J=jacobian.copy();J[:3]*=weight;return J

    def arm_task_twist(self,twist):
        twist=twist.copy();twist[:3]*=.015+.985*self.orientation_weight
        return twist

    def orientation_reference(self,scene,measured_rotation,dt,active):
        base=np.array(scene['world_transforms']['base']);self.orientation_weight=self.progress(base)
        self.R_goal=self.desired_orientation(scene)
        # Until the object is near, the hand can turn freely as it reaches.
        if self.orientation_weight<.01:self.rotation_reference.reset(measured_rotation)
        elif active:self.rotation_reference.step(self.R_goal,dt,self.motion_scale*self.orientation_weight)
        settled=np.linalg.norm(rotation_log(self.R_goal@self.rotation_reference.rotation.T))<.005 and np.linalg.norm(self.rotation_reference.velocity)<.01
        self.rotation_settled=bool(settled)
        return self.rotation_reference.rotation,self.rotation_reference.velocity,settled

    def bounded_arm_velocity(self,velocity,q,base,jacobian,torso_velocity,dt):
        # Keep one continuous feedback law during approach and reached hold;
        # no post-stop change to a separately solved joint trajectory.
        return velocity
