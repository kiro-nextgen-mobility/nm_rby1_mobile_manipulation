"""Empty-scene five-target test adapters for the existing measured-state controller.

No scene teleport, capture, hardware IO or replacement of the arm/torso controller.
Routes use the actual differential-drive axle, then a straight terminal tangent.
"""
from dataclasses import dataclass
import math
import numpy as np
from rby1_mobile_manipulation.core.pose_controller import PoseController
from rby1_mobile_manipulation.core.base_workspace_policy import wrap
from rby1_mobile_manipulation.core.torso_yaw_policy import rotation_z


def yaw_of(base):return float(math.atan2(base[1,0],base[0,0]))


@dataclass
class ArcApproach:
    start: np.ndarray
    turn: float
    arc_length: float=.70
    terminal_length: float=.25
    speed: float=.34
    axle_offset: float=.228

    def __post_init__(self):
        self.start=np.asarray(self.start,float).copy()
        if self.start.shape!=(4,4) or not np.isfinite(self.start).all():raise ValueError('Finite base transform required')
        if not .2<=abs(self.turn)<=.9 or min(self.arc_length,self.terminal_length,self.speed)<=0:
            raise ValueError('Bounded nonzero turn and positive route limits required')
        self.yaw0=yaw_of(self.start);self.radius=self.arc_length/self.turn
        self.start_axle=self.start[:2,3]+self.start[:2,:2]@np.array([self.axle_offset,0.])
        self.length=self.arc_length+self.terminal_length
        self.progress=0.
        self.stations=np.linspace(0.,self.length,401)
        self.points=np.asarray([self.sample(s)[0] for s in self.stations])
        p,a=self.sample(self.length)
        self.final_base=np.eye(4);self.final_base[:3,:3]=rotation_z(a)
        self.final_base[:2,3]=p-self.final_base[:2,:2]@np.array([self.axle_offset,0.])

    def sample(self,s):
        arc=min(max(float(s),0.),self.arc_length);a=arc/self.radius
        local=np.array([self.radius*math.sin(a),self.radius*(1.-math.cos(a))])
        heading=self.yaw0+a
        p=self.start_axle+self.start[:2,:2]@local
        if s>self.arc_length:p+=(s-self.arc_length)*np.array([math.cos(heading),math.sin(heading)])
        return p,heading

    def command(self,base,tolerance=.015):
        axle=base[:2,3]+base[:2,:2]@np.array([self.axle_offset,0.])
        # Monotonic projection avoids jumping backwards during deceleration.
        lo=max(0,int(np.searchsorted(self.stations,self.progress)) - 4)
        i=lo+int(np.argmin(np.linalg.norm(self.points[lo:]-axle,axis=1)))
        self.progress=max(self.progress,float(self.stations[i]))
        end,end_yaw=self.sample(self.length);heading=yaw_of(base)
        along=float((end-axle)@np.array([math.cos(end_yaw),math.sin(end_yaw)]))
        distance=float(np.linalg.norm(base[:2,3]-self.final_base[:2,3]))
        yaw_error=wrap(end_yaw-heading)
        if distance<tolerance and abs(yaw_error)<.06:return 0.,0.,distance,yaw_error,self.final_base[:2,3].copy()
        look,_=self.sample(self.progress+.22)
        delta=base[:2,:2].T@(look-axle)
        curvature=2.*delta[1]/max(float(delta@delta),.025)
        remaining=max(0.,self.length-self.progress)
        v=min(self.speed,1.1*max(along,remaining*.25),math.sqrt(.7*max(remaining,0.)))
        v=max(0.,v)*max(0.,math.cos(wrap(math.atan2(delta[1],delta[0]))))
        w=float(np.clip(v*curvature,-.55,.55))
        return float(v),w,distance,yaw_error,self.final_base[:2,3].copy()


class HeightReachController(PoseController):
    """Existing Stage1 Z/arm feedback with curved-base and clearance-waypoint hooks."""
    route=None
    waypoint_active=False

    def reference_base_velocity(self,base,world_point,config):
        if self.route is None:return super().reference_base_velocity(base,world_point,config)
        return self.route.command(base,config['base_position_tolerance_m'])

    def arm_position_target(self,world_point,base,tool_pose):
        if not self.waypoint_active:return world_point
        waypoint=base@np.array([.32,-.40,self.waypoint_z-base[2,3],1.])
        actual=(base@tool_pose)[:3,3]
        # Switch before stopping; SmoothReference retains velocity at the switch.
        if np.linalg.norm(actual-waypoint[:3])<.075:
            self.waypoint_active=False
            return world_point
        return waypoint[:3]

    def arm_posture_preference(self,q,base):
        # Keep the historical nullspace posture term; no new posture bias.
        return super().arm_posture_preference(q,base)

    def set_case(self,base,goal,orientation,*,fixed,route=None):
        from rby1_mobile_manipulation.models import ControlOptions
        self.args=ControlOptions(torso_z=True,torso_yaw=False,fixed_base=fixed)
        self.route=route
        self.reference_yaw=yaw_of(base) if route is None else yaw_of(route.final_base)
        self.orientation_latched=False
        self.last_goal_world=None
        self.ds.set_q(self.initial.position if not hasattr(self,'last_q') else self.last_q)
        self.dyn.compute_forward_kinematics(self.ds)
        actual=(base@self.tool.pose(self.dyn.compute_transformation(self.ds,0,1)))[:3,3]
        self.waypoint_active=bool(abs(actual[2]-goal[2])>.3)
        self.waypoint_z=float((actual[2]+goal[2])*.5)
        self.speed_integral=0.;self.yaw_integral=0.

    def step(self,joint_positions,*args,**kwargs):
        self.last_q=np.asarray(joint_positions).copy()
        command=super().step(joint_positions,*args,**kwargs)
        command.status.update(clearance_waypoint_active=self.waypoint_active,
            arc_progress_m=None if self.route is None else self.route.progress)
        return command
