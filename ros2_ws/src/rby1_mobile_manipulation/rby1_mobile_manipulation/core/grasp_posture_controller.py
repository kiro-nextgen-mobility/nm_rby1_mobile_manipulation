"""Position goals with a smooth, shoulder-relative open-hand grasp preference."""
import numpy as np
from .pose_controller import PoseController
from .grasp_posture_policy import preferred_grasp_orientation
from .table_approach import TableApproach
from .posture_envelope import constrained_velocity


class GraspPostureController(PoseController):
    def __init__(self,*args,**kwargs):
        super().__init__(*args,**kwargs)
        if not self.tool.enabled or self.tool.frame_id!='right_grasp_tcp':
            raise ValueError('Adaptive grasp posture requires the configured right_grasp_tcp')
        self.table_approach = TableApproach(self.cfg["table_approach"]) if self.task_mobile and "table_approach" in self.cfg else None
        self.approach_pitch=0.
        torso=np.asarray(self.dyn.compute_transformation(self.ds,0,2))
        tcp=self.tool.pose(self.dyn.compute_transformation(self.ds,0,1))
        self.neutral_tcp_in_torso=torso[:3,:3].T@tcp[:3,:3]

    def desired_orientation(self,scene):
        base=np.asarray(scene['world_transforms']['base'])
        shoulder=(base@np.asarray(self.dyn.compute_transformation(self.ds,0,8)))[:3,3]
        rotation,self.approach_pitch=preferred_grasp_orientation(
            scene['visual_goal']['world_position_m'],shoulder,base[:3,:3],self.cfg,
            neutral_rotation=base[:3,:3]@np.asarray(self.dyn.compute_transformation(self.ds,0,2))[:3,:3]@self.neutral_tcp_in_torso)
        return rotation

    def arm_task_jacobian(self,jacobian):
        # Position plus approach axis: roll around the TCP +Z direction is free.
        return np.vstack([.35*jacobian[:2],jacobian[3:]])

    def arm_task_twist(self,twist):
        twist=np.asarray(twist)
        return np.r_[.35*twist[:2],twist[3:]]

    def orientation_arrival_error(self,base,tool_pose,reference_error):
        measured_axis=(base@tool_pose)[:3,2]
        angle=np.arccos(np.clip(np.dot(measured_axis,self.R_goal[:,2]),-1.,1.))
        return np.array([angle,0.,0.])

    def orientation_motion_scale(self,scene):
        base=np.asarray(scene['world_transforms']['base'])
        measured=base@self.tool.pose(self.dyn.compute_transformation(self.ds,0,1))
        lag=float(np.linalg.norm(self.ee_reference.position-measured[:3,3]))
        full=self.cfg['grasp_orientation_full_speed_lag_m']
        stop=self.cfg['grasp_orientation_stop_lag_m']
        self.grasp_rotation_scale=float(np.clip((stop-lag)/(stop-full),0.,1.))
        if self.table_approach and self.table_approach.phase!='TRAVEL':
            # Do not freeze wrist alignment for the entire approach just because
            # a translating hand reference has a transient positional lag.
            self.grasp_rotation_scale=max(self.grasp_rotation_scale,.35)
        return self.motion_scale*self.grasp_rotation_scale

    def bounded_arm_velocity(self, velocity, q, base, jacobian, torso_velocity, dt):
        if not self.table_approach:
            return velocity
        # SDK position targets can lead the measured joints. Apply the envelope
        # to the next commanded posture so that this lead cannot cross the cap.
        commanded=np.asarray(q).copy()
        commanded[self.idx]=self.qcommand
        commanded[self.torso_idx]=self.torso_command
        self.ds.set_q(commanded)
        self.dyn.compute_forward_kinematics(self.ds)
        elbow=np.asarray(self.dyn.compute_transformation(self.ds,0,3))
        shoulder=np.asarray(self.dyn.compute_transformation(self.ds,0,8))
        tcp=self.tool.pose(self.dyn.compute_transformation(self.ds,0,1))
        jacobian=self.tool.body_jacobian(self.dyn.compute_body_jacobian(self.ds,0,1))
        je=np.asarray(self.dyn.compute_body_jacobian(self.ds,0,3))
        js=np.asarray(self.dyn.compute_body_jacobian(self.ds,0,8))
        elbow_gradient=(base@elbow)[2,:3]@je[3:]-(base@shoulder)[2,:3]@js[3:]
        tcp_gradient=(base@tcp)[2,:3]@jacobian[3:]
        config=self.cfg['table_approach']
        elbow_limit=config.get('elbow_height_limit_m',.085)
        tcp_limit=float(self.last_goal_world[2])+config.get('tcp_height_overshoot_limit_m',.015)
        height=float((base@elbow)[2,3]-(base@shoulder)[2,3])
        rows=np.vstack([elbow_gradient[self.idx],tcp_gradient[self.idx]])
        bounds=np.array([2.*(elbow_limit-height),2.*(tcp_limit-(base@tcp)[2,3])])
        bounds-=np.array([elbow_gradient[self.torso_idx]@torso_velocity,tcp_gradient[self.torso_idx]@torso_velocity])
        speed=self.cfg['max_joint_speed_rad_s'];acceleration=self.cfg['max_joint_acceleration_rad_s2']
        lower=np.maximum(-speed,self.previous_velocity-acceleration*dt)
        upper=np.minimum(speed,self.previous_velocity+acceleration*dt)
        lower=np.maximum(lower,np.minimum(0.,(self.lower-q[self.idx])/.08))
        upper=np.minimum(upper,np.maximum(0.,(self.upper-q[self.idx])/.08))
        bounded=constrained_velocity(velocity,self.arm_task_jacobian(jacobian[:,self.idx]),rows,bounds,lower,upper)
        self.posture_velocity_correction=float(np.linalg.norm(bounded-velocity))
        self.ds.set_q(q)
        self.dyn.compute_forward_kinematics(self.ds)
        return bounded

    def arm_posture_preference(self, q, base):
        if not self.table_approach:
            return np.zeros(7)
        elbow=np.asarray(self.dyn.compute_transformation(self.ds,0,3))
        shoulder=np.asarray(self.dyn.compute_transformation(self.ds,0,8))
        relative_height=float((base@elbow)[2,3]-(base@shoulder)[2,3])
        J=np.asarray(self.dyn.compute_body_jacobian(self.ds,0,3))
        gradient=(base@elbow)[2,:3]@J[3:,self.idx]
        preference=self.cfg['table_approach'].get('elbow_above_shoulder_preference_m',.04)
        gain=self.cfg['table_approach'].get('elbow_posture_gain',20.)
        # The caller projects this secondary preference into the task nullspace.
        return -gain*max(0.,relative_height-preference)*gradient

    def tracking_weight(self, desired_weight):
        return max(desired_weight, self.table_approach.weight) if self.table_approach else desired_weight

    def arm_position_target(self, world_point, base, tool_pose):
        return self.table_approach.target if self.table_approach else world_point

    def base_motion_scale(self):
        return self.table_approach.scale if self.table_approach else 1.

    def environment_guard(self, base, right, left):
        if not self.table_approach:
            return False
        world = lambda points: [(base @ np.r_[p,1.])[:3] for p in points]
        return self.table_approach.collides(world(right)) or self.table_approach.collides(world(left))

    def step(self,*args,**kwargs):
        if self.table_approach:
            q = args[0] if args else kwargs['joint_positions']
            scene = args[1] if len(args)>1 else kwargs['scene']
            self.ds.set_q(q)
            self.dyn.compute_forward_kinematics(self.ds)
            B=np.asarray(scene['world_transforms']['base'])
            tcp=B@self.tool.pose(self.dyn.compute_transformation(self.ds,0,1))
            points=[(B@np.r_[np.asarray(self.dyn.compute_transformation(self.ds,0,i))[:3,3],1.])[:3] for i in (3,4,5,6,7)]
            shoulder=(B@np.asarray(self.dyn.compute_transformation(self.ds,0,8)))[:3,3]
            elbow=(B@np.asarray(self.dyn.compute_transformation(self.ds,0,3)))[:3,3]
            self.elbow_above_shoulder=float(elbow[2]-shoulder[2])
            self.table_approach.update(B,tcp,scene['visual_goal']['world_position_m'],points)
        command=super().step(*args,**kwargs)
        command.status.update(orientation_policy='adaptive_grasp',
                              grasp_pitch_deg=float(np.rad2deg(self.approach_pitch)),
                              grasp_approach_axis_world=self.R_goal[:,2].tolist(),
                              automatic_finger_closing=False,
                              grasp_roll_free=True,
                              grasp_rotation_scale=getattr(self,'grasp_rotation_scale',0.))
        if self.table_approach:
            p=self.table_approach
            command.status.update(table_approach_phase=p.phase,table_arm_target_world_m=p.target.tolist(),
                                  table_base_motion_scale=p.scale,table_low_link_edge_gap_m=p.low_link_edge_gap,
                                  table_tcp_raised=p.raised,table_top_z_m=p.top,
                                  table_open_hand_clearance_m=p.hand_clearance,table_hand_over_table=p.hand_over_table,
                                  table_required_tcp_z_m=p.required_tcp_z,right_elbow_above_shoulder_m=self.elbow_above_shoulder,
                                  table_reach_progress=p.reach_progress,
                                  table_posture_velocity_correction=getattr(self,'posture_velocity_correction',0.))
        return command
