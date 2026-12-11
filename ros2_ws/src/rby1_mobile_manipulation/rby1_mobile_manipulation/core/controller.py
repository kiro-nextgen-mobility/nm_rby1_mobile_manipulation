"""Stateful Stage 1 control math; no ROS, Docker, file IO or SDK command builders.

Dynamics is an injected kinematics port. step() consumes one measured state and
returns a command; the runtime owns timing, transport and stream lifetime.
"""
import numpy as np
from ..models import ControlCommand
from .geometry import limit_norm, rotation_log
from .tool_frame import FixedToolFrame
from .vertical_workspace_policy import allocate_height
from .smooth_tracking_policy import SmoothReference, alignment_motion_scale, hard_recovery_needed
from .mobile_manipulation_policy import task_base_velocity, bounded_base_command, blended_torso_target, task_compatible_home_velocity
from .torso_yaw_policy import allocate_yaw, rotation_z, goal_in_upper_body_axes, segment_distance, wrap
from .base_workspace_policy import base_pose_velocity, workspace_inside, arm_workspace_gate


class Stage1Controller:
    """One command owner for base, torso and right arm; left arm held by SDK adapter."""

    def __init__(self, dynamics, model, initial, scene, config, default_pose,
                 torso_reference, options, reference=None, now=0.0, wall_time=0.0):
        if options.torso_yaw and not options.torso_z:
            raise ValueError('torso_yaw requires torso_z')
        self.initial=initial
        self.model=model
        self.torso_reference=torso_reference
        self.tool = FixedToolFrame(config.get("tool_frame"))
        if reference is not None and reference.get("target_tool_frame", "ee_right") != self.tool.frame_id:
            reference = None
        self.cfg = config
        # Defaults preserve the frozen Stage1 behavior. Higher limits are opt-in
        # for a separately validated configuration, never an implicit speedup.
        for name, default in (
            ('reference_base_feedback_speed_m_s', 0.15),
            ('reference_base_acceleration_m_s2', 0.15),
            ('torso_z_control_speed_m_s', 0.02),
            ('torso_joint_speed_rad_s', 0.2),
            ('torso_joint_acceleration_rad_s2', 0.5),
            ('arm_angular_control_speed_rad_s', 0.4),
        ):
            value = float(config.get(name, default))
            if not np.isfinite(value) or value <= 0:
                raise ValueError(f'{name} must be finite and positive')
            setattr(self, name, value)
        self.args = options
        self.dyn = dynamics
        self.task_mobile = self.args.torso_yaw and (not self.args.fixed_base)
        self.idx = list(self.model.right_arm_idx)
        self.torso_idx = list(self.model.torso_idx)
        self.ds = self.dyn.make_state(['base', 'ee_right', 'link_torso_5', 'link_right_arm_3', 'link_right_arm_6', 'link_left_arm_3', 'link_left_arm_6', 'ee_left', 'link_right_arm_0', 'link_left_arm_0'], self.model.robot_joint_names)
        self.ds.set_q(self.initial.position)
        self.dyn.compute_forward_kinematics(self.ds)
        B = np.array(scene['world_transforms']['base'])
        T = self.tool.pose(self.dyn.compute_transformation(self.ds, 0, 1))
        self.R_goal = B[:3, :3] @ T[:3, :3]
        self.home = np.deg2rad(default_pose['right_arm_deg'])
        self.qcommand = np.array(self.initial.position)[self.idx].copy()
        self.lower = np.asarray(self.dyn.get_limit_q_lower(self.ds)).reshape(-1)[self.idx] + 0.03
        self.upper = np.asarray(self.dyn.get_limit_q_upper(self.ds)).reshape(-1)[self.idx] - 0.03
        self.torso_reference = self.torso_reference if self.args.torso_z else None
        self.torso_command = np.array(self.initial.position)[self.torso_idx].copy()
        self.previous_torso_velocity = np.zeros(6)
        self.torso_lower = np.asarray(self.dyn.get_limit_q_lower(self.ds)).reshape(-1)[self.torso_idx] + 0.03
        self.torso_upper = np.asarray(self.dyn.get_limit_q_upper(self.ds)).reshape(-1)[self.torso_idx] - 0.03
        initial_torso = np.asarray(self.dyn.compute_transformation(self.ds, 0, 2)).copy()
        initial_ref_rotation = np.array(self.torso_reference['base_to_torso_reference'])[:3, :3] if self.args.torso_z else initial_torso[:3, :3]
        initial_relative_rotation = initial_torso[:3, :3] @ initial_ref_rotation.T
        initial_yaw = float(np.arctan2(initial_relative_rotation[1, 0], initial_relative_rotation[0, 0]))
        self.ee_reference = SmoothReference((B @ T)[:3, 3], self.cfg['ee_reference_speed_m_s'], self.cfg['ee_reference_acceleration_m_s2'])
        self.height_reference = SmoothReference([initial_torso[2, 3]], self.cfg['torso_z_reference_speed_m_s'], self.cfg['torso_z_reference_acceleration_m_s2'])
        self.yaw_reference = SmoothReference([initial_yaw], self.cfg['torso_yaw_reference_speed_rad_s'], self.cfg['torso_yaw_reference_acceleration_rad_s2'])
        self.motion_scale = 1.0
        self.reference_base = B.copy()
        self.previous_velocity = np.zeros(7)
        self.previous_vx = 0.0
        self.previous_wz = 0.0
        self.previous_time = now
        self.start = now
        self.previous_B = B.copy()
        self.previous_snapshot_time = scene['simulation_time_s']
        self.raw_v = 0.0
        self.raw_w = 0.0
        self.speed_integral = 0.0
        self.yaw_integral = 0.0
        self.measured_v = 0.0
        self.measured_w = 0.0
        self.reference_yaw = float(np.arctan2(B[1, 0], B[0, 0]))
        self.previous_weight = 0.0
        if self.args.torso_yaw:
            initial_goal = (np.linalg.inv(B) @ np.r_[scene['visual_goal']['world_position_m'], 1.0])[:3]
            initial_allocated_yaw = allocate_yaw(initial_goal, self.torso_reference, self.cfg)
            initial_workspace = goal_in_upper_body_axes(initial_goal, initial_allocated_yaw, self.torso_reference)
            if workspace_inside(initial_workspace, 0.0, self.cfg, True) and np.linalg.norm(initial_goal[:2]) <= self.cfg['base_resume_exit_m']:
                self.previous_weight = 1.0
        if reference is not None:
            self.reference_yaw = reference['yaw_world_rad']
            self.R_goal = np.array(reference['ee_rotation_world'])
        self.orientation_latched = False
        self.last_goal_world = None
        self.height_hold_arm = None
        self.height_hold_torso = None
        self.base_anchor_xy = np.array(self.cfg['preferred_target_xy_m'])
        self.base_anchor_yaw = 0.0
        self.base_active = False
        self.torso_recovering = False
        self.episode = str(wall_time)

    def bounded_arm_velocity(self, velocity, q, base, jacobian, torso_velocity, dt):
        return velocity

    def arm_posture_preference(self, q, base):
        return np.zeros(7)

    def tracking_weight(self, desired_weight):
        return desired_weight

    def arm_position_target(self, world_point, base, tool_pose):
        return world_point

    def environment_guard(self, base, right, left):
        return False

    def base_motion_scale(self):
        return 1.0

    def mobile_base_velocity(self, base, world_point, can_stop):
        """Default Stage1 policy; scenario adapters may supply a measured stance."""
        return task_base_velocity(base, world_point, self.cfg, can_stop=can_stop)

    def reference_base_velocity(self, base, world_point, config):
        """Fixed-heading default; adapters can supply a continuous curved approach."""
        return base_pose_velocity(base, world_point, self.reference_yaw, config)

    def arm_task_jacobian(self, jacobian):
        return jacobian

    def arm_task_twist(self, twist):
        return twist

    def orientation_reference(self, scene, measured_rotation, dt, active):
        """Stage 1 keeps its fixed reference; Stage 2 overrides only this hook."""
        return self.R_goal, np.zeros(3), True

    def orientation_arrival_error(self, B, T, reference_error):
        return reference_error

    def step(self, joint_positions, scene, now, wall_time):
        dt = float(np.clip(now - self.previous_time, 0.01, 0.15))
        self.previous_time = now
        if wall_time - scene['wall_time_unix'] > 0.5:
            raise RuntimeError('Scene telemetry stale')
        q = np.array(joint_positions)
        B = np.array(scene['world_transforms']['base'])
        axle = np.array(self.cfg['mobility_axle_xy_m'])
        axle_now = B[:2, 3] + B[:2, :2] @ axle
        axle_previous = self.previous_B[:2, 3] + self.previous_B[:2, :2] @ axle
        snapshot_dt = scene['simulation_time_s'] - self.previous_snapshot_time
        if snapshot_dt < 0:
            raise RuntimeError('Simulator timeline reset; restart the controller')
        if snapshot_dt > 1e-06:
            self.raw_v = float(B[:2, 0] @ (axle_now - axle_previous) / snapshot_dt)
            current_yaw = float(np.arctan2(B[1, 0], B[0, 0]))
            old_yaw = float(np.arctan2(self.previous_B[1, 0], self.previous_B[0, 0]))
            self.raw_w = float(np.arctan2(np.sin(current_yaw - old_yaw), np.cos(current_yaw - old_yaw)) / snapshot_dt)
            self.measured_v = 0.7 * self.measured_v + 0.3 * self.raw_v
            self.measured_w = 0.7 * self.measured_w + 0.3 * self.raw_w
            self.previous_B = B.copy()
            self.previous_snapshot_time = scene['simulation_time_s']
        # Allocate base approach, workspace gates and shared tracking weight.
        world_point = np.array(scene['visual_goal']['world_position_m'])
        goal = np.linalg.inv(B) @ np.r_[world_point, 1.0]
        rho = float(np.linalg.norm(goal[:2]))
        if self.last_goal_world is None or np.linalg.norm(world_point - self.last_goal_world) > 0.02:
            self.orientation_latched = False
            self.last_goal_world = world_point.copy()
        allocated_yaw = allocate_yaw(goal, self.torso_reference, self.cfg) if self.args.torso_yaw else 0.0
        workspace_goal = goal_in_upper_body_axes(goal, allocated_yaw, self.torso_reference) if self.args.torso_yaw else goal
        if self.task_mobile:
            workspace_yaw_error = 0.0
            inside_enter = workspace_inside(workspace_goal, 0.0, self.cfg, enter=True)
            inside_exit = workspace_inside(workspace_goal, 0.0, self.cfg)
            vx_des, wz, base_pose_error, yaw_error, desired_base_xy = self.mobile_base_velocity(B, world_point, inside_enter and rho <= self.cfg['base_stop_enter_m'])
        else:
            policy_config = dict(self.cfg)
            if self.orientation_latched:
                policy_config['base_position_tolerance_m'] = self.cfg['base_orientation_position_exit_m']
            vx_des, wz, base_pose_error, yaw_error, desired_base_xy = self.reference_base_velocity(B, world_point, policy_config)
            if base_pose_error < self.cfg['base_position_tolerance_m']:
                self.orientation_latched = True
            elif base_pose_error > self.cfg['base_orientation_position_exit_m']:
                self.orientation_latched = False
            workspace_yaw_error = yaw_error
            inside_enter = workspace_inside(workspace_goal, workspace_yaw_error, self.cfg, enter=True)
            inside_exit = workspace_inside(workspace_goal, workspace_yaw_error, self.cfg)
        allocated_height = None
        relative_height = None
        if self.args.torso_z:
            allocated_height, height_ok, relative_height = allocate_height(float(goal[2]), self.torso_reference, self.cfg)
        else:
            height_ok = bool(self.cfg['tracking_height_range_m'][0] <= goal[2] <= self.cfg['tracking_height_range_m'][1])
        if self.task_mobile:
            if self.base_active and inside_enter and (rho <= self.cfg['base_stop_enter_m']):
                self.base_active = False
            elif not self.base_active and (not inside_exit or rho > self.cfg['base_resume_exit_m']):
                self.base_active = True
        else:
            pose_arrived = base_pose_error < self.cfg['base_position_tolerance_m'] or (self.orientation_latched and base_pose_error < self.cfg['base_orientation_position_exit_m'])
            if self.base_active and inside_enter and pose_arrived and (abs(yaw_error) < self.cfg['base_yaw_tolerance_rad']):
                self.base_active = False
            elif not self.base_active and (not inside_exit):
                self.base_active = True
        if self.args.fixed_base:
            self.base_active = False
        mu_base = 0.5 * (1 - np.tanh(self.cfg['base_switch_alpha'] * (rho - self.cfg['base_switch_center_m'])))
        mu_arm = 0.5 * (1 - np.tanh(self.cfg['arm_switch_alpha'] * (rho - self.cfg['arm_switch_center_m'])))
        workspace_gate = arm_workspace_gate(workspace_goal, workspace_yaw_error)
        desired_weight = float(mu_arm ** self.cfg['arm_blend_exponent']) * workspace_gate
        if not self.base_active and inside_enter:
            desired_weight = 1.0
        if not height_ok:
            desired_weight = self.previous_weight
            vx_des = 0.0
            wz = 0.0
        desired_weight = self.tracking_weight(desired_weight)
        weight = float(np.clip(desired_weight, self.previous_weight - self.cfg['arm_weight_rate_per_s'] * dt, self.previous_weight + self.cfg['arm_weight_rate_per_s'] * dt))
        self.previous_weight = weight
        if self.task_mobile:
            if not (self.base_active and height_ok):
                vx_des = 0.0
                wz = 0.0
            vx, wz = bounded_base_command(vx_des * self.motion_scale * self.base_motion_scale(), wz * self.motion_scale * self.base_motion_scale(), self.measured_v, self.previous_vx, self.previous_wz, dt, self.cfg)
            self.previous_vx = vx
            self.previous_wz = wz
            self.speed_integral = 0.0
            self.yaw_integral = 0.0
        else:
            if self.base_active and height_ok:
                speed_error = vx_des - self.measured_v
                yaw_speed_error = wz - self.measured_w
                self.speed_integral = float(np.clip(self.speed_integral + 0.6 * speed_error * dt, -0.08, 0.08))
                self.yaw_integral = float(np.clip(self.yaw_integral + 0.8 * yaw_speed_error * dt, -0.2, 0.2))
                vx_des = float(np.clip(vx_des + 0.6 * speed_error + self.speed_integral, -self.reference_base_feedback_speed_m_s, self.reference_base_feedback_speed_m_s))
                wz = float(np.clip(wz + 0.8 * yaw_speed_error + self.yaw_integral, -0.45, 0.45))
            else:
                vx_des = 0.0
                wz = 0.0
                self.speed_integral = 0.0
                self.yaw_integral = 0.0
            vx = float(np.clip(vx_des, self.previous_vx - self.reference_base_acceleration_m_s2 * dt, self.previous_vx + self.reference_base_acceleration_m_s2 * dt))
            self.previous_vx = vx
        # Torso Z/yaw tracking with horizontal alignment and recovery guards.
        self.ds.set_q(q)
        self.dyn.compute_forward_kinematics(self.ds)
        T = self.tool.pose(self.dyn.compute_transformation(self.ds, 0, 1))
        J_full = self.tool.body_jacobian(self.dyn.compute_body_jacobian(self.ds, 0, 1))
        J = self.arm_task_jacobian(J_full[:, self.idx])
        torso_velocity = np.zeros(6)
        torso_pose = np.asarray(self.dyn.compute_transformation(self.ds, 0, 2)).copy()
        torso_height_target = float(torso_pose[2, 3])
        torso_xy_error = 0.0
        torso_orientation_error = 0.0
        torso_yaw = 0.0
        torso_yaw_error = 0.0
        if self.args.torso_z:
            reference_pose = np.array(self.torso_reference['base_to_torso_reference'])
            reference_rotation = reference_pose[:3, :3]
            relative_rotation = torso_pose[:3, :3] @ reference_rotation.T
            torso_yaw = float(np.arctan2(relative_rotation[1, 0], relative_rotation[0, 0]))
            torso_xy_error = float(np.linalg.norm(reference_pose[:2, 3] - torso_pose[:2, 3]))
            alignment_rotation = rotation_z(-torso_yaw) @ torso_pose[:3, :3] if self.args.torso_yaw else torso_pose[:3, :3]
            torso_orientation_error = float(np.rad2deg(np.linalg.norm(rotation_log(alignment_rotation.T @ reference_rotation))))
            if torso_xy_error > 0.04 or torso_orientation_error > 4.0:
                raise RuntimeError('Torso XY/orientation exceeds the recovery envelope')
            was_recovering = self.torso_recovering
            self.torso_recovering = hard_recovery_needed(torso_xy_error, torso_orientation_error, self.torso_recovering, self.cfg)
            desired_scale = alignment_motion_scale(torso_xy_error, torso_orientation_error, self.cfg)
            self.motion_scale = float(np.clip(desired_scale, self.motion_scale - self.cfg['alignment_scale_rate_per_s'] * dt, self.motion_scale + self.cfg['alignment_scale_rate_per_s'] * dt))
            desired_torso_height = allocated_height
            desired_torso_yaw = allocated_yaw if self.args.torso_yaw else 0.0
            if self.task_mobile:
                raw_torso_target, desired_torso_yaw = blended_torso_target(self.torso_reference, allocated_height, allocated_yaw, weight)
                desired_torso_height = float(raw_torso_target[2, 3])
            if self.torso_recovering and (not was_recovering):
                self.torso_command = q[self.torso_idx].copy()
                self.previous_torso_velocity = np.zeros(6)
            if self.torso_recovering or not height_ok:
                self.height_reference.reset([torso_pose[2, 3]])
                self.yaw_reference.reset([torso_yaw])
            else:
                self.height_reference.step([desired_torso_height], dt, self.motion_scale)
                self.yaw_reference.step([desired_torso_yaw], dt, self.motion_scale)
            torso_height_target = float(self.height_reference.position[0])
            torso_command_yaw = float(self.yaw_reference.position[0])
            torso_target = reference_pose.copy()
            torso_target[2, 3] = torso_height_target
            torso_target[:3, :3] = rotation_z(torso_command_yaw) @ reference_rotation
            torso_yaw_error = wrap(torso_command_yaw - torso_yaw)
            torso_rot_error = rotation_log(torso_pose[:3, :3].T @ torso_target[:3, :3])
            torso_pos_error = torso_target[:3, 3] - torso_pose[:3, 3]
            torso_linear = np.r_[limit_norm(4.0 * torso_pos_error[:2], 0.02), np.clip(2.0 * torso_pos_error[2] + self.height_reference.velocity[0], -self.torso_z_control_speed_m_s, self.torso_z_control_speed_m_s)]
            yaw_feedforward = torso_pose[:3, :3].T @ np.array([0.0, 0.0, self.yaw_reference.velocity[0]])
            torso_angular = limit_norm(2.0 * torso_rot_error + yaw_feedforward, self.cfg['torso_yaw_speed_rad_s'] if self.args.torso_yaw else 0.2)
            torso_twist = np.r_[torso_angular, torso_pose[:3, :3].T @ torso_linear]
            J_torso = np.asarray(self.dyn.compute_body_jacobian(self.ds, 0, 2))[:, self.torso_idx]
            torso_velocity = J_torso.T @ np.linalg.solve(J_torso @ J_torso.T + 0.008 ** 2 * np.eye(6), torso_twist)
            torso_velocity *= min(1.0, self.torso_joint_speed_rad_s / max(float(np.max(np.abs(torso_velocity))), 1e-09))
            torso_velocity = np.clip(torso_velocity, self.previous_torso_velocity - self.torso_joint_acceleration_rad_s2 * dt, self.previous_torso_velocity + self.torso_joint_acceleration_rad_s2 * dt)
            torso_velocity = np.minimum(torso_velocity, np.maximum(0.0, (self.torso_upper - q[self.torso_idx]) / 0.1))
            torso_velocity = np.maximum(torso_velocity, np.minimum(0.0, (self.torso_lower - q[self.torso_idx]) / 0.1))
            self.previous_torso_velocity = torso_velocity.copy()
            self.torso_command = np.clip(self.torso_command + torso_velocity * dt, q[self.torso_idx] - 0.03, q[self.torso_idx] + 0.03)
            self.torso_command = np.clip(self.torso_command, self.torso_lower, self.torso_upper)
        # Arm task tracking; transport the intermediate reference with the base.
        raw_position_error = goal[:3] - T[:3, 3]
        ee_reference_active = weight >= 0.05 and height_ok and (not self.torso_recovering)
        if ee_reference_active:
            transport = B @ np.linalg.inv(self.reference_base)
            self.ee_reference.position = (transport @ np.r_[self.ee_reference.position, 1.0])[:3]
            self.ee_reference.velocity = transport[:3, :3] @ self.ee_reference.velocity
            arm_target = self.arm_position_target(world_point, B, T)
            self.ee_reference.step(arm_target, dt, self.motion_scale)
        else:
            self.ee_reference.reset((B @ T)[:3, 3])
        self.reference_base = B.copy()
        control_goal = np.linalg.inv(B) @ np.r_[self.ee_reference.position, 1.0]
        position_error = control_goal[:3] - T[:3, 3]
        rotation_reference, angular_reference_world, orientation_settled = self.orientation_reference(
            scene, (B @ T)[:3, :3], dt, ee_reference_active)
        R_des = B[:3, :3].T @ rotation_reference
        orientation_error = rotation_log(T[:3, :3].T @ R_des)
        angular_feedforward = T[:3, :3].T @ B[:3, :3].T @ angular_reference_world
        reference_velocity_base = B[:3, :3].T @ self.ee_reference.velocity
        reference_base_position = (np.linalg.inv(B) @ np.r_[self.ee_reference.position, 1.0])[:3]
        reference_transport_velocity = np.array([self.measured_v, -self.measured_w * axle[0], 0.0]) + np.cross([0.0, 0.0, self.measured_w], reference_base_position)
        desired_linear = reference_transport_velocity + limit_norm(reference_velocity_base + 1.8 * position_error, self.cfg['max_ee_linear_speed_m_s'])
        base_linear = np.array([self.measured_v, -self.measured_w * axle[0], 0.0]) + np.cross([0.0, 0.0, self.measured_w], T[:3, 3])
        twist = np.r_[limit_norm(1.8 * orientation_error + angular_feedforward, self.arm_angular_control_speed_rad_s) - T[:3, :3].T @ np.array([0.0, 0.0, self.measured_w]), T[:3, :3].T @ (desired_linear - base_linear)]
        twist -= J_full[:, self.torso_idx] @ torso_velocity
        twist = self.arm_task_twist(twist)
        sigma = float(np.linalg.svd(J, compute_uv=False)[-1])
        damping = self.cfg['dls_damping'] + max(0.0, 0.04 - sigma)
        inverse = J.T @ np.linalg.solve(J @ J.T + damping * damping * np.eye(J.shape[0]), np.eye(J.shape[0]))
        tracking = inverse @ twist
        home_velocity = np.clip(1.5 * (self.home - q[self.idx]), -0.5, 0.5)
        nullspace = np.eye(7) - np.linalg.pinv(J, rcond=0.001) @ J
        avoidance = np.clip(0.025 * (1 / np.maximum(q[self.idx] - self.lower, 0.02) - 1 / np.maximum(self.upper - q[self.idx], 0.02)), -0.5, 0.5)
        tracking += nullspace @ (0.04 * (self.home - q[self.idx]) + avoidance + self.arm_posture_preference(q, B))
        posture_velocity = task_compatible_home_velocity(home_velocity, J, ee_reference_active)
        velocity = (1 - weight) * posture_velocity + weight * tracking
        if self.torso_recovering:
            velocity = np.zeros(7)
            self.previous_velocity = np.zeros(7)
            self.qcommand = q[self.idx].copy()
            vx = 0.0
            wz = 0.0
            self.previous_vx = 0.0
            self.previous_wz = 0.0
            self.speed_integral = 0.0
            self.yaw_integral = 0.0
        if not height_ok:
            if self.height_hold_arm is None:
                self.height_hold_arm = q[self.idx].copy()
                self.height_hold_torso = q[self.torso_idx].copy()
            velocity = np.zeros(7)
            self.previous_velocity = np.zeros(7)
            self.qcommand = self.height_hold_arm.copy()
            torso_velocity = np.zeros(6)
            self.previous_torso_velocity = np.zeros(6)
            self.torso_command = self.height_hold_torso.copy()
        else:
            self.height_hold_arm = None
            self.height_hold_torso = None
        velocity *= min(1.0, self.cfg['max_joint_speed_rad_s'] / max(float(np.max(np.abs(velocity))), 1e-09))
        margin = 0.08
        velocity = np.minimum(velocity, np.maximum(0.0, (self.upper - q[self.idx]) / margin))
        velocity = np.maximum(velocity, np.minimum(0.0, (self.lower - q[self.idx]) / margin))
        velocity = np.clip(velocity, self.previous_velocity - self.cfg['max_joint_acceleration_rad_s2'] * dt, self.previous_velocity + self.cfg['max_joint_acceleration_rad_s2'] * dt)
        velocity = self.bounded_arm_velocity(velocity, q, B, J_full, torso_velocity, dt)
        self.previous_velocity = velocity.copy()
        candidate = np.clip(self.qcommand + velocity * dt, q[self.idx] - 0.08, q[self.idx] + 0.08)
        candidate = np.clip(candidate, self.lower, self.upper)

        environment_guard = False
        # Conservative link clearance guard; this is not a mesh motion planner.
        def clearance(arm_q):
            trial = q.copy()
            trial[self.idx] = arm_q
            if self.args.torso_z:
                trial[self.torso_idx] = self.torso_command
            self.ds.set_q(trial)
            self.dyn.compute_forward_kinematics(self.ds)
            torso = np.asarray(self.dyn.compute_transformation(self.ds, 0, 2))[:3, 3]
            elbow = np.asarray(self.dyn.compute_transformation(self.ds, 0, 3))[:3, 3]
            wrist = np.asarray(self.dyn.compute_transformation(self.ds, 0, 4))[:3, 3]
            ee_point = self.tool.pose(self.dyn.compute_transformation(self.ds, 0, 1))[:3, 3]
            points = [elbow + (wrist - elbow) * u for u in np.linspace(0, 1, 7)] + [wrist + (ee_point - wrist) * u for u in np.linspace(0, 1, 4)]
            distances = [np.linalg.norm(p[:2] - torso[:2]) - self.cfg['torso_exclusion_radius_m'] for p in points if 0.6 < p[2] < torso[2] + 0.15]
            torso_distance = float(min(distances)) if distances else 1.0
            arm_gap = 1.0
            if self.args.torso_yaw:
                left = [np.asarray(self.dyn.compute_transformation(self.ds, 0, i))[:3, 3].copy() for i in (9, 5, 6, 7)]
                right = [np.asarray(self.dyn.compute_transformation(self.ds, 0, 8))[:3, 3].copy(), elbow, wrist, ee_point]
                arm_gap = min((segment_distance(a, b, c, d) for a, b in zip(right, right[1:]) for c, d in zip(left, left[1:]))) - 2 * self.cfg['arm_capsule_radius_m']
                left_points = [a + (b - a) * u for a, b in zip(left[1:], left[2:]) for u in np.linspace(0, 1, 7)]
                left_gaps = [np.linalg.norm(p[:2] - torso[:2]) - self.cfg['torso_exclusion_radius_m'] for p in left_points if 0.6 < p[2] < torso[2] + 0.15]
                if left_gaps:
                    torso_distance = min(torso_distance, min(left_gaps))
            nonlocal environment_guard
            right = [np.asarray(self.dyn.compute_transformation(self.ds,0,i))[:3,3].copy() for i in (8,3,4)] + [ee_point]
            left = [np.asarray(self.dyn.compute_transformation(self.ds,0,i))[:3,3].copy() for i in (9,5,6,7)]
            environment_guard = self.environment_guard(B, right, left)
            return (torso_distance, arm_gap)
        torso_clearance, interarm_clearance = clearance(candidate)
        guard_active = torso_clearance < 0.015 or interarm_clearance < 0.015 or environment_guard
        if environment_guard:
            vx = wz = 0.0
            self.previous_vx = self.previous_wz = 0.0
        if guard_active:
            candidate = q[self.idx].copy()
            self.previous_velocity = np.zeros(7)
            if self.args.torso_yaw:
                self.torso_command = q[self.torso_idx].copy()
                torso_velocity = np.zeros(6)
                self.previous_torso_velocity = np.zeros(6)
        self.qcommand = candidate
        # Arrival and telemetry use the measured state, not commanded joints.
        world_ee = B @ T
        error = float(np.linalg.norm(raw_position_error))
        angle = float(np.rad2deg(np.linalg.norm(self.orientation_arrival_error(B, T, orientation_error))))
        torso_settled = not self.args.torso_z or (abs(torso_pose[2, 3] - torso_height_target) < 0.002 and (not self.args.torso_yaw or abs(torso_yaw_error) < self.cfg['torso_yaw_tolerance_rad']))
        references_settled = np.linalg.norm(self.ee_reference.position - world_point) < 0.002 and np.linalg.norm(self.ee_reference.velocity) < 0.005
        if self.args.torso_z:
            references_settled = references_settled and abs(self.height_reference.position[0] - desired_torso_height) < 0.001 and (abs(self.yaw_reference.position[0] - desired_torso_yaw) < 0.01) and (abs(self.height_reference.velocity[0]) < 0.002) and (abs(self.yaw_reference.velocity[0]) < 0.01)
        reached = orientation_settled and references_settled and height_ok and (not self.torso_recovering) and torso_settled and (error < self.cfg['position_tolerance_m']) and (angle < self.cfg['orientation_tolerance_deg']) and (not self.base_active) and (not guard_active)
        phase = 'COLLISION_GUARD_HOLD' if guard_active else 'TORSO_RECOVERY' if self.torso_recovering else 'HEIGHT_LIMIT_HOLD' if not height_ok else 'REACHED_WAITING' if reached else 'BASE_ARM_BLEND' if self.base_active else 'ARM_TRACK'
        status = {
            'episode': self.episode,
            'wall_time_unix': wall_time,
            'elapsed_s': now - self.start,
            'phase': phase,
            'alignment_motion_scale': self.motion_scale,
            'alignment_soft_correction': bool(self.motion_scale < 0.95 and (not self.torso_recovering)),
            'ee_reference_active': ee_reference_active,
            'ee_reference_world_m': self.ee_reference.position.tolist(),
            'ee_reference_velocity_m_s': self.ee_reference.velocity.tolist(),
            'torso_z_reference_velocity_m_s': float(self.height_reference.velocity[0]),
            'torso_yaw_reference_velocity_rad_s': float(self.yaw_reference.velocity[0]),
            'desired_torso_height_m': desired_torso_height if self.args.torso_z else float(torso_pose[2, 3]),
            'desired_torso_yaw_rad': desired_torso_yaw if self.args.torso_z else 0.0,
            'references_settled': bool(references_settled),
            'scene_simulation_time_s': scene['simulation_time_s'],
            'raw_axle_v_m_s': self.raw_v,
            'raw_yaw_rate_rad_s': self.raw_w,
            'ready_arm_joint_error_deg': float(np.max(np.abs(np.rad2deg(q[self.idx] - self.home)))),
            'ready_torso_joint_error_deg': float(np.max(np.abs(np.rad2deg(q[self.torso_idx] - np.array(self.torso_reference['torso_joint_positions_rad']))))) if self.args.torso_z else 0.0,
            'ready_body_height_error_m': abs(float(torso_pose[2, 3]) - self.torso_reference['center_height_m']) if self.args.torso_z else 0.0,
            'ready_body_yaw_error_deg': abs(float(np.rad2deg(torso_yaw))),
            'base_heading_policy': 'task_goal' if self.task_mobile else 'reference_heading',
            'shared_ready_blend': self.task_mobile,
            'body_tracking_weight': weight if self.task_mobile else 1.0,
            'base_active': self.base_active,
            'torso_recovering': self.torso_recovering,
            'torso_yaw_enabled': self.args.torso_yaw,
            'torso_yaw_rad': torso_yaw,
            'torso_yaw_target_rad': torso_command_yaw if self.args.torso_z else 0.0,
            'torso_tracking_yaw_rad': allocated_yaw,
            'torso_yaw_error_rad': torso_yaw_error,
            'interarm_clearance_m': interarm_clearance,
            'torso_z_enabled': self.args.torso_z,
            'fixed_base': self.args.fixed_base,
            'relative_target_height_m': relative_height,
            'torso_height_saturated': bool(self.args.torso_z and allocated_height in (self.torso_reference['height_min_m'], self.torso_reference['height_max_m'])),
            'torso_height_m': float(torso_pose[2, 3]),
            'torso_height_target_m': torso_height_target,
            'torso_xy_error_m': torso_xy_error,
            'torso_orientation_error_deg': torso_orientation_error,
            'torso_velocity_rad_s': torso_velocity.tolist(),
            'rho_m': rho,
            'base_pose_error_m': base_pose_error,
            'base_yaw_error_rad': yaw_error,
            'desired_base_xy_m': desired_base_xy.tolist(),
            'base_terminal_anchor_xy_m': self.base_anchor_xy.tolist(),
            'base_terminal_torso_yaw_rad': self.base_anchor_yaw,
            'workspace_gate': workspace_gate,
            'tracking_heading_error_rad': workspace_yaw_error,
            'height_ok': height_ok,
            'torso_clearance_m': torso_clearance,
            'torso_guard_active': guard_active,
            'environment_guard_active': environment_guard,
            'arm_weight': weight,
            'base_weight': float(abs(vx) / self.cfg['max_base_speed_m_s']),
            'vx_command_m_s': vx,
            'wz_command_rad_s': wz,
            'measured_axle_v_m_s': self.measured_v,
            'measured_yaw_rate_rad_s': self.measured_w,
            'goal_world_m': world_point.tolist(),
            'ee_world_m': world_ee[:3, 3].tolist(),
            'position_error_m': error,
            'orientation_error_deg': angle,
            'sigma_min': sigma,
            'right_arm_velocity_rad_s': velocity.tolist(),
            'joint_positions_rad': q.tolist(),
            'base_world': B.tolist(),
            'max_torso_change_deg': float(np.max(np.abs(np.rad2deg(q[self.model.torso_idx] - np.array(self.initial.position)[self.model.torso_idx])))),
        }
        status['target_tool_frame']=self.tool.frame_id
        status['ee_to_tcp']=self.tool.transform.tolist()
        status['tcp_world_m']=world_ee[:3,3].tolist()
        status['sdk_ee_world_m']=(world_ee @ np.linalg.inv(self.tool.transform))[:3,3].tolist()
        status['joint_names']=list(self.model.robot_joint_names)
        status['ee_rotation_world']=(B@T)[:3,:3].tolist()
        status['target_rotation_world']=self.R_goal.tolist()
        return ControlCommand(self.qcommand.copy(), self.torso_command.copy() if self.args.torso_z else None, vx, wz, status)
