"""Stage 2 manual EE pose tracking on top of the preserved Stage 1 allocation."""
import numpy as np
from .controller import Stage1Controller
from .geometry import rotation_log
from .pose_policy import SmoothOrientationReference, quaternion_rotation


class PoseController(Stage1Controller):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        scene = args[3] if len(args) > 3 else kwargs['scene']
        B = np.asarray(scene['world_transforms']['base'])
        T = self.tool.pose(self.dyn.compute_transformation(self.ds, 0, 1))
        self.rotation_reference = SmoothOrientationReference(
            (B @ T)[:3,:3], self.cfg['orientation_reference_speed_rad_s'],
            self.cfg['orientation_reference_acceleration_rad_s2'])

    def desired_orientation(self, scene):
        return quaternion_rotation(scene['visual_goal']['orientation_xyzw'])

    def orientation_motion_scale(self, scene):
        return self.motion_scale

    def orientation_reference(self, scene, measured_rotation, dt, active):
        self.R_goal = self.desired_orientation(scene)
        if active:
            self.rotation_reference.step(self.R_goal, dt, self.orientation_motion_scale(scene))
        else:
            self.rotation_reference.reset(measured_rotation)
        settled = np.linalg.norm(rotation_log(self.R_goal @ self.rotation_reference.rotation.T)) < .005 and np.linalg.norm(self.rotation_reference.velocity) < .01
        self.rotation_settled = bool(settled)
        return self.rotation_reference.rotation, self.rotation_reference.velocity, settled

    def orientation_arrival_error(self, B, T, reference_error):
        return rotation_log(T[:3,:3].T @ B[:3,:3].T @ self.R_goal)

    def step(self, *args, **kwargs):
        command = super().step(*args, **kwargs)
        command.status.update(
            control_stage=2, target_tool_frame=self.tool.frame_id,
            orientation_reference_settled=self.rotation_settled,
            orientation_reference_world=self.rotation_reference.rotation.tolist(),
            orientation_reference_velocity_world_rad_s=self.rotation_reference.velocity.tolist())
        command.status['references_settled'] = bool(command.status['references_settled'] and self.rotation_settled)
        return command
