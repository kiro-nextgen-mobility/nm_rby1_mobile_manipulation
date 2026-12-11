"""Allocate target height to torso Z, retaining arm travel at torso limits.
The relative-height envelope is a control guard, not a full IK feasibility test.
All heights passed here use the same base frame.
"""
import numpy as np


def allocate_height(goal_z, reference, config):
    neutral_relative = reference['ee_reference_height_world_m'] - reference['center_height_m']
    requested = goal_z - neutral_relative
    torso_z = float(np.clip(requested, reference['height_min_m'], reference['height_max_m']))
    residual = float(goal_z - torso_z)
    lower, upper = config['arm_relative_height_envelope_m']
    return torso_z, bool(lower <= residual <= upper), residual
