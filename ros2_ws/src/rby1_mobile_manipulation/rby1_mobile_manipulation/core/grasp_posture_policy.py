"""A configurable reach-to-grasp orientation preference, not a grasp predictor."""
import numpy as np


def preferred_grasp_orientation(goal_world, shoulder_world, base_rotation, config, neutral_rotation=None):
    goal=np.asarray(goal_world,dtype=float)
    shoulder=np.asarray(shoulder_world,dtype=float)
    if goal.shape!=(3,) or shoulder.shape!=(3,) or not np.all(np.isfinite([goal,shoulder])):
        raise ValueError('Goal and shoulder must be finite 3D positions')
    displacement=goal-shoulder
    distance=float(np.linalg.norm(displacement[:2]))
    if distance>1e-6:
        horizontal=np.r_[displacement[:2]/distance,0.]
    else:
        horizontal=np.asarray(base_rotation,dtype=float)[:,0].copy()
        horizontal[2]=0
        horizontal/=np.linalg.norm(horizontal)
    # Low objects prefer a steeper downward approach; high objects a shallower one.
    elevation=np.arctan2(shoulder[2]-goal[2],max(distance,config['grasp_min_horizontal_distance_m']))
    pitch=float(np.clip(elevation+np.deg2rad(config['grasp_pitch_bias_deg']),
                        np.deg2rad(config['grasp_pitch_min_deg']),np.deg2rad(config['grasp_pitch_max_deg'])))
    z_axis=np.cos(pitch)*horizontal+np.array([0.,0.,-np.sin(pitch)])
    x_axis=np.cross([0.,0.,1.],horizontal)
    if neutral_rotation is not None:
        preferred_x=np.asarray(neutral_rotation)[:,0]
        projected=preferred_x-z_axis*np.dot(z_axis,preferred_x)
        if np.linalg.norm(projected)>1e-6:
            x_axis=projected/np.linalg.norm(projected)
    y_axis=np.cross(z_axis,x_axis)
    return np.column_stack([x_axis,y_axis,z_axis]),pitch
