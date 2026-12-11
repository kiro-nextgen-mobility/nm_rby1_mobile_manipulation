"""Planar base placement and conservative right-arm workspace gates."""
import numpy as np


def wrap(angle):
    return float(np.arctan2(np.sin(angle), np.cos(angle)))


def base_pose_velocity(B, goal_world, reference_yaw, config):
    """Place the target at a right-arm anchor and restore the reference heading.

    Differential-drive motion: turn toward a base POSITION goal, translate, then
    restore final yaw. Heading remains independent of the changing target bearing.
    """
    c, s = np.cos(reference_yaw), np.sin(reference_yaw)
    R = np.array([[c, -s], [s, c]])
    desired_xy = np.asarray(goal_world[:2]) - R @ np.asarray(config['preferred_target_xy_m'])
    axle_offset = np.asarray(config.get('mobility_axle_xy_m', [.228,0.]))
    current_axle = B[:2,3] + B[:2,:2] @ axle_offset
    desired_axle = desired_xy + R @ axle_offset
    delta = desired_axle - current_axle
    distance = float(np.linalg.norm(delta))
    yaw = float(np.arctan2(B[1, 0], B[0, 0]))
    final_yaw_error = wrap(reference_yaw-yaw)
    if distance <= config['base_position_tolerance_m']:
        return 0., float(np.clip(1.6*final_yaw_error, -.25, .25)), distance, final_yaw_error, desired_xy
    bearing_error = wrap(np.arctan2(delta[1], delta[0])-yaw)
    # Reverse can reach a point behind without an unnecessary 180-degree turn.
    direction = 1.
    if abs(bearing_error) > np.pi/2:
        direction = -1.
        bearing_error = wrap(bearing_error+np.pi)
    alignment = max(0., np.cos(bearing_error))**3
    vx = direction*min(config['max_base_speed_m_s'], .8*distance)*alignment
    # For large heading error, rotate first rather than translating across the target.
    if abs(bearing_error) > .55:
        vx = 0.
    wz = float(np.clip(1.8*bearing_error, -.25, .25))
    return float(vx), wz, distance, final_yaw_error, desired_xy


def workspace_inside(goal_base, yaw_error, config, enter=False):
    box=config['workspace_enter' if enter else 'workspace_exit']
    return bool(box['x'][0] <= goal_base[0] <= box['x'][1]
                and box['y'][0] <= goal_base[1] <= box['y'][1]
                and abs(yaw_error) <= box['yaw_rad'])


def smoothstep(x):
    x=float(np.clip(x,0,1));return x*x*(3-2*x)


def arm_workspace_gate(goal_base, yaw_error):
    """Fade tracking before the target crosses the torso or moves behind it."""
    x,y=goal_base[:2]
    front=smoothstep((x-.18)/.18)*smoothstep((.95-x)/.25)
    side=smoothstep((-y-.09)/.12)*smoothstep((y+.70)/.20)
    heading=smoothstep((.60-abs(yaw_error))/.35)
    return float(front*side*heading)
