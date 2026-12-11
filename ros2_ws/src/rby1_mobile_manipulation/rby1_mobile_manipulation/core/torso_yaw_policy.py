"""Yaw allocation in base coordinates for a right-arm target."""
import numpy as np
from .base_workspace_policy import wrap


def rotation_z(yaw):
    c,s=np.cos(yaw),np.sin(yaw)
    return np.array([[c,-s,0.],[s,c,0.],[0.,0.,1.]])


def allocate_yaw(goal_base, reference, config):
    origin=np.array(reference['base_to_torso_reference'])[:2,3]
    delta=np.array(goal_base[:2])-origin
    anchor=np.array(config['preferred_target_xy_m'])-origin
    requested=wrap(np.arctan2(delta[1],delta[0])-np.arctan2(anchor[1],anchor[0]))
    lo,hi=np.deg2rad(config['torso_yaw_range_deg'])
    return float(np.clip(requested,lo,hi))


def goal_in_upper_body_axes(goal_base, yaw, reference):
    origin=np.array(reference['base_to_torso_reference'])[:3,3]
    # Keep the reference's base-coordinate origin conventions used by arm gates.
    return rotation_z(-yaw)@(np.array(goal_base[:3])-origin)+origin


def segment_distance(a,b,c,d):
    """Exact distance between two closed segments, including degenerate segments."""
    a,b,c,d=map(np.asarray,(a,b,c,d));u=b-a;v=d-c;w=a-c
    A=u@u;B=u@v;C=v@v;D=u@w;E=v@w
    if A<1e-12 and C<1e-12:return float(np.linalg.norm(a-c))
    if A<1e-12:return float(np.linalg.norm(a-(c+np.clip(E/C,0,1)*v)))
    if C<1e-12:return float(np.linalg.norm(a+np.clip(-D/A,0,1)*u-c))
    den=A*C-B*B
    t=float(np.clip((B*E-C*D)/den,0,1)) if den>1e-12 else 0.
    s=float((B*t+E)/C)
    if s<0:s=0.;t=float(np.clip(-D/A,0,1))
    elif s>1:s=1.;t=float(np.clip((B-D)/A,0,1))
    return float(np.linalg.norm(w+t*u-s*v))


def choose_base_anchor(goal_reference, reference, config):
    """Latch a terminal upper-body yaw per goal, reserving yaw margin while driving.

    The returned anchor is frozen for that goal; recomputing it as the base moves
    would move the base's own destination and can cause hunting.
    """
    yaw=allocate_yaw(goal_reference,reference,config)
    lower,upper=np.deg2rad(config['mobile_terminal_torso_yaw_range_deg'])
    yaw=float(np.clip(yaw,lower,upper))
    origin=np.array(reference['base_to_torso_reference'])[:2,3]
    anchor=origin+rotation_z(yaw)[:2,:2]@(np.array(config['preferred_target_xy_m'])-origin)
    return anchor,yaw


def tracking_heading_error(base_yaw_error, terminal_torso_yaw, desired_torso_yaw):
    """Heading mismatch after accounting for torso yaw compensating the base turn."""
    return wrap(base_yaw_error+terminal_torso_yaw-desired_torso_yaw)
