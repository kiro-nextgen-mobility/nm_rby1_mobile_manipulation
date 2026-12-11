"""Task-based mobile approach and shared arm/torso preparation blend."""
import numpy as np
from .base_workspace_policy import wrap
from .torso_yaw_policy import rotation_z


def task_base_velocity(B,goal_world,config,can_stop=False):
    delta=np.asarray(goal_world[:2])-B[:2,3]
    rho=float(np.linalg.norm(delta));yaw=float(np.arctan2(B[1,0],B[0,0]))
    bearing=float(np.arctan2(delta[1],delta[0]))
    heading=wrap(bearing-yaw)
    radial=rho-config['mobile_standoff_m']
    desired_xy=np.asarray(goal_world[:2])-config['mobile_standoff_m']*np.array([np.cos(bearing),np.sin(bearing)])
    if can_stop:return 0.,0.,abs(radial),heading,desired_xy
    alignment=max(0.,np.cos(heading))**3
    v=float(np.clip(.65*radial,-config['mobile_cruise_speed_m_s'],config['mobile_cruise_speed_m_s']))*alignment
    if abs(heading)>.6:v=0.
    w=float(np.clip(1.2*heading,-config['mobile_max_yaw_speed_rad_s'],config['mobile_max_yaw_speed_rad_s']))
    return v,w,abs(radial),heading,desired_xy


def bounded_base_command(v,w,measured_v,previous_v,previous_w,dt,config):
    # No yaw integrator; do not fight the SDK's own angular acceleration profile.
    cap=config['mobile_cruise_speed_m_s']
    v=float(np.clip(v+.2*(v-measured_v),-cap,cap))
    if abs(measured_v)>config['max_base_speed_m_s']-.01:
        v=float(np.clip(v,-.8*cap,.8*cap))
    acceleration=config['mobile_base_acceleration_m_s2']
    v=float(np.clip(v,previous_v-acceleration*dt,previous_v+acceleration*dt))
    angular_acceleration=config['mobile_yaw_acceleration_rad_s2']
    w=float(np.clip(w,previous_w-angular_acceleration*dt,previous_w+angular_acceleration*dt))
    return float(np.clip(v,-cap,cap)),float(np.clip(w,-config['mobile_max_yaw_speed_rad_s'],config['mobile_max_yaw_speed_rad_s']))


def blended_torso_target(reference,tracking_height,tracking_yaw,weight):
    """One continuous weight: far -> neutral travel pose, near -> EE tracking."""
    weight=float(np.clip(weight,0.,1.))
    T=np.array(reference['base_to_torso_reference'])
    T[2,3]=(1-weight)*reference['center_height_m']+weight*tracking_height
    yaw=weight*tracking_yaw
    T[:3,:3]=rotation_z(yaw)@T[:3,:3]
    return T,yaw


def task_compatible_home_velocity(home_velocity, jacobian, tracking_active):
    """Once EE tracking starts, posture return may only use task null space.

    Far travel keeps the full ready-pose return. Tracking removes its Cartesian
    component, so ready-pose attraction cannot compete with reaching the goal.
    The caller already limits joint acceleration across this transition.
    """
    home_velocity=np.asarray(home_velocity,dtype=float)
    if not tracking_active:return home_velocity.copy()
    nullspace=np.eye(jacobian.shape[1])-np.linalg.pinv(jacobian,rcond=1e-3)@jacobian
    return nullspace@home_velocity
