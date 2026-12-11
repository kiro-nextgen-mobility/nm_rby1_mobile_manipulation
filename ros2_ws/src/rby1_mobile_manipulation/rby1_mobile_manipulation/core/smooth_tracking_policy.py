"""Continuous, acceleration-limited task references and soft alignment correction."""
import numpy as np


def limit_norm(value,maximum):
    value=np.asarray(value,dtype=float)
    return value*min(1.,float(maximum)/max(float(np.linalg.norm(value)),1e-12))


class SmoothReference:
    """Critically damped position reference with bounded speed and acceleration.

    Retargeting preserves position and velocity. reset() is only for inactive
    tracking or a protective hold; it must not be used on ordinary target changes.
    """
    def __init__(self,position,max_speed,max_acceleration,frequency=4.):
        self.max_speed=float(max_speed);self.max_acceleration=float(max_acceleration)
        self.frequency=float(frequency);self.reset(position)

    def reset(self,position):
        self.position=np.array(position,dtype=float,copy=True)
        self.velocity=np.zeros_like(self.position);self.acceleration=np.zeros_like(self.position)

    def step(self,target,dt,speed_scale=1.):
        dt=float(dt)
        if dt<=0:return self.position.copy()
        error=np.asarray(target,dtype=float)-self.position
        acceleration=limit_norm(self.frequency**2*error-2*self.frequency*self.velocity,self.max_acceleration)
        cap=self.max_speed*float(np.clip(speed_scale,0.,1.))
        velocity_goal=limit_norm(self.velocity+acceleration*dt,cap)
        # A changing speed cap must decelerate rather than reset velocity.
        velocity=self.velocity+limit_norm(velocity_goal-self.velocity,self.max_acceleration*dt)
        self.position=self.position+.5*(self.velocity+velocity)*dt
        self.acceleration=(velocity-self.velocity)/dt
        self.velocity=velocity
        return self.position.copy()


def alignment_motion_scale(xy_error_m,tilt_error_deg,config):
    severity=(xy_error_m/config['alignment_xy_scale_m'])**2+(tilt_error_deg/config['alignment_tilt_scale_deg'])**2
    return float(np.clip(1./(1.+severity),config['alignment_min_motion_scale'],1.))


def hard_recovery_needed(xy_error_m,tilt_error_deg,active,config):
    if xy_error_m>config['torso_hard_recovery_enter_xy_m'] or tilt_error_deg>config['torso_hard_recovery_enter_tilt_deg']:return True
    if xy_error_m<config['torso_hard_recovery_release_xy_m'] and tilt_error_deg<config['torso_hard_recovery_release_tilt_deg']:return False
    return bool(active)
