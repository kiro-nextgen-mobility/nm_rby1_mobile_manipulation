"""Pure differential-base curved departure geometry; no robot or ROS IO.

One reverse-to-forward velocity crossing occurs while yaw rate stays nonzero.
There is no stationary turn segment. Curvature is diagnostic away from the
gear crossing; bounded twists/accelerations and swept collision checks govern
the low-speed crossing of this differential base.
"""
from dataclasses import dataclass
import math
import numpy as np


def wrap(a):
    return math.atan2(math.sin(a),math.cos(a))


def body_to_axle(pose,offset=(.228,0.)):
    x,y,a=map(float,pose);c,s=math.cos(a),math.sin(a);ox,oy=offset
    return np.array([x+c*ox-s*oy,y+s*ox+c*oy,a])


def axle_to_body(pose,offset=(.228,0.)):
    x,y,a=map(float,pose);c,s=math.cos(a),math.sin(a);ox,oy=offset
    return np.array([x-c*ox+s*oy,y-s*ox-c*oy,a])


def pose_matrix(pose):
    x,y,a=map(float,pose);c,s=math.cos(a),math.sin(a);B=np.eye(4)
    B[:2,:2]=[[c,-s],[s,c]];B[:2,3]=[x,y]
    return B


def smooth(t):
    t=np.clip(t,0.,1.)
    return t*t*(3.-2.*t)


def lead_twist(initial_twist,elapsed,lead_s):
    """The same straight lead is executable while asynchronous checks run."""
    v,w=map(float,initial_twist)
    return np.array([v,w*(1.-smooth(elapsed/lead_s))])


def advance(axle,v,w,dt):
    x,y,a=map(float,axle)
    if abs(w)>1e-10:
        b=a+w*dt;x+=v/w*(math.sin(b)-math.sin(a));y-=v/w*(math.cos(b)-math.cos(a));a=b
    else:x+=v*dt*math.cos(a);y+=v*dt*math.sin(a)
    return np.array([x,y,a])


@dataclass
class CurvedDeparture:
    times: np.ndarray
    axle_poses: np.ndarray
    twists: np.ndarray
    body_poses: np.ndarray
    duration: float
    bridge_duration: float
    offset: tuple
    profile: dict

    def sample(self,elapsed):
        t=float(np.clip(elapsed,0.,self.times[-1]))
        pose=np.array([np.interp(t,self.times,self.axle_poses[:,i]) for i in range(3)])
        twist=np.array([np.interp(t,self.times,self.twists[:,i]) for i in range(2)])
        return pose,twist

    def tracking_twist(self,body_pose,elapsed,position_tolerance_m=.06,yaw_tolerance_rad=.15):
        actual=body_to_axle(body_pose,self.offset);target,feedforward=self.sample(elapsed)
        delta=target[:2]-actual[:2];c,s=math.cos(actual[2]),math.sin(actual[2])
        along=float(delta@[c,s]);cross=float(delta@[-s,c]);angle=wrap(target[2]-actual[2])
        if np.linalg.norm(delta)>position_tolerance_m or abs(angle)>yaw_tolerance_rad:
            raise RuntimeError('Curved departure tracking deviation: position %.5fm yaw %.5frad'%(
                np.linalg.norm(delta),angle))
        # Bounded first-order command lead. The caller still enforces the
        # original physical velocity and acceleration caps before sending.
        # A sampled profile derivative avoids relying on noisy measured speed.
        low=max(0.,float(elapsed)-.02);high=min(self.times[-1],float(elapsed)+.02)
        derivative=(self.sample(high)[1]-self.sample(low)[1])/max(1e-9,high-low)
        lead=np.array([self.profile.get('linear_lag_compensation_s',0.),
                       self.profile.get('yaw_lag_compensation_s',0.)])*derivative
        v,w=feedforward
        return np.array([v*math.cos(angle)+1.2*along,w+3.*v*cross+1.8*angle])+lead,dict(
            reference_axle_xyyaw=target.tolist(),reference_twist=feedforward.tolist(),
            reference_twist_derivative=derivative.tolist(),lag_feedforward_correction=lead.tolist(),
            position_error_m=float(np.linalg.norm(delta)),heading_error_rad=angle,
            along_error_m=along,cross_error_m=cross)

    def as_dict(self):
        return dict(times_s=self.times.tolist(),axle_poses=self.axle_poses.tolist(),
            body_poses=self.body_poses.tolist(),twists=self.twists.tolist(),duration_s=self.duration,
            bridge_duration_s=self.bridge_duration,reference_offset_base_m=list(self.offset),
            nav2_start_axle_xyyaw=self.sample(self.duration)[0].tolist(),profile=self.profile)


def make_curve(body_pose,initial_twist,heading,*,maximum_speed_m_s=.5,
               maximum_yaw_rate_rad_s=.8,acceleration_m_s2=.7,
               yaw_acceleration_rad_s2=1.2,forward_speed_m_s=.22,
               yaw_rate_rad_s=.75,gear_fraction=.5,lead_s=.35,
               bridge_length_m=.35,step_s=.02,offset=(.228,0.),
               linear_lag_compensation_s=0.,yaw_lag_compensation_s=0.):
    """C1 twist profile with exact endpoint heading and one moving gear cusp."""
    p=np.asarray(body_pose,float);v0,w0=map(float,initial_twist)
    values=np.r_[p,v0,w0,heading,maximum_speed_m_s,maximum_yaw_rate_rad_s,
                 acceleration_m_s2,yaw_acceleration_rad_s2,forward_speed_m_s,
                 yaw_rate_rad_s,gear_fraction,lead_s,bridge_length_m,step_s,
                 linear_lag_compensation_s,yaw_lag_compensation_s]
    if p.shape!=(3,) or not np.all(np.isfinite(values)):raise ValueError('Finite curve inputs required')
    if v0>=-.01 or abs(v0)>maximum_speed_m_s or abs(w0)>maximum_yaw_rate_rad_s:
        raise ValueError('Curve entry requires a bounded, still-moving reverse twist')
    if (min(maximum_speed_m_s,maximum_yaw_rate_rad_s,acceleration_m_s2,yaw_acceleration_rad_s2,
            forward_speed_m_s,yaw_rate_rad_s,bridge_length_m,step_s)<=0 or lead_s<0
            or not .15<=gear_fraction<=.85 or forward_speed_m_s>maximum_speed_m_s):
        raise ValueError('Invalid curve limits')
    if lead_s and 1.5*abs(w0)/lead_s>yaw_acceleration_rad_s2:
        raise ValueError('Straight lead cannot remove the initial yaw rate within acceleration limits')
    if not 0.<=linear_lag_compensation_s<=.5 or not 0.<=yaw_lag_compensation_s<=.5:
        raise ValueError('Lag compensation must be bounded to0..0.5seconds')
    initial_yaw=p[2];lead_angle=w0*lead_s/2.;target_angle=wrap(heading-initial_yaw-lead_angle)
    if abs(target_angle)<.3:raise ValueError('Curved departure requires at least0.3rad heading change')
    initial_w=0. if lead_s else w0
    peak=math.copysign(min(abs(yaw_rate_rad_s),maximum_yaw_rate_rad_s),target_angle)
    for _ in range(20):
        ramp_up=max(.12,1.5*abs(peak-initial_w)/yaw_acceleration_rad_s2)
        ramp_down=max(.12,1.5*abs(peak)/yaw_acceleration_rad_s2)
        plateau=(target_angle-(initial_w+peak)*ramp_up/2.-peak*ramp_down/2.)/peak
        if plateau>=0:break
        peak*=.8
    else:raise ValueError('Cannot construct bounded yaw profile')
    angular_duration=ramp_up+plateau+ramp_down
    gear_duration=max(.2,1.5*(forward_speed_m_s-v0)/acceleration_m_s2)
    if gear_duration+.1>=angular_duration:raise ValueError('Heading change too short for a moving gear crossing')
    gear_middle=float(np.clip(gear_fraction*angular_duration,gear_duration/2.+.05,
                              angular_duration-gear_duration/2.-.05))
    gear_begin=gear_middle-gear_duration/2.
    duration=lead_s+angular_duration;bridge_duration=bridge_length_m/forward_speed_m_s
    def twist(t):
        if t<lead_s:return lead_twist((v0,w0),t,lead_s)
        a=t-lead_s
        v=v0+(forward_speed_m_s-v0)*smooth((a-gear_begin)/gear_duration)
        if a<ramp_up:w=initial_w+(peak-initial_w)*smooth(a/ramp_up)
        elif a<ramp_up+plateau:w=peak
        elif a<angular_duration:w=peak*(1.-smooth((a-ramp_up-plateau)/ramp_down))
        else:w=0.
        return np.array([v,w])
    lo,hi=0.,1.
    for _ in range(55):
        mid=(lo+hi)/2.
        if smooth(mid)<-v0/(forward_speed_m_s-v0):lo=mid
        else:hi=mid
    crossing=lead_s+gear_begin+gear_duration*(lo+hi)/2.
    keys=[0.,lead_s,lead_s+ramp_up,lead_s+ramp_up+plateau,crossing,
          lead_s+gear_begin,lead_s+gear_begin+gear_duration,duration,duration+bridge_duration]
    times=np.unique(np.r_[np.arange(0.,duration+bridge_duration,step_s),keys])
    times=times[np.r_[True,np.diff(times)>1e-9]]
    poses=[body_to_axle(p,offset)]
    for a,b in zip(times,times[1:]):
        v,w=twist((a+b)/2.);poses.append(advance(poses[-1],v,w,b-a))
    poses=np.array(poses);twists=np.array([twist(t) for t in times]);bodies=np.array([axle_to_body(pose,offset) for pose in poses])
    gear_index=int(np.argmin(abs(twists[:,0])));reverse_distance=float(sum(
        max(0.,-twist((a+b)/2.)[0])*(b-a) for a,b in zip(times,times[1:])))
    profile=dict(initial_twist=[v0,w0],target_heading_rad=float(heading),forward_speed_m_s=forward_speed_m_s,
        peak_yaw_rate_rad_s=peak,gear_fraction=gear_fraction,lead_s=lead_s,
        nominal_acceleration_m_s2=acceleration_m_s2,nominal_yaw_acceleration_rad_s2=yaw_acceleration_rad_s2,
        linear_lag_compensation_s=linear_lag_compensation_s,yaw_lag_compensation_s=yaw_lag_compensation_s,
        reverse_distance_m=reverse_distance,gear_crossing_sample_time_s=float(times[gear_index]),
        gear_crossing_sample_twist=twists[gear_index].tolist(),
        maximum_sampled_linear_acceleration_m_s2=float(np.max(abs(np.diff(twists[:,0])/np.diff(times)))),
        maximum_sampled_yaw_acceleration_rad_s2=float(np.max(abs(np.diff(twists[:,1])/np.diff(times)))),
        low_speed_curvature_policy='No finite-curvature constraint at the differential-base gear crossing; bounded twist/acceleration and full SE2 sweep govern it')
    if abs(wrap(poses[np.searchsorted(times,duration),2]-heading))>.001:
        raise RuntimeError('Curve integration heading mismatch')
    return CurvedDeparture(times,poses,twists,bodies,duration,bridge_duration,tuple(offset),profile)


def choose_curve(body_pose,initial_twist,heading,operating_guard,planning_guard,
                 *,path_validator=None,maximum_reverse_distance_m=.7,**limits):
    """Finite candidate search; no silent pivot or unvalidated fallback."""
    # Leave feedback/command-lead authority below the unchanged actuator caps.
    # These reference limits do not weaken the caller's stopping prediction.
    reference_limits=dict(limits)
    reference_limits['acceleration_m_s2']=min(.45,.6*limits.get('acceleration_m_s2',.7))
    reference_limits['yaw_acceleration_rad_s2']=min(.75,.625*limits.get('yaw_acceleration_rad_s2',1.2))
    rejected=[]
    for yaw_rate in (.65,.55):
        for fraction in (.4,.55,.7):
            for speed in (.22,.30):
                try:
                    nominal_yaw=min(yaw_rate,.8125*limits.get('maximum_yaw_rate_rad_s',.8))
                    curve=make_curve(body_pose,initial_twist,heading,yaw_rate_rad_s=nominal_yaw,
                                     gear_fraction=fraction,forward_speed_m_s=speed,
                                     linear_lag_compensation_s=.30,yaw_lag_compensation_s=.20,**reference_limits)
                    if curve.profile['reverse_distance_m']>maximum_reverse_distance_m:
                        raise RuntimeError('Curved departure reverses too far')
                    sweep=operating_guard.audit_path(curve.body_poses,reference='body',path_kind='turning_sweep')
                    endpoint=axle_to_body(curve.sample(curve.duration)[0],curve.offset)
                    start_check=planning_guard.check_pose(endpoint,reference='body')
                    extra=path_validator(curve) if path_validator is not None else {}
                    return curve,dict(passed=True,whole_curve_and_forward_bridge=sweep,
                        planning_start_clearance=start_check,extra_validation=extra,rejected=rejected)
                except (RuntimeError,ValueError) as exc:
                    rejected.append(dict(yaw_rate_rad_s=yaw_rate,gear_fraction=fraction,
                                         forward_speed_m_s=speed,error=str(exc)))
    raise RuntimeError('No safe curved departure; stationary pivot fallback disabled: '+str(rejected))
