"""Reuse the initial reach speed policy for the complete manipulation task."""
from dataclasses import replace
import json
from pathlib import Path
import numpy as np
from scipy.interpolate import PchipInterpolator, CubicSpline
from scipy.spatial.transform import Rotation, Slerp
from tools.task_speed_profile import apply_reach_config


def motion_fingerprint(m,points,*,start=None):
 """An in-memory plan is reusable only for exactly the same start and limits."""
 import hashlib
 key=hashlib.sha256(json.dumps(m.speed_profile,sort_keys=True).encode())
 for value in (m.q if start is None else start,points,m.B,m.tool,m.sdk._model_velocity_limits,m.sdk._model_acceleration_limits):
  a=np.ascontiguousarray(value,dtype=float);key.update(str(a.shape).encode());key.update(a.tobytes())
 return key.hexdigest()


def prepare_timed_motion(m,points,phase,start):
 """Retiming before closure avoids computing while holding a grasped object."""
 preparation=getattr(m,'short_motion_preparation',None)
 if preparation is not None:
  return preparation.prepare_timing(m,phase,points,start)
 saved_q=m.q.copy();saved_phase=m.phase
 try:
  m.q=np.asarray(start).copy();m.phase=phase
  key=motion_fingerprint(m,points);plan=timed_motion(m,points)
  if not hasattr(m,'prepared_motion_timings'):m.prepared_motion_timings={}
  m.prepared_motion_timings[key]=plan
 finally:
  m.q=saved_q;m.phase=saved_phase;m.ds.set_q(saved_q);m.d.compute_forward_kinematics(m.ds)


def execution_timed_motion(m,points):
 key=motion_fingerprint(m,points)
 cache=getattr(m,'prepared_motion_timings',{})
 if key in cache:return cache.pop(key)
 preparation=getattr(m,'short_motion_preparation',None)
 if preparation is not None:
  return preparation.timing(m,m.phase,points)
 return timed_motion(m,points)


def limits(profile):
 cfg = apply_reach_config({}, profile)
 return dict(joint_speed_rad_s=cfg['max_joint_speed_rad_s'],
             joint_acceleration_rad_s2=cfg['max_joint_acceleration_rad_s2'],
             ee_speed_m_s=cfg['ee_reference_speed_m_s'],
             ee_acceleration_m_s2=cfg['ee_reference_acceleration_m_s2'],
             angular_speed_rad_s=cfg['orientation_reference_speed_rad_s'],
             angular_acceleration_rad_s2=cfg['orientation_reference_acceleration_rad_s2'],
             base_speed_m_s=cfg['max_base_speed_m_s'],
             base_acceleration_m_s2=cfg['base_command_acceleration_m_s2'])


def coupled_dock_speed(blend,m,acceleration):
 """Lower the base acceleration to the checked arm/FK budget before motion."""
 from tools.docked_place_blend import DockAccelerationLimitError
 requested=float(acceleration)
 for _ in range(4):
  try:return blend.speed_limit(m,acceleration),float(acceleration)
  except DockAccelerationLimitError as exc:
   acceleration=min(acceleration,.8*exc.maximum)
   if not np.isfinite(acceleration) or acceleration<.05:raise
 raise RuntimeError('No feasible coupled docking acceleration budget')


def _straight_cartesian_reference(parameters, transforms, samples):
 """Recognize a monotone straight translation with constant orientation.

 The raw IK samples describe the intended Cartesian geometry. A joint PCHIP
 can introduce lateral FK error between these samples; preserving that error
 would reject a more accurate C2 curve. Curved or rotating paths keep their
 existing joint-space reference unchanged.
 """
 positions=transforms[:,:3,3];direction=positions[-1]-positions[0]
 length2=float(direction@direction)
 if length2<1e-12:
  return None
 delta=positions-positions[0];progress=delta@direction/length2
 lateral=delta-progress[:,None]*direction
 angles=Rotation.from_matrix(transforms[:,:3,:3]@transforms[0,:3,:3].T).magnitude()
 if (np.linalg.norm(lateral,axis=1).max()>1e-4 or
     angles.max()>np.deg2rad(.05) or np.diff(progress).min()<-1e-6):
  return None
 result=np.repeat(np.eye(4)[None],len(samples),axis=0)
 result[:,:3,3]=PchipInterpolator(parameters,positions,axis=0)(samples)
 result[:,:3,:3]=Slerp(parameters,Rotation.from_matrix(transforms[:,:3,:3]))(samples).as_matrix()
 return result


def _simplify_geometry(qs, transforms, speed, cfg, fk):
 """Remove redundant IK samples only after checking the intervening FK curve.

 The end configurations remain exact. A worst-error refinement keeps corners;
 it removes sub-millimetre IK variations that otherwise govern acceleration
 of the *entire* trajectory. This is a geometric tolerance, never a relaxation
 of the velocity/acceleration limits.
 """
 if len(qs) < 2:
  return qs, transforms, None, dict(geometry_input_waypoints=len(qs),
                                    geometry_retained_waypoints=len(qs),geometry_spline='cubic')
 edge = np.max(np.abs(np.diff(qs, axis=0))/speed, axis=1)
 edge = np.maximum(edge, np.linalg.norm(np.diff(transforms[:,:3,3], axis=0), axis=1)/cfg['ee_speed_m_s'])
 angles = Rotation.from_matrix(transforms[:-1,:3,:3]).inv()*Rotation.from_matrix(transforms[1:,:3,:3])
 edge = np.maximum(edge, angles.magnitude()/cfg['angular_speed_rad_s'])
 retained = np.r_[0, np.flatnonzero(edge > 1e-12)+1]
 qs = qs[retained]; transforms = transforms[retained]
 if len(qs) < 3:
  return qs, transforms, None, dict(geometry_input_waypoints=len(retained), geometry_retained_waypoints=len(retained),geometry_spline="cubic")
 s = np.r_[0.,np.cumsum(edge[edge > 1e-12])]; s /= s[-1]
 reference = PchipInterpolator(s, qs, axis=0)
 # Include all input points and dense interval samples, including narrow IK
 # features that an evenly spaced total-time grid could miss.
 samples = np.unique(np.r_[np.linspace(0,1,max(301,len(qs)*4)),
                           np.concatenate([np.linspace(a,b,5) for a,b in zip(s,s[1:])])])
 original = reference(samples)
 original_fk = [fk(q) for q in original]
 original_ee = _straight_cartesian_reference(s,transforms,samples)
 geometry_reference = 'sampled_straight_cartesian' if original_ee is not None else 'joint_pchip'
 if original_ee is None:
  original_ee = np.asarray([x[0] for x in original_fk])
 original_body = np.asarray([x[1] for x in original_fk])
 chosen = [0,len(qs)-1]
 metrics = {}
 while True:
  geometry = CubicSpline(s[chosen], qs[chosen], axis=0, bc_type="natural")
  candidate = geometry(samples)
  fitted = [fk(q) for q in candidate]
  ee = np.asarray([x[0] for x in fitted]); body = np.asarray([x[1] for x in fitted])
  position = np.linalg.norm(ee[:,:3,3]-original_ee[:,:3,3],axis=1)
  angle = Rotation.from_matrix(ee[:,:3,:3] @ np.transpose(original_ee[:,:3,:3],(0,2,1))).magnitude()
  body_xy = np.linalg.norm(body[:,:2,3]-original_body[:,:2,3],axis=1)
  body_angle = Rotation.from_matrix(body[:,:3,:3] @ np.transpose(original_body[:,:3,:3],(0,2,1))).magnitude()
  joint_error = np.max(np.abs(candidate-original),axis=1)
  error = np.maximum.reduce((position/.0008,angle/np.deg2rad(.24),body_xy/.00025,
                             body_angle/np.deg2rad(.1),joint_error/.01))
  metrics = dict(geometry_reference=geometry_reference,geometry_input_waypoints=len(qs),geometry_retained_waypoints=len(chosen),
                 geometry_position_error_m=float(position.max()),
                 geometry_rotation_error_rad=float(angle.max()),
                 geometry_joint_error_rad=float(joint_error.max()),
                 geometry_torso_xy_error_m=float(body_xy.max()))
  if error.max() <= 1.:
   metrics['geometry_spline'] = 'cubic'
   return qs[chosen], transforms[chosen], s[chosen], metrics
  if len(chosen) == len(qs):
   # A sharp, necessary corner may need the exact original shape. Never accept
   # an out-of-tolerance approximation merely because no more knots remain.
   metrics.update(geometry_reference='original_joint_path_fallback',geometry_spline='pchip',geometry_position_error_m=0.,
                  geometry_rotation_error_rad=0.,geometry_joint_error_rad=0.,
                  geometry_torso_xy_error_m=0.)
   return qs, transforms, s, metrics
  worst = samples[int(np.argmax(error))]
  lo = max(i for i in chosen if s[i] <= worst)
  hi = min(i for i in chosen if s[i] >= worst)
  remaining = [i for i in range(lo+1,hi) if i not in chosen]
  if not remaining:
   remaining = [i for i in range(len(qs)) if i not in chosen]
  chosen.append(min(remaining,key=lambda i:abs(s[i]-worst))); chosen.sort()


def _save_timing_evidence(m, raw_q, raw_ee, q, ee, parameters, speed,
                          acceleration, cfg, plan, metrics):
 """Small numeric evidence per planned path; no images or robot commands."""
 if not getattr(m,'out',None):
  return
 count = getattr(m,'_timing_geometry_count',0)+1
 m._timing_geometry_count = count
 phase = ''.join(c if c.isalnum() or c in '_-' else '_' for c in str(getattr(m,'phase','MOTION')))
 stem = Path(m.out)/f'{phase.lower()}_timing_geometry_{count:02d}'
 stem.parent.mkdir(parents=True,exist_ok=True)
 np.savez(stem.with_suffix('.npz'),input_joint_positions=raw_q,input_ee_transforms=raw_ee,
          joint_positions=q,ee_transforms=ee,path_parameters=np.array([]) if parameters is None else parameters,
          base_world=np.asarray(m.B),tool=np.asarray(m.tool),joint_speed_limits=speed,
          joint_acceleration_limits=acceleration,controlled_indices=np.asarray(m.ix))
 def serial(value):
  return value.tolist() if isinstance(value,np.ndarray) else value.item() if isinstance(value,np.generic) else value
 payload=dict(phase=phase,duration_s=plan.duration,limits=cfg,measured_limits={k:serial(v) for k,v in metrics.items()},
              numeric_geometry=str(stem.with_suffix('.npz')),evidence_scope='Planned joint path and FK; no executed-motion claim')
 stem.with_suffix('.json').write_text(json.dumps(payload,indent=2))


def finite_difference_sample_times(duration, knot_times, count):
 """Merge numerically identical sampling instants before FK differentiation.

 A dense grid and per-knot grid can represent the same instant one ULP apart.
 Exact ``unique`` retains both; dividing FK roundoff by that fictitious tiny
 interval invents unbounded velocity/acceleration. Coalescing only clock
 representation noise preserves the geometric curve and all physical limits.
 """
 duration=float(duration)
 dense=np.linspace(0.,duration,max(3,int(count)))
 knots=np.asarray(knot_times,dtype=float)
 intervals=np.concatenate([np.linspace(a,b,5) for a,b in zip(knots,knots[1:])]) if len(knots)>1 else knots
 samples=np.sort(np.r_[dense,intervals])
 tolerance=max(1e-12,abs(duration)*1e-10)
 samples=samples[np.r_[True,np.diff(samples)>tolerance]]
 samples[0]=0.
 if duration-samples[-1]<=tolerance:samples[-1]=duration
 else:samples=np.r_[samples,duration]
 return samples


def timed_motion(m, points):
 """Time a checked geometric path independently of its waypoint density."""
 from tools.motion_timing import retime_joint_path
 cfg = limits(m.speed_profile)
 qs = np.asarray([m.q.copy()] + [np.asarray(q).copy() for q in points])
 saved = m.q.copy()
 def fk(q):
  m.ds.set_q(q); m.d.compute_forward_kinematics(m.ds)
  return (m.B @ np.array(m.d.compute_transformation(m.ds, 0, 1)) @ m.tool,
          np.array(m.d.compute_transformation(m.ds, 0, 2)))
 try:
  transforms = np.asarray([fk(q)[0] for q in qs])
  speed = np.full(qs.shape[1], 1e6); acceleration = speed.copy()
  speed[m.ix] = np.minimum(cfg['joint_speed_rad_s'], m.sdk._model_velocity_limits[m.ix])
  acceleration[m.ix] = np.minimum(cfg['joint_acceleration_rad_s2'], m.sdk._model_acceleration_limits[m.ix])
  raw_q, raw_ee = qs.copy(), transforms.copy()
  qs, transforms, parameters, geometry_metrics = _simplify_geometry(qs, transforms, speed, cfg, fk)
  plan = retime_joint_path(qs, transforms, joint_speed_rad_s=speed,
                          joint_acceleration_rad_s2=acceleration,
                          path_parameters=parameters, geometry_spline=geometry_metrics["geometry_spline"],
                          **{k:cfg[k] for k in ('ee_speed_m_s','ee_acceleration_m_s2',
                                                'angular_speed_rad_s','angular_acceleration_rad_s2')})
  required = {"raw_retime_duration_s":plan.duration}
  for key,limit,power in [('joint_speed',speed,1),('joint_acceleration',acceleration,2),
                          ('ee_speed',cfg['ee_speed_m_s'],1),('ee_acceleration',cfg['ee_acceleration_m_s2'],2),
                          ('angular_speed',cfg['angular_speed_rad_s'],1),('angular_acceleration',cfg['angular_acceleration_rad_s2'],2)]:
   if key in plan.measured_limits:
    required[key+'_required_duration_s'] = float(plan.duration*np.max(np.asarray(plan.measured_limits[key])/limit)**(1./power))
  plan = replace(plan, measured_limits={**plan.measured_limits,**geometry_metrics,**required})
  if plan.duration < 1e-6:
   _save_timing_evidence(m,raw_q,raw_ee,qs,transforms,parameters,speed,acceleration,cfg,plan,plan.measured_limits)
   return plan
  # Verify FK of the actual joint curve, including between retained waypoints.
  t = finite_difference_sample_times(plan.duration,plan.times,max(301,len(qs)*4))
  ee = np.asarray([fk(q)[0] for q in plan.curve(t)]); dt = np.diff(t)
  velocity = np.diff(ee[:,:3,3], axis=0)/dt[:,None]
  angular = Rotation.from_matrix(ee[1:,:3,:3] @ np.transpose(ee[:-1,:3,:3],(0,2,1))).as_rotvec()/dt[:,None]
  dt_mid = (dt[1:] + dt[:-1])/2
  ratio = max(1., float(np.linalg.norm(velocity,axis=1).max())/cfg['ee_speed_m_s'],
              float(np.linalg.norm(angular,axis=1).max())/cfg['angular_speed_rad_s'],
              np.sqrt(float(np.linalg.norm(np.diff(velocity,axis=0)/dt_mid[:,None],axis=1).max())/cfg['ee_acceleration_m_s2']),
              np.sqrt(float(np.linalg.norm(np.diff(angular,axis=0)/dt_mid[:,None],axis=1).max())/cfg['angular_acceleration_rad_s2']))
  duration_before_fk = plan.duration
  plan = plan.scaled(ratio*1.03)
  final_metrics = {**plan.measured_limits,**required, 'raw_retime_duration_s':duration_before_fk,
                   'fk_retime_scale':ratio*1.03,
                   'actual_fk_ee_speed_m_s':float(np.linalg.norm(velocity,axis=1).max())/(ratio*1.03),
                   'actual_fk_angular_speed_rad_s':float(np.linalg.norm(angular,axis=1).max())/(ratio*1.03),
                   'actual_fk_ee_acceleration_m_s2':float(np.linalg.norm(np.diff(velocity,axis=0)/dt_mid[:,None],axis=1).max())/(ratio*1.03)**2,
                   'actual_fk_angular_acceleration_rad_s2':float(np.linalg.norm(np.diff(angular,axis=0)/dt_mid[:,None],axis=1).max())/(ratio*1.03)**2}
  plan = replace(plan,measured_limits=final_metrics)
  _save_timing_evidence(m,raw_q,raw_ee,qs,transforms,parameters,speed,acceleration,cfg,plan,final_metrics)
  return plan
 finally:
  m.ds.set_q(saved); m.d.compute_forward_kinematics(m.ds)


def braking_speed(remaining, acceleration, cruise, stop_margin=.004, latency_s=.10):
 """A short constant-deceleration stop, rather than a long low-speed crawl."""
 return min(cruise, float(-acceleration*latency_s+np.sqrt((acceleration*latency_s)**2+2*acceleration*max(0.,remaining-stop_margin))))
