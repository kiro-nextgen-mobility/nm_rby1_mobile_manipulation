"""Monotone joint scheduling directly to the approved ready pose.
No new Cartesian waypoint, wrist reversal, or change to the final ready joints.
"""
import json
import numpy as np
from tools.context import CONFIG_DIR
from scipy.optimize import least_squares
from tools.check_direct_ready_return import open_link_hulls,walls
from tools.joint_path import continuous_joint_path

def scheduled_positions(start,end,torso_indices,arm_indices,schedule,progress):
 a=np.asarray(progress,dtype=float);weights=a[...,None]+a[...,None]*(1-a[...,None])*np.asarray(schedule)
 q=np.broadcast_to(start,a.shape+start.shape).copy()
 q[...,torso_indices]=start[torso_indices]+(end[torso_indices]-start[torso_indices])*weights[...,:1]
 q[...,arm_indices]=start[arm_indices]+(end[arm_indices]-start[arm_indices])*weights[...,1:]
 return q

def compact_ready_return(m,start,end,box):
 links=open_link_hulls();sizes=[len(item[1]) for item in links];cuts=np.r_[0,np.cumsum(sizes)[:-1]];points=np.concatenate([item[1] for item in links]);boxes=walls(box);low=np.array([lo for _,lo,hi in boxes]);high=np.array([hi for _,lo,hi in boxes]);ix=m.ti+m.ai
 def geometry(q):
  m.ds.set_q(q);m.d.compute_forward_kinematics(m.ds);T=m.B@np.array(m.d.compute_transformation(m.ds,0,1))@m.tool;b=np.array(m.d.compute_transformation(m.ds,0,2));P=points@T[:3,:3].T+T[:3,3];lo=np.minimum.reduceat(P,cuts,axis=0);hi=np.maximum.reduceat(P,cuts,axis=0)
  # A separating coordinate axis for every link/wall pair is conservative.
  gap=np.maximum(lo[:,None,:]-high[None,:,:],low[None,:,:]-hi[:,None,:]).max(axis=2)
  return T,b,gap,P[:,2].min()-.75
 _,body_reference,_,_=geometry(end);reference=body_reference[:2,3];grid=np.linspace(0,1,17 if getattr(m,'fast_ready_return_search',False) else 41);margin=.010
 def residual(arm_schedule):
  schedule=np.r_[0.,arm_schedule];result=[]
  for q in scheduled_positions(start,end,m.ti,m.ai,schedule,grid):
   T,b,gap,table=geometry(q);result.extend((80*np.maximum(margin-gap,0)).ravel());result.extend(100*(b[:2,3]-reference));result.extend(50*b[:2,2]);result.append(80*max(0.,margin-table))
  return np.r_[result,.02*arm_schedule]
 candidates=[]
 def assess(schedule,provider):
  qs=scheduled_positions(start,end,m.ti,m.ai,schedule,np.linspace(0,1,25));targets=[start]+list(qs[1:]);duration=np.array([max(.12,float(np.max(abs(b[ix]-a[ix])))/.25*1.5) for a,b in zip(targets,targets[1:])]);cum=np.r_[0.,np.cumsum(duration)];spline=continuous_joint_path(cum,targets);checks=[]
  for t in np.linspace(0,cum[-1],301):
   q=spline(t);T,b,gap,table=geometry(q);checks.append(dict(path_fraction=float(t/cum[-1]),hand_wall_axis_gap_m=float(gap.min()),hand_table_clearance_m=float(table),torso_xy_error_m=float(np.linalg.norm(b[:2,3]-reference)),torso_level_cosine=float(b[2,2]),tcp_world_m=T[:3,3].tolist()))
  passed=all(c['hand_wall_axis_gap_m']>=.008 and c['hand_table_clearance_m']>=.008 and c['torso_xy_error_m']<.004 and c['torso_level_cosine']>np.cos(np.deg2rad(1.2)) for c in checks)
  candidate=dict(provider=provider,passed=passed,ready_joint_goal_unchanged=True,fallback_to_detour=False,schedule=schedule.tolist(),checks=checks,minimum_hand_wall_axis_gap_m=min(c['hand_wall_axis_gap_m'] for c in checks),unscaled_duration_s=float(cum[-1]),point_count=len(qs)-1,policy='Direct approved-ready goal with bounded monotone per-joint timing; one continuous phase, no Cartesian detour. Open-link AABB separation from each of five box walls checked on the exact interpolated curve.');candidates.append(candidate)
  return list(qs[1:]),candidate
 for index,prior in enumerate(getattr(m,'ready_return_schedule_candidates',())):
  prior=np.asarray(prior,dtype=float)
  if prior.shape!=(8,) or not np.all(np.isfinite(prior)) or abs(prior[0])>1e-10 or np.max(abs(prior))>.95:raise ValueError('Invalid short return timing prior')
  path,candidate=assess(prior,'validated_short_timing_prior_'+str(index))
  if candidate['passed']:return path,candidate
 # Reuse validated dimensionless timing, but recheck the complete interpolated
 # hand/box geometry for every new release and ready goal before execution.
 prior_path=CONFIG_DIR/'compact_ready_return.json'
 if prior_path.exists():
  prior=np.asarray(json.loads(prior_path.read_text())['schedule'],dtype=float)
  if prior.shape!=(8,) or not np.all(np.isfinite(prior)) or abs(prior[0])>1e-10 or np.max(abs(prior))>.95:raise ValueError('Invalid compact return timing prior')
  path,candidate=assess(prior,'validated_timing_prior')
  if candidate['passed']:return path,candidate
 # Keep torso on shared unwarped progress; delaying it concentrated arrival
 # acceleration and increased measured XY tracking error in the first trial.
 for grid_count in ((17,41) if getattr(m,'fast_ready_return_search',False) else (41,)):
  grid=np.linspace(0,1,grid_count)
  for seed in (np.zeros(7),np.array([.7,0.,0.,.7,0.,-.7,0.])):
   sol=least_squares(residual,seed,bounds=(-.95,.95),max_nfev=70,diff_step=1e-4)
   path,candidate=assess(np.r_[0.,sol.x],'clearance_optimized_joint_timing')
   if candidate['passed']:return path,candidate
 raise RuntimeError('Compact ready return failed clearance/torso checks: '+str([{k:c[k] for k in ('passed','minimum_hand_wall_axis_gap_m')} for c in candidates]))
