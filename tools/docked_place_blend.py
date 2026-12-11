"""Camera-derived place approach coordinated with the final docking segment.
The carrying torso posture is fixed; only the arm unfolds during base braking.
"""
import math
import numpy as np
from scipy.spatial.transform import Rotation,Slerp
from tools.apply_yaw_z_place import place_endpoint,body
from tools.pose_goal import measured_controlled_tool
from tools.check_direct_ready_return import open_link_hulls,walls

def place_target(m,box):
 corners=np.array(box['outer_rim_corners_xy_world_m']);xy=np.clip((m.B@np.array([.50,-.25,0.,1.]))[:2],corners.min(0)+.065,corners.max(0)-.065)
 q_above,above=place_endpoint(m,np.r_[xy,box['opening_height_world_m']+getattr(m,'remote_profile',{}).get('place_rim_clearance_m',.13)],m.q)
 release=above.copy();release[2,3]=box['opening_height_world_m']+.09
 return above,release

class DockAccelerationLimitError(RuntimeError):
 def __init__(self,maximum):
  super().__init__('Dock path requires lower base acceleration')
  self.maximum=float(maximum)

class DockedPlaceBlend:
 def __init__(self,m,box,start_base,work_pose,*,allow_torso_yaw=False):
  self.start=np.array(start_base).copy();self.finish=self.start.copy();self.finish[:2,3]=work_pose[:2];self.finish[:3,:3]=Rotation.from_euler('z',work_pose[2]).as_matrix();self.delta=self.finish[:2,3]-self.start[:2,3];self.length2=float(self.delta@self.delta)
  if self.length2<.03**2:raise RuntimeError('Insufficient final docking distance for place blend')
  original_B=m.B.copy();original_fixed=getattr(m,'fixed_torso_for_ik',False);m.fixed_place_torso=False;m.place_z_only=not allow_torso_yaw;m.place_torso_height_m=body(m,m.q)[2,3]-getattr(m,'remote_profile',{}).get('torso_drop_m',.025)
  try:
   m.fixed_torso_for_ik=False;m.B=self.finish;self.above,self.release=place_target(m,box);end_q=m.solve(self.above,m.q);m.B=self.start
   m.ds.set_q(m.q);m.d.compute_forward_kinematics(m.ds);current=self.start@np.array(m.d.compute_transformation(m.ds,0,1))@m.tool
   rotations=Slerp([0,1],Rotation.from_matrix([current[:3,:3],self.above[:3,:3]]));bases=Slerp([0,1],Rotation.from_matrix([self.start[:3,:3],self.finish[:3,:3]]));q=m.q.copy();self.progress=np.linspace(0,1,61);self.q=[q.copy()];m.fixed_torso_for_ik=False
   links=open_link_hulls();box_walls=walls(box);self.checks=[]
   for a in self.progress[1:]:
    m.B=self.start.copy();m.B[:2,3]=(1-a)*self.start[:2,3]+a*self.finish[:2,3];m.B[:3,:3]=bases(a).as_matrix();u=a*a*(3-2*a);T=current.copy();T[:3,3]=(1-u)*current[:3,3]+u*self.above[:3,3];T[:3,:3]=rotations(u).as_matrix();
    qn=self.q[0]+u*(end_q-self.q[0])
    if np.max(abs(qn[m.ix]-q[m.ix]))>.18:raise RuntimeError(f'Dock place blend IK discontinuity at {a:.3f}: {np.max(abs(qn[m.ix]-q[m.ix])):.3f}')
    torso=body(m,qn)
    reference=body(m,self.q[0])
    if np.linalg.norm(torso[:2,3]-reference[:2,3])>.004 or torso[2,2]<math.cos(math.radians(1.2)):raise RuntimeError('Dock place torso XY/level constraint')
    torso=body(m,qn);tcp=m.B@np.array(m.d.compute_transformation(m.ds,0,1))@m.tool;minimum=float('inf')
    for _,points,_,_ in links:
     p=points@tcp[:3,:3].T+tcp[:3,3];lo=p.min(0);hi=p.max(0)
     for _,wall_lo,wall_hi in box_walls:
      gap=float(np.maximum(lo-wall_hi,wall_lo-hi).max());minimum=min(minimum,gap)
      if gap<.008:raise RuntimeError('Dock place blend hand/box clearance')
     if p[:,2].min()<.758:raise RuntimeError('Dock place blend hand/table height')
    self.checks.append(dict(progress=float(a),minimum_hand_box_gap_m=minimum,torso_joint_rad=qn[m.ti].tolist()));self.q.append(qn.copy());q=qn
   self.q=np.array(self.q)
  finally:m.B=original_B;m.fixed_torso_for_ik=original_fixed
 def speed_limit(self,m,base_acceleration):
  """Keep the coupled base/joint/FK path inside the initial reach limits."""
  from tools.unified_motion import limits
  cfg=limits(m.speed_profile);length=np.sqrt(self.length2);progress=np.linspace(0.,1.,301);s=progress*length
  # Audit the actual cubic used by sample(), rather than a piecewise linear
  # interpretation of the geometry-check samples. In particular the endpoint
  # joint acceleration is nonzero even though its joint velocity is zero.
  delta_q=self.q[-1]-self.q[0];qs=self.q[0]+(progress*progress*(3-2*progress))[:,None]*delta_q
  dq=(6*progress*(1-progress)/length)[:,None]*delta_q[m.ix]
  ddq=((6-12*progress)/self.length2)[:,None]*delta_q[m.ix]
  ee=[];saved=m.q.copy();caps={'base_speed':float(cfg['base_speed_m_s'])}
  try:
   for a,q in zip(progress,qs):
    m.ds.set_q(q);m.d.compute_forward_kinematics(m.ds);B=self.start.copy();B[:2,3]+=a*self.delta
    ee.append(B@np.array(m.d.compute_transformation(m.ds,0,1))@m.tool)
   ee=np.asarray(ee);dp=np.gradient(ee[:,:3,3],s,axis=0,edge_order=2);ddp=np.gradient(dp,s,axis=0,edge_order=2)
   rotation=Rotation.from_matrix(ee[:,:3,:3]);dr=(rotation[1:]*rotation[:-1].inv()).as_rotvec()/np.diff(s)[:,None]
   ddr=np.gradient(dr,(s[1:]+s[:-1])/2,axis=0,edge_order=2)
   joint_speed=np.minimum(cfg['joint_speed_rad_s'],m.sdk._model_velocity_limits[m.ix]);joint_acceleration=np.minimum(cfg['joint_acceleration_rad_s2'],m.sdk._model_acceleration_limits[m.ix])
   for name,first,second,speed,acceleration in [('joint',abs(dq),abs(ddq),joint_speed,joint_acceleration),
     ('ee',np.linalg.norm(dp,axis=1),np.linalg.norm(ddp,axis=1),cfg['ee_speed_m_s'],cfg['ee_acceleration_m_s2']),
     ('angular',np.linalg.norm(dr,axis=1),np.linalg.norm(ddr,axis=1),cfg['angular_speed_rad_s'],cfg['angular_acceleration_rad_s2'])]:
    # Reserve acceleration for base speed changes as well as path curvature.
    if np.any(first*base_acceleration>=acceleration):
     raise DockAccelerationLimitError(np.min(acceleration/np.maximum(first,1e-9)))
    caps[name+'_speed']=float(np.min(speed/np.maximum(first,1e-9)))
    caps[name+'_acceleration']=float(np.min(np.sqrt((acceleration-first*base_acceleration)/np.maximum(second,1e-9))))
   result=.95*min(caps.values())
   self.speed_diagnostics=dict(path_length_m=float(length),base_acceleration_m_s2=float(base_acceleration),
     limiting_constraint=min(caps,key=caps.get),base_speed_caps_m_s=caps,safety_scale=.95,effective_speed_m_s=result)
   return result
  finally:
   m.ds.set_q(saved);m.d.compute_forward_kinematics(m.ds)
 def sample(self,B):
  a=float(np.clip((np.array(B)[:2,3]-self.start[:2,3])@self.delta/self.length2,0,1))
  q=self.q[0]+a*a*(3-2*a)*(self.q[-1]-self.q[0]);return q,a

def checked_joint_approach(m,target,box,end_q=None):
 """Avoid a redundant Cartesian IK branch change while already at the box."""
 start=m.q.copy();end=m.solve(target,start) if end_q is None else end_q.copy();links=open_link_hulls();boxes=walls(box);points=[];reference=body(m,start)[:2,3]
 for a in np.linspace(0,1,81)[1:]:
  q=start+a*(end-start);torso=body(m,q);tcp=m.B@np.array(m.d.compute_transformation(m.ds,0,1))@m.tool
  if np.linalg.norm(torso[:2,3]-reference)>.004 or torso[2,2]<math.cos(math.radians(1.2)):raise RuntimeError('Place approach torso constraint')
  for _,vertices,_,_ in links:
   p=vertices@tcp[:3,:3].T+tcp[:3,3]
   if p[:,2].min()<.758:raise RuntimeError('Place approach table clearance')
   for _,lo,hi in boxes:
    if np.maximum(p.min(0)-hi,lo-p.max(0)).max()<.008:raise RuntimeError('Place approach box clearance')
  points.append(q)
 return points
