"""Continuous path guidance and one-way transfer to the existing local controller."""
import math
import numpy as np
from tools.run_frozen_blend import ease

def wrap(a):return math.atan2(math.sin(a),math.cos(a))

class GlobalHandoff:
 def __init__(self,route,target,terminal,speed_scale=1.,execution_rate=1.):
  self.speed_scale=float(speed_scale)
  if not 1<=self.speed_scale<=2:raise ValueError('Global speed scale outside [1,2]')
  self.execution_rate=float(execution_rate)
  if not 1<=self.execution_rate<=1.35:raise ValueError('Execution-rate trial outside [1,1.35]')
  self.points=np.array(route['waypoints_world']);self.seg=np.diff(self.points,axis=0);self.length=np.linalg.norm(self.seg,axis=1);self.cum=np.r_[0,np.cumsum(self.length)];self.progress=0.;self.weight=0.;self.target=np.array(target);self.terminal=np.array(terminal)
  self.reference_offset=np.array(route.get('reference_offset_base_m',[0.,0.]))
 def step(self,B,dt):
  origin=B[:2,3];xy=origin+B[:2,:2]@getattr(self,'reference_offset',np.zeros(2));yaw=math.atan2(B[1,0],B[0,0]);candidates=[]
  for i,(x,d,l) in enumerate(zip(self.points[:-1],self.seg,self.length)):
   if l<1e-8:continue
   u=float(np.clip(np.dot(xy-x,d)/(l*l),0,1));s=self.cum[i]+u*l
   if self.progress-.1<=s<=self.progress+.8:candidates.append((float(np.linalg.norm(xy-(x+u*d))),s))
  if not candidates:raise RuntimeError('Global route projection lost')
  cross,s=min(candidates);self.progress=max(self.progress,s);look=min(self.cum[-1],self.progress+.35*self.execution_rate);i=min(len(self.length)-1,np.searchsorted(self.cum,look,side='right')-1);aim=self.points[i]+self.seg[i]*(look-self.cum[i])/max(self.length[i],1e-8);e=wrap(math.atan2(*(aim-xy)[::-1])-yaw)
  rho=float(np.linalg.norm(self.target[:2]-origin));local=self.terminal[:2,:2].T@(origin-self.terminal[:2,3]);heading=math.atan2(self.terminal[1,0],self.terminal[0,0]);eligible=-.10<local[1]<1.15 and local[0]<.04 and abs(wrap(heading-yaw))<.60
  wanted=ease((1.8-rho)/.7) if eligible else 0.
  # Hysteresis: once local control gains ownership, never toggle back.
  self.weight=max(self.weight,min(wanted,self.weight+max(dt,0.)*.8))
  v=.25*self.speed_scale*self.execution_rate*max(0.,math.cos(e))**2/(1+abs(e));yaw_cap=.35*self.speed_scale*self.execution_rate;w=float(np.clip(1.5*self.speed_scale*self.execution_rate*e,-yaw_cap,yaw_cap))
  if cross>.35 and self.weight<.99:raise RuntimeError('Global route cross-track guard')
  return v,w,dict(global_to_local_weight=self.weight,global_cross_track_m=cross,global_progress_m=float(self.progress),global_remaining_m=float(self.cum[-1]-self.progress))
