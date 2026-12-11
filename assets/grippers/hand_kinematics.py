"""Cached DG3F URDF transforms and exact revolute fingertip Jacobians."""
import math
import numpy as np

def origin_matrix(origin):
 if origin is None:return np.eye(4)
 r,p,y=map(float,origin.get('rpy','0 0 0').split());cr,sr,cp,sp,cy,sy=math.cos(r),math.sin(r),math.cos(p),math.sin(p),math.cos(y),math.sin(y)
 out=np.eye(4);out[:3,:3]=[[cy*cp,cy*sp*sr-sy*cr,cy*sp*cr+sy*sr],[sy*cp,sy*sp*sr+cy*cr,sy*sp*cr-cy*sr],[-sp,cp*sr,cp*cr]];out[:3,3]=list(map(float,origin.get('xyz','0 0 0').split()));return out

class HandKinematics:
 def __init__(self,urdf):
  self.joints=[];self.children={}
  for j in urdf.findall('joint'):
   axis=j.find('axis')
   if j.get('type')!='fixed' and axis is not None and not np.allclose(list(map(float,axis.get('xyz').split())),[0,0,1]):raise ValueError('DG3F expected local Z revolute axis')
   name=j.get('name');child=j.find('child').get('link');self.joints.append((name,j.find('parent').get('link'),child,origin_matrix(j.find('origin'))));self.children[name]=child
 def frames(self,positions):
  result={'l_dg_base':np.eye(4)}
  for name,parent,child,origin in self.joints:
   a=math.radians(positions.get(name,0));c,s=math.cos(a),math.sin(a);rot=np.eye(4);rot[:2,:2]=[[c,-s],[s,c]];result[child]=result[parent]@origin@rot
  return result
 def fingertip_jacobian(self,frames,joint,tip,pad):
  T=frames[self.children[joint]];p=(frames[tip]@pad)[:3]
  return np.cross(T[:3,2],p-T[:3,3])
 def fingertip_force_torques(self,frames,pads,positions,force_n,velocities,caps):
  """Exact same six J-transpose/tilt/damping torques in one NumPy operation."""
  joints=[f'j_dg_{finger}_{joint}' for finger in (1,2,3) for joint in (3,4)]
  transforms=np.asarray([frames[self.children[joint]] for joint in joints])
  points=np.repeat(np.asarray([(frames[f'l_dg_{finger}_tip']@pads[finger-1])[:3] for finger in (1,2,3)]),2,axis=0)
  lever=points-transforms[:,:3,3];axes=transforms[:,:3,2]
  # Forces have only an X component. This is the X component of axis cross lever.
  jacobian_x=axes[:,1]*lever[:,2]-axes[:,2]*lever[:,1]
  forces=np.repeat([-force_n,force_n*.5,force_n*.5],2)
  tilt=np.repeat(np.deg2rad([positions[f'j_dg_{f}_3']+positions[f'j_dg_{f}_4']-95. for f in (1,2,3)]),2)
  return np.clip(jacobian_x*forces-tilt-.003*np.asarray(velocities),-np.asarray(caps),caps)
