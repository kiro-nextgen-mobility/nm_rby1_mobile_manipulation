"""Resume a held can: retract the previous lean, then place with torso yaw/Z only."""
import argparse,json,time,math
import numpy as np
from scipy.optimize import least_squares
from tools.physical_pick_place import Manipulator
from tools.context import PROJECT_ROOT,CONFIG_DIR,RUNTIME_DIR
from tools.pose_goal import measured_controlled_tool
from tools.scene import snapshot
from tools.gripper import state as hand_state,command as hand_command
from rby1_mobile_manipulation.runtime import command_lock,atomic_json

def body(m,q):
 m.ds.set_q(q);m.d.compute_forward_kinematics(m.ds);return np.array(m.d.compute_transformation(m.ds,0,2))

def place_endpoint(m,xyz,seed):
 ix=m.ai if getattr(m,'fixed_place_torso',False) else m.ix
 goal=(np.linalg.inv(m.B)@np.r_[xyz,1])[:3];q=seed.copy();ready=json.loads((CONFIG_DIR/'default_pose.json').read_text());qr=q.copy();qr[m.ti]=np.deg2rad(ready['torso_deg']);ref=body(m,qr);initial=q[ix].copy()
 def residual(x):
  q[ix]=x;m.ds.set_q(q);m.d.compute_forward_kinematics(m.ds);a=np.array(m.d.compute_transformation(m.ds,0,1))@m.tool;b=np.array(m.d.compute_transformation(m.ds,0,2))
  height_cost=[] if not hasattr(m,'place_torso_height_m') else [2*(b[2,3]-m.place_torso_height_m)]
  return np.r_[height_cost,8*(a[:3,3]-goal),20*(b[:2,3]-ref[:2,3]),5*b[:2,2],5*max(0.,math.cos(math.radians(15))+a[2,2]),.0002*(x-initial),5*max(0.,1.05-b[2,3]),5*max(0.,b[2,3]-1.3)]
 lower=m.lo[ix].copy()+.03;upper=m.hi[ix].copy()-.03
 if ix==m.ix and hasattr(m,'torso_posture_limits_deg'):
  limits=np.deg2rad(m.torso_posture_limits_deg);lower[:len(m.ti)]=np.maximum(lower[:len(m.ti)],-limits);upper[:len(m.ti)]=np.minimum(upper[:len(m.ti)],limits)
 if getattr(m,'place_z_only',False) and ix==m.ix:
  lower[len(m.ti)-1]=initial[len(m.ti)-1]-1e-7;upper[len(m.ti)-1]=initial[len(m.ti)-1]+1e-7
 epsilon=np.minimum(1e-4,(upper-lower)/4)
 sol=least_squares(residual,np.clip(initial,lower+epsilon,upper-epsilon),bounds=(lower,upper),max_nfev=700);residual(sol.x);q[ix]=sol.x;a=np.array(m.d.compute_transformation(m.ds,0,1))@m.tool;b=np.array(m.d.compute_transformation(m.ds,0,2));pe=np.linalg.norm(a[:3,3]-goal);tilt=math.degrees(math.acos(float(np.clip(-a[2,2],-1,1))))
 if pe>.002 or np.linalg.norm(b[:2,3]-ref[:2,3])>.002 or tilt>15.1:raise RuntimeError(f'Free-yaw 15deg place endpoint failed: {pe:.4f}m, {tilt:.2f}deg')
 return q.copy(),m.B@a

def plan(m,box):
 initial=measured_controlled_tool(snapshot());initial_q=m.q.copy();b0=body(m,initial_q);ready=json.loads((CONFIG_DIR/'default_pose.json').read_text());qr=initial_q.copy();qr[m.ti]=np.deg2rad(ready['torso_deg']);ref=body(m,qr)
 retract=initial.copy();retract[:3,3]=(m.B@np.array([.44,-.04,1.06,1.]))[:3];q=initial_q.copy();recover=[]
 for alpha in np.linspace(0,1,51)[1:]:
  T=initial.copy();T[:3,3]=(1-alpha)*initial[:3,3]+alpha*retract[:3,3];xy=(1-alpha)*b0[:2,3]+alpha*ref[:2,3];qn=m.solve(T,q,body_xy=xy)
  if np.max(abs(qn[m.ix]-q[m.ix]))>.22:raise RuntimeError('Recovery branch discontinuity')
  recover.append(qn);q=qn
 corners=np.array(box['outer_rim_corners_xy_world_m']);minimum=corners.min(0)+.075;maximum=corners.max(0)-.075;xy=np.clip(m.B[:2,3],minimum,maximum);xyz=np.r_[xy,box['opening_height_world_m']+.08];qend,end=place_endpoint(m,xyz,q);above=end.copy();above[2,3]=box['opening_height_world_m']+.13
 transfer=m.cartesian(retract,above,q);lower=m.cartesian(above,end,transfer[-1]);retreat=end.copy();retreat[:3,3]=(m.B@np.array([.5,-.05,1.08,1.]))[:3];back=m.cartesian(end,retreat,lower[-1]);phases=[('RECOVER_INITIAL_LEAN',recover),('TRANSFER_YAW_Z',transfer),('LOWER_YAW_Z',lower),('RETREAT_YAW_Z',back)]
 # Check the actual interpolated joint curves, not just the IK sample poses.
 rows=[];previous=initial_q
 for name,points in phases:
  for target in points:
   for alpha in np.linspace(0,1,6):
    qt=(1-alpha)*previous+alpha*target;b=body(m,qt);err=float(np.linalg.norm(b[:2,3]-ref[:2,3]));angle=math.degrees(math.acos(float(np.clip(b[2,2],-1,1))))
    if name!='RECOVER_INITIAL_LEAN' and (err>.004 or angle>1.2):raise RuntimeError('Interpolated torso XY/level constraint failed')
    rows.append(dict(phase=name,torso_xy_error_m=err,torso_height_m=float(b[2,3]),torso_yaw_deg=math.degrees(math.atan2(b[1,0],b[0,0]))))
   previous=target
 return phases,dict(release_pose_world=end.tolist(),placement_xy_world_m=xy.tolist(),torso_reference_xy_m=ref[:2,3].tolist(),interpolation_checks=rows,phases={name:[q.tolist() for q in points] for name,points in phases},scope='Kinematic continuity and torso constraints checked; furniture contacts monitored during execution, not full arm collision planning')

def main():
 p=argparse.ArgumentParser();p.add_argument('--name',required=True);p.add_argument('--execute',action='store_true');a=p.parse_args();out=PROJECT_ROOT/'verification/pick_place_20261027'/a.name;out.mkdir(parents=True,exist_ok=True);d=json.loads((PROJECT_ROOT/'verification/pick_place_20261027/detection_yellow/latest.json').read_text());box=d['matches']['place'][0]['container_geometry'];m=Manipulator(out,start_stream=False)
 try:
  phases,report=plan(m,box);atomic_json(out/'plan.json',report);print('PLAN_OK',flush=True)
  if not a.execute:return
  with command_lock():
   (RUNTIME_DIR/'stop_pick_place').unlink(missing_ok=True);g=hand_state();right=next(h for h in g['hands'] if h['side']=='right')
   if right['command']!='grasp_force':raise RuntimeError('Expected held can force grasp')
   tcp=measured_controlled_tool(snapshot());m.offset=m.obj()-tcp[:3,3];m.grasp_relative=tcp[:3,:3].T@m.offset;m.loaded=True;m.sdk.start();m.send(m.q)
   try:
    for name,points in phases:
     m.execute(points,name)
     if name=='RECOVER_INITIAL_LEAN':m.torso_xy_reference=np.array(report['torso_reference_xy_m'])
     if name=='LOWER_YAW_Z':
      m.loaded=False;m.phase='RELEASE';hand_command('open');m.wait(3.)
    m.wait(2.);can=m.obj();corners=np.array(box['outer_rim_corners_xy_world_m']);inside=bool(np.all(can[:2]>corners.min(0)+.02) and np.all(can[:2]<corners.max(0)-.02) and .76<can[2]<box['opening_height_world_m']);result=dict(passed=inside,can_world_m=can.tolist(),inside_box=inside,object_attachment=False,continuous_final_hold=True);atomic_json(out/'result.json',result);print(json.dumps(result),flush=True);m.phase='HOLD'
    while not (RUNTIME_DIR/'stop_pick_place').exists():m.wait(.3)
   except Exception as exc:
    atomic_json(out/'result.json',dict(passed=False,error=str(exc),safe_hold=True));print('FAULT_HOLD: '+str(exc),flush=True)
    while not (RUNTIME_DIR/'stop_pick_place').exists():m.fault_hold();time.sleep(.03)
 finally:m.close()
if __name__=='__main__':main()
