"""Track the USV planner's metric path with our SDK base command stream.

Arm/torso remain in the initial ready pose. No Nav2 controller is used.
"""
import argparse,json,time,math
import numpy as np
from PIL import Image
from scipy.ndimage import distance_transform_edt
from tools.context import RUNTIME_DIR
from tools.scene import snapshot
from tools.usv_global_path import plan,MAP,grid,RES
from tools.visual_mobile_workspace import config
from rby1_mobile_manipulation.adapters.sdk import LocalSdk
from rby1_mobile_manipulation.models import ControlCommand
from rby1_mobile_manipulation.runtime import command_lock,atomic_json

def wrap(a):return math.atan2(math.sin(a),math.cos(a))

def main():
 p=argparse.ArgumentParser();p.add_argument('--goal',nargs=2,type=float,required=True);a=p.parse_args()
 out=RUNTIME_DIR/'global_follow';out.mkdir(exist_ok=True);stop=out/'stop';stop.unlink(missing_ok=True)
 cfg,_,_=config();cfg.update(max_joint_speed_rad_s=.8,max_joint_acceleration_rad_s2=1.5,sdk_send_period_s=.02,sdk_command_lease_s=.5,sdk_control_hold_time_s=.4,base_command_acceleration_m_s2=.25,base_command_yaw_acceleration_rad_s2=.5)
 image=np.array(Image.open(MAP/'pantry_map.png').convert('L'));clear=distance_transform_edt(image==254)*RES
 sdk=None;result={'passed':False,'phase':'RUNNING'};atomic_json(out/'result.json',result);start=time.monotonic()
 with command_lock():
  try:
   scene=snapshot();B=np.array(scene['world_transforms']['base']);route=plan(B[:2,3].tolist(),a.goal)
   if not route['success']:raise RuntimeError(route)
   if np.linalg.norm(B[:2,3]-a.goal)<.04:
    result.update(passed=True,phase='ALREADY_AT_GOAL',settled_goal_error_m=float(np.linalg.norm(B[:2,3]-a.goal)),path=route);return
   atomic_json(RUNTIME_DIR/'usv_global/navigation_path.json',route)
   points=np.array(route['waypoints_world']);segments=np.diff(points,axis=0);lengths=np.linalg.norm(segments,axis=1);cum=np.r_[0,np.cumsum(lengths)];total=cum[-1]
   sdk=LocalSdk(cfg);q0=np.array(sdk.initial.position);ai=list(sdk.model.right_arm_idx);ti=list(sdk.model.torso_idx);sdk.start();sdk.send(ControlCommand(q0[ai],q0[ti],0.,0.,{}));progress=0.;v=0.;w=0.;last=time.monotonic();last_sim=None;stable=0;minclear=100.;maxcross=0.;last_progress=time.monotonic();old_progress=0.;arrived=False
   with (out/'history.jsonl').open('w') as hist:
    while not stop.exists():
     scene=snapshot()
     if scene['simulation_time_s']==last_sim:time.sleep(.01);continue
     last_sim=scene['simulation_time_s'];now=time.monotonic();dt=min(.1,now-last);last=now
     B=np.array(scene['world_transforms']['base']);xy=B[:2,3];yaw=math.atan2(B[1,0],B[0,0])
     candidates=[]
     for i,(x,d,l) in enumerate(zip(points[:-1],segments,lengths)):
      u=float(np.clip(np.dot(xy-x,d)/(l*l),0,1));s=cum[i]+u*l
      if progress-.1<=s<=progress+.6:candidates.append((np.linalg.norm(xy-(x+u*d)),s))
     if not candidates:raise RuntimeError('Lost route projection')
     cross,s=min(candidates);progress=max(progress,s);maxcross=max(maxcross,float(cross));remaining=total-progress;distance=np.linalg.norm(xy-points[-1]);look=min(total,progress+.35);idx=min(len(lengths)-1,np.searchsorted(cum,look,side='right')-1);target=points[idx]+segments[idx]*((look-cum[idx])/lengths[idx]);error=wrap(math.atan2(*(target-xy)[::-1])-yaw)
     col,row=grid(xy,len(image));c=float(clear[row,col]) if 0<=row<len(image) and 0<=col<image.shape[1] else 0.;minclear=min(minclear,c)
     if c<.35 or cross>.35:raise RuntimeError(f'Path clearance/cross-track guard {c}, {cross}')
     desired_v=min(.20,.6*distance,math.sqrt(max(0.,2*.2*remaining)))*max(0.,math.cos(error))**6
     desired_w=float(np.clip(2*desired_v*math.sin(error)/.35,-.45,.45))
     if abs(error)>.40:desired_v=0.;desired_w=float(np.clip(1.3*error,-.45,.45))
     if distance<.04:arrived=True
     if arrived:desired_v=desired_w=0.;stable+=1
     else:stable=0
     v+=float(np.clip(desired_v-v,-.25*dt,.25*dt));w+=float(np.clip(desired_w-w,-.5*dt,.5*dt))
     sdk.send(ControlCommand(q0[ai],q0[ti],v,w,{}))
     record=dict(wall_time_unix=time.time(),simulation_time_s=last_sim,xy_world=xy.tolist(),yaw_rad=yaw,progress_m=float(progress),remaining_m=float(remaining),goal_error_m=float(distance),cross_track_m=float(cross),clearance_m=c,vx=v,wz=w)
     atomic_json(out/'status.json',record);hist.write(json.dumps(record)+'\n');hist.flush()
     if stable>=30 and abs(v)<.005 and abs(w)<.005:result.update(passed=True,final=record);break
     if progress>old_progress+.03:old_progress=progress;last_progress=now
     if now-last_progress>30 or now-start>240:raise RuntimeError('Navigation progress timeout')
     time.sleep(.02)
   result.update(minimum_measured_clearance_m=minclear,max_cross_track_m=maxcross,path=route,elapsed_wall_s=time.monotonic()-start)
  except Exception as e:result.update(error=str(e),phase='FAILED');raise
  finally:
   if sdk:
    sdk.close()
    if result.get('passed'):
     final_scene=snapshot();end=np.array(final_scene['world_transforms']['base']);result['settled_goal_error_m']=float(np.linalg.norm(end[:2,3]-a.goal));result['final_base_world']=end.tolist();result['passed']=result['settled_goal_error_m']<.08;result['phase']='SUCCEEDED' if result['passed'] else 'FINAL_ERROR'
   atomic_json(out/'result.json',result)
if __name__=='__main__':main()
