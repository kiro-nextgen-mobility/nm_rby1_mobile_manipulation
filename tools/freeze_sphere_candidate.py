"""Freeze an orange sphere candidate from the fixed table RGB-D camera only."""
import argparse,hashlib,json,time,os
from pathlib import Path
import cv2,numpy as np,torch
from scipy.optimize import least_squares
from ultralytics import YOLOE
from tools.two_camera_detection import read_camera
ROOT=Path(__file__).resolve().parents[1]
def main():
 parser=argparse.ArgumentParser();parser.add_argument('--output',type=Path,default=ROOT/'verification/orange_grasp_20261023');args=parser.parse_args();out=args.output.resolve();out.mkdir(parents=True,exist_ok=True);torch.set_num_threads(4)
 model_dir=ROOT/'runtime/perception/yoloe11s';os.chdir(model_dir);model=YOLOE(str(model_dir/'yoloe-11s-seg.pt'));model.set_classes(['orange'],model.get_text_pe(['orange']));samples=[];previous=None;deadline=time.monotonic()+60
 while time.monotonic()<deadline:
  rgb,meta=read_camera(1)
  if meta['wall_time_unix']==previous:time.sleep(.05);continue
  previous=meta['wall_time_unix'];result=model.predict(rgb[:,:,::-1].copy(),imgsz=960,conf=.15,device=0,verbose=False)[0]
  cv2.imwrite(str(out/'camera_raw.jpg'),rgb[:,:,::-1])
  depth=meta['_depth'];k=np.asarray(meta['intrinsics']);T=np.asarray(meta['world_from_camera_usd']);vv,uu=np.indices(depth.shape);cx=(uu-k[0,2])*depth/k[0,0];cy=-(vv-k[1,2])*depth/k[1,1];wz=T[2,0]*cx+T[2,1]*cy-T[2,2]*depth+T[2,3]
  valid=np.isfinite(wz)&np.isfinite(depth)&(depth>.03)&(depth<20);heights=wz[valid&(wz>.3)&(wz<1.4)];counts,edges=np.histogram(heights,bins=np.arange(.3,1.41,.01));peak=edges[np.argmax(counts)]+.005;table_z=float(np.median(heights[np.abs(heights-peak)<.01]))
  hsv=cv2.cvtColor(rgb,cv2.COLOR_RGB2HSV);region=valid&(wz>table_z+.02)&(wz<table_z+.18)&(hsv[:,:,0]>=5)&(hsv[:,:,0]<23)&(hsv[:,:,1]>100)&(hsv[:,:,2]>60)
  count,labels,stats,_=cv2.connectedComponentsWithStats(region.astype('uint8'))
  ids=[i for i in range(1,count) if 200<stats[i,cv2.CC_STAT_AREA]<3000 and 15<stats[i,cv2.CC_STAT_WIDTH]<80 and 15<stats[i,cv2.CC_STAT_HEIGHT]<80]
  if not ids:
   print('No compact orange region',table_z,stats[1:].tolist(),flush=True);continue
  selected=max(ids,key=lambda i:stats[i,cv2.CC_STAT_AREA]);mask=labels==selected;mask=cv2.erode(mask.astype('uint8'),np.ones((3,3),np.uint8)).astype(bool)
  panel=rgb[:,:,::-1].copy();panel[mask]=(panel[mask]*.5+np.array([0,255,0])*.5).astype('uint8');cv2.imwrite(str(out/'camera_mask.jpg'),panel)
  depth=meta['_depth'];v,u=np.nonzero(mask&np.isfinite(depth)&(depth>.03)&(depth<20));z=depth[v,u];k=np.asarray(meta['intrinsics']);T=np.asarray(meta['world_from_camera_usd']);p=np.column_stack(((u-k[0,2])*z/k[0,0],-(v-k[1,2])*z/k[1,1],-z))@T[:3,:3].T+T[:3,3]
  if len(p)<100:continue
  origin=np.median(p,axis=0);points=p-origin;A=np.c_[2*points,np.ones(len(points))];b=np.sum(points**2,axis=1);initial=np.linalg.lstsq(A,b,rcond=None)[0];radius=np.sqrt(max(.000225,initial[3]+initial[:3]@initial[:3]));seed=np.r_[np.clip(initial[:3],-.099,.099),np.clip(radius,.016,.079)]
  sol=least_squares(lambda x:np.linalg.norm(points-x[:3],axis=1)-x[3],seed,bounds=([-.1,-.1,-.1,.015],[.1,.1,.1,.08]),loss='soft_l1',f_scale=.002);rms=float(np.sqrt(np.mean(sol.fun**2)))
  print('sphere fit',rms,sol.x.tolist(),flush=True)
  if rms>.006:continue
  samples.append(dict(center=(origin+sol.x[:3]).tolist(),radius=float(sol.x[3]),rms=rms,frame_time=previous,confidence=None,segmentation='RGB orange hue + observed table-plane height, connected component',points=len(points)));panel=rgb[:,:,::-1].copy();panel[mask]=(panel[mask]*.5+np.array([0,255,0])*.5).astype('uint8');cv2.imwrite(str(out/'camera_orange.jpg'),panel);print(samples[-1],flush=True)
  with (out/'observations.jsonl').open('a') as trace:trace.write(json.dumps(samples[-1])+'\n')
  samples=samples[-8:]
  if len(samples)==8:
   centers=np.array([s['center'] for s in samples]);center=np.median(centers,axis=0)
   if np.max(np.linalg.norm(centers-center,axis=1))<=.005:break
 if len(samples)<8:raise RuntimeError('Eight stable camera sphere fits not obtained')
 centers=np.array([s['center'] for s in samples]);center=np.median(centers,axis=0);spread=float(np.max(np.linalg.norm(centers-center,axis=1)))
 if spread>.005:raise RuntimeError('Orange localization unstable')
 old=json.loads((ROOT/'runtime/perception/frozen_topdown/current.json').read_text());grasp=np.array(old['grasp_pose_world']);grasp[:3,3]=center;pre=grasp.copy();pre[2,3]+=.15
 payload=dict(phase='FROZEN',frame_id='world',tool_frame='right_grasp_tcp',object_id='orange',object_query='orange',source_camera='table1',provider='camera_rgbd_color_height_segmentation_sphere_fit',frozen_at_wall_time=time.time(),grasp_pose_world=grasp.tolist(),pregrasp_pose_world=pre.tolist(),fitted_radius_m=float(np.median([s['radius'] for s in samples])),observations=samples,center_max_deviation_m=spread,uses_simulator_object_poses=False,orientation_convention='Top-down, preserve previously verified natural wrist yaw; sphere yaw is unconstrained',scope='One frozen geometric candidate; physical success requires separate verification');payload['id']=hashlib.sha256(json.dumps(payload,sort_keys=True).encode()).hexdigest()[:16];(out/'candidate.json').write_text(json.dumps(payload,indent=2));print('FROZEN',payload['id'],center.tolist(),flush=True)
if __name__=='__main__':main()
