"""Base-only table1 docking, reverse departure, transit, table2 docking; persistent hold."""
import argparse,json,time,math,shutil
from pathlib import Path
import numpy as np
from PIL import Image
from scipy.ndimage import distance_transform_edt
from tools.context import CONFIG_DIR,RUNTIME_DIR,PROJECT_ROOT
from tools.usv_global_path import plan,MAP,RES,grid,OUT
from tools.scene import snapshot
from tools.directional_route import route as directional_route
from tools.visual_mobile_workspace import config
from rby1_mobile_manipulation.adapters.sdk import LocalSdk
from rby1_mobile_manipulation.models import ControlCommand
from rby1_mobile_manipulation.runtime import command_lock,atomic_json

def wrap(x):return math.atan2(math.sin(x),math.cos(x))
class PathGuide:
 def __init__(self,points):
  self.p=np.array(points);self.seg=np.diff(self.p,axis=0);self.length=np.linalg.norm(self.seg,axis=1);self.cum=np.r_[0,np.cumsum(self.length)];self.progress=0.
 def step(self,xy,yaw,cfg):
  candidates=[]
  for i,(p,d,l) in enumerate(zip(self.p[:-1],self.seg,self.length)):
   if l<1e-8:continue
   u=float(np.clip(np.dot(xy-p,d)/(l*l),0,1));s=self.cum[i]+u*l
   if self.progress-.1<=s<=self.progress+.8:candidates.append((float(np.linalg.norm(xy-p-u*d)),s))
  if not candidates:raise RuntimeError('Route projection lost')
  cross,s=min(candidates);self.progress=max(self.progress,s);look=min(self.cum[-1],self.progress+cfg['lookahead_m']);i=min(len(self.seg)-1,np.searchsorted(self.cum,look,side='right')-1);aim=self.p[i]+self.seg[i]*(look-self.cum[i])/max(self.length[i],1e-8);angle=wrap(math.atan2(*(aim-xy)[::-1])-yaw);distance=float(np.linalg.norm(xy-self.p[-1]))
  # Continuous heading-dependent speed: no turn/drive switch at 0.45 rad.
  # Large forward-facing errors still make progress along an arc; targets
  # behind the axle require rotation before forward motion is possible.
  v=min(cfg['max_speed_m_s'],.8*distance)*max(0.,math.cos(angle))**2/(1.+abs(angle))
  w=float(np.clip(2*v*math.sin(angle)/cfg['lookahead_m'] if cfg.get('curvature_tracking',False) else 1.5*angle,-cfg['max_yaw_rate_rad_s'],cfg['max_yaw_rate_rad_s']))
  if cross>.20:raise RuntimeError(f'Route cross-track {cross:.3f}m')
  return v,w,distance,cross

def main():
 parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--name',default='run1');parser.add_argument('--initial-station',choices=['table1','table2']);parser.add_argument('--finish-station',choices=['table1','table2'],default='table2');args=parser.parse_args();nav=json.loads((CONFIG_DIR/'base_navigation.json').read_text());out=PROJECT_ROOT/'verification/table_transfer_20261027'/args.name;out.mkdir(parents=True,exist_ok=True);control=RUNTIME_DIR/'table_transfer';control.mkdir(exist_ok=True);stop=control/'stop';stop.unlink(missing_ok=True)
 cfg,_,_=config();cfg.update(max_joint_speed_rad_s=.8,max_joint_acceleration_rad_s2=1.5,sdk_send_period_s=.02,sdk_command_lease_s=.5,sdk_control_hold_time_s=.4,base_command_acceleration_m_s2=.25,base_command_yaw_acceleration_rad_s2=.6)
 a=np.array(Image.open(MAP/'pantry_map.png').convert('L'));D=distance_transform_edt(a==254)*RES;bounds=np.array(nav['base_footprint_bounds_m']);body_points=np.array([[x,y] for x in np.linspace(bounds[0,0],bounds[1,0],28) for y in np.linspace(bounds[0,1],bounds[1,1],25)]);sdk=None;records=[];result={'passed':False,'scope':'Base-only ready-pose two-table transfer; no pick, carrying or place test'};phase='START';phase_start=time.monotonic();start=phase_start
 with command_lock():
  try:
   sdk=LocalSdk(cfg);q0=np.array(sdk.initial.position);ai=list(sdk.model.right_arm_idx);ti=list(sdk.model.torso_idx);ready=json.loads((CONFIG_DIR/'default_pose.json').read_text())
   for group in ('torso','right_arm','left_arm'):
    if np.max(np.abs(q0[list(getattr(sdk.model,group+'_idx'))]-np.deg2rad(ready[group+'_deg'])))>math.radians(3):raise RuntimeError('Apply the verified ready pose before base-only navigation')
   sdk.start();sdk.send(ControlCommand(q0[ai],q0[ti],0.,0.,{}));v=w=0.;last_sim=None;guide=None;stable=0;dwell_start=None;station_errors={};route_index=0
   def set_phase(name):
    nonlocal phase,phase_start,stable,dwell_start
    phase=name;phase_start=time.monotonic();stable=0;dwell_start=None;print(name,flush=True)
   def make_route(xy,goal,label):
    nonlocal route_index
    sdk.send(ControlCommand(q0[ai],q0[ti],0.,0.,{}))
    route_index+=1;destination=np.array(goal[:2])+np.array([math.cos(goal[2]),math.sin(goal[2])])*nav['drive_axle_offset_base_m'][0];r=plan(xy.tolist(),destination.tolist(),clearance=nav['minimum_clearance_m'],inflation_radius=nav['inflation_radius_m'],cost_weight=nav['inflation_cost_weight'])
    if not r['success']:raise RuntimeError(f'{label} planner failed: {r}')
    def clearance(point):
     c,row=grid(point,len(a));return float(D[row,c]) if 0<=row<len(a) and 0<=c<a.shape[1] else 0.
    forward=np.array([math.cos(goal[2]),math.sin(goal[2])]);entry_distance=.75 if label=='to_table2' else .35;entry=destination-entry_distance*forward
    approach=plan(xy.tolist(),entry.tolist(),clearance=nav['minimum_clearance_m'],inflation_radius=nav['inflation_radius_m'],cost_weight=nav['inflation_cost_weight'])
    if not approach['success']:raise RuntimeError('Approach entry planner failed')
    coarse=np.array(approach['waypoints_world']);initial=coarse[min(1,len(coarse)-1)]-xy;heading=math.atan2(initial[1],initial[0])
    points=directional_route(xy,heading,entry,goal[2],clearance,nav['minimum_clearance_m']+.05)
    straight=np.linspace(entry,destination,66)[1:]
    if any(clearance(p)<nav['minimum_clearance_m'] for p in straight):raise RuntimeError('Directional entry straight lacks transit clearance')
    points=np.vstack((points,straight)).tolist()
    r['original_waypoints_world']=r['waypoints_world'];r['waypoints_world']=points;r['goal_heading_rad']=goal[2];r['directional_search_clearance_m']=nav['minimum_clearance_m']+.05;r['directional_length_m']=float(np.linalg.norm(np.diff(points,axis=0),axis=1).sum());r['directional_minimum_clearance_m']=min(map(clearance,points))
    # The guide looks through the gate into the straight docking corridor.
    # This extension is checked with the oriented footprint during execution;
    # only the directional transit prefix uses the conservative hard circle.
    work=np.array(nav['stations'][label.removeprefix('to_')]['work_pose']);end=work[:2]+np.array([math.cos(work[2]),math.sin(work[2])])*nav['drive_axle_offset_base_m'][0]
    extension=np.linspace(destination,end,40)[1:];guide_points=np.vstack((points,extension))
    image=out/f'{label}_navigation.png';shutil.copy2(OUT/'navigation.png',image);r['navigation_image']=str(image);r['tracking_reference']=nav['tracking_reference'];r['reference_offset_base_m']=nav['drive_axle_offset_base_m'];atomic_json(out/f'{label}_route.json',r);atomic_json(RUNTIME_DIR/'usv_global/navigation_path.json',r);g=PathGuide(guide_points);g.gate_s=float(np.linalg.norm(np.diff(points,axis=0),axis=1).sum());return g
   def reference(B):return B[:2,3]+B[:2,:2]@np.array(nav['drive_axle_offset_base_m'])
   s=snapshot();B=np.array(s['world_transforms']['base'])
   if args.initial_station:set_phase('DEPART_'+args.initial_station.upper())
   else:guide=make_route(reference(B),nav['stations']['table1']['gate_pose'],'to_table1');set_phase('TRANSIT_TABLE1')
   with (out/'history.jsonl').open('w') as log:
    while not stop.exists():
     s=snapshot();sim=s['simulation_time_s']
     if sim==last_sim:time.sleep(.01);continue
     dt=.05 if last_sim is None else min(.1,max(.001,sim-last_sim));last_sim=sim;B=np.array(s['world_transforms']['base']);xy=B[:2,3];yaw=math.atan2(B[1,0],B[0,0]);q=np.array(sdk.state().position);joint_error=float(np.max(np.abs(q-q0)[ai+ti+list(sdk.model.left_arm_idx)]));col,row=grid(xy,len(a));clear=float(D[row,col]) if 0<=row<len(a) and 0<=col<a.shape[1] else 0.
     if joint_error>math.radians(3) or abs(B[2,3])>.03 or B[2,2]<.98:raise RuntimeError('Ready pose/base stability guard')
     axle=reference(B);ac,ar=grid(axle,len(a));axle_clear=float(D[ar,ac]) if 0<=ar<len(a) and 0<=ac<a.shape[1] else 0.
     # Check the oriented base/wheel bounding rectangle, including its interior.
     footprint=body_points@B[:2,:2].T+xy
     for point in footprint:
      fc,fr=grid(point,len(a))
      if not (0<=fr<len(a) and 0<=fc<a.shape[1]) or a[fr,fc]!=254:raise RuntimeError('Oriented base footprint overlaps occupied/unknown map')
     local=phase.startswith(('DOCK','DEPART','DWELL_TABLE','HOLD'));minimum=nav['docking_minimum_clearance_m'] if local else nav['minimum_clearance_m']-.02
     actual_clear=clear if local else axle_clear
     if actual_clear<minimum-1e-6:raise RuntimeError(f'Map clearance guard {actual_clear:.3f} < {minimum:.3f}')
     desired_v=desired_w=0.;distance=cross=0.;target_station='table2' if 'TABLE2' in phase or phase=='HOLD' else 'table1';station=nav['stations'][target_station];gate=np.array(station['gate_pose']);work=np.array(station['work_pose']);next_phase=None
     if phase.startswith('TRANSIT'):
      desired_v,desired_w,distance,cross=guide.step(reference(B),yaw,nav)
      forward=np.array([math.cos(gate[2]),math.sin(gate[2])]);side=np.array([-forward[1],forward[0]]);delta=xy-gate[:2];along=float(delta@forward);lateral=float(delta@side);heading_error=wrap(gate[2]-yaw)
      # Match docking speed before the gate, without a zero-velocity phase.
      desired_v=min(desired_v,.12+.13*float(np.clip((np.linalg.norm(delta)-.25)/.5,0,1)))
      if along>=-.02 and float(np.linalg.norm(delta))<.2 and guide.progress>=guide.gate_s-.1:
       if abs(lateral)>.045 or abs(heading_error)>.12:raise RuntimeError('Directional gate alignment guard')
       next_phase='DOCK_'+target_station.upper()
     elif phase.startswith(('DOCK','DEPART')):
      target=gate if phase.startswith('DEPART') else work;forward=np.array([math.cos(target[2]),math.sin(target[2])]);side=np.array([-forward[1],forward[0]]);delta=target[:2]-xy;along=float(delta@forward);cross=float(delta@side);error=wrap(target[2]-yaw);distance=float(np.linalg.norm(delta));direction=-1 if phase.startswith('DEPART') else 1
      if abs(cross)>.045 or abs(error)>.15:raise RuntimeError('Straight docking/departure corridor guard')
      desired_v=direction*min(.12,.8*abs(along)) if direction*along>0 else 0.;desired_w=float(np.clip(1.8*error+direction*1.5*cross,-.15,.15))
      stable=stable+1 if abs(along)<.015 and abs(cross)<.025 and abs(error)<.025 else 0
      if stable>=8 and abs(v)<.006:
       if phase.startswith('DEPART'):
        destination='table1' if target_station=='table2' else 'table2';guide=make_route(reference(B),nav['stations'][destination]['gate_pose'],'to_'+destination);next_phase='TRANSIT_'+destination.upper()
       else:
        station_errors[target_station]={'position_error_m':distance,'yaw_error_deg':math.degrees(abs(error)),'base_xy':xy.tolist(),'map_clearance_m':clear};next_phase='DWELL_'+target_station.upper();print(json.dumps(station_errors[target_station]),flush=True)
     elif phase.startswith('DWELL'):
      if dwell_start is None:dwell_start=sim
      if sim-dwell_start>=2:
       if target_station!=args.finish_station:next_phase='DEPART_'+target_station.upper()
       else:
        result.update(passed=True,stations=station_errors,minimum_transit_clearance_m=min(r['clearance_m'] for r in records if r['phase'].startswith(('TRANSIT','ALIGN'))),minimum_docking_clearance_m=min(r['clearance_m'] for r in records if r['phase'].startswith(('DOCK','DEPART'))),max_ready_pose_error_deg=max(r['ready_pose_error_deg'] for r in records),elapsed_wall_s=time.monotonic()-start,continuous_final_hold=True,config=nav);atomic_json(out/'result.json',result);next_phase='HOLD';print(json.dumps(result),flush=True)
     v+=float(np.clip(desired_v-v,-nav['acceleration_m_s2']*dt,nav['acceleration_m_s2']*dt));w+=float(np.clip(desired_w-w,-nav['yaw_acceleration_rad_s2']*dt,nav['yaw_acceleration_rad_s2']*dt));sdk.send(ControlCommand(q0[ai],q0[ti],v,w,{}));record=dict(phase=phase,simulation_time_s=sim,wall_time_unix=time.time(),xy_world=xy.tolist(),yaw_rad=yaw,vx=v,wz=w,clearance_m=actual_clear,base_origin_clearance_m=clear,axle_clearance_m=axle_clear,axle_xy_world=axle.tolist(),goal_error_m=distance,cross_track_m=cross,ready_pose_error_deg=math.degrees(joint_error));records.append(record);log.write(json.dumps(record)+'\n');log.flush();atomic_json(control/'status.json',record)
     if next_phase:set_phase(next_phase)
     if phase!='HOLD' and time.monotonic()-phase_start>150:raise RuntimeError(f'{phase} phase timeout')
     time.sleep(.02)
  except Exception as exc:result.update(passed=False,error=str(exc),failed_phase=phase);atomic_json(out/'result.json',result);raise
  finally:
   if sdk:sdk.close()
   atomic_json(out/'stopped.json',{'wall_time_unix':time.time()})
if __name__=='__main__':main()

class SignedPathGuide:
 """Track reverse/forward arcs without a separate stationary turning phase."""
 def __init__(self,points,gears):
  points=np.asarray(points);gears=np.asarray(gears);change=np.r_[1,np.flatnonzero(gears[1:]!=gears[:-1])+1,len(points)];self.parts=[];self.offsets=[];offset=0.
  for a,b in zip(change[:-1],change[1:]):
   p=points[max(0,a-1):b]
   if len(p)<2:continue
   guide=PathGuide(p);self.parts.append((int(gears[a]),guide));self.offsets.append(offset);offset+=guide.cum[-1]
  if not self.parts:raise RuntimeError('Empty signed navigation path')
  self.index=0;self.progress=0.;self.gate_s=offset
 def step(self,xy,yaw,cfg):
  gear,guide=self.parts[self.index];v,w,distance,cross=guide.step(xy,wrap(yaw+(math.pi if gear<0 else 0)),dict(cfg,curvature_tracking=True));self.progress=self.offsets[self.index]+guide.progress
  if self.index<len(self.parts)-1 and distance<.025 and guide.progress>guide.cum[-1]-.04:
   self.index+=1;return self.step(xy,yaw,cfg)
  return gear*v,w,distance,cross
