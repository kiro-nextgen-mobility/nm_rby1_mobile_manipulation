"""Finite two-table transfer on the existing path guide, using the caller SDK.
The carry joint target and physical grip stay active throughout departure/transit/dock.
"""
import json,time,math,shutil
import copy
from concurrent.futures import ThreadPoolExecutor
import numpy as np
from PIL import Image
from scipy.ndimage import distance_transform_edt
from tools.context import CONFIG_DIR,RUNTIME_DIR
from tools.table_transfer_trial import PathGuide,SignedPathGuide,wrap
from tools.directional_route import route as directional_route,hybrid_route
from tools.usv_global_path import plan,MAP,RES,ORIGIN,grid
from tools.scene import snapshot
from rby1_mobile_manipulation.models import ControlCommand
from rby1_mobile_manipulation.runtime import atomic_json

def nav2_entry_pose(stations,destination):
 """Leave room for a forward corner turn, then align before the moving gate."""
 entry=np.array(stations[destination]['gate_pose'],float)
 distance=float(stations[destination].get('nav2_entry_distance_m',.35))
 if not math.isfinite(distance) or distance<0:raise ValueError('Nav2 entry distance must be finite and nonnegative')
 entry[:2]-=distance*np.array([math.cos(entry[2]),math.sin(entry[2])])
 return entry

def local_pose_completion(phase,along,cross,heading_error):
 """Arrival accepts its checked work corridor; departure keeps its gate test.

 A differential base cannot remove residual sideways error after braking to
 zero. Ordinary place() refreshes the actual base and solves its world poses.
 """
 if phase not in ('DEPART','DOCK'):raise ValueError('Completion policy is only for local table phases')
 lateral=.045 if phase=='DOCK' else .025;yaw=.030 if phase=='DOCK' else .025
 return dict(ready=bool(abs(along)<.015 and abs(cross)<lateral and abs(heading_error)<yaw),along_tolerance_m=.015,lateral_tolerance_m=lateral,heading_tolerance_rad=yaw,actual_base_place_ik_required=phase=='DOCK')

def dock_is_physically_stopped(completion,measured_v,measured_w):
 """A zero reference does not prove that the native wheels/body have stopped."""
 return bool(completion['ready'] and abs(measured_v)<.005 and abs(measured_w)<.008)

def capture_stopped_work_base(m,out):
 """Capture after zero-command wheel-position recovery, using a motion window.

 Native wheel velocity can be briefly zero before its integrated position
 target finishes recovering. A single low-velocity sample misses that tail.
 """
 first=snapshot();started=time.monotonic();rows=[];window=[]
 minimum=m.speed_profile.get('base_stop_settle_min_s',.8)
 stable_window=m.speed_profile.get('base_stop_stable_window_s',.3)
 try:
  while True:
   s=m.check();m.sdk.send(ControlCommand(m.q[m.ai],m.q[m.ti],0.,0.,{}));B=np.asarray(s['world_transforms']['base']);sim=s['simulation_time_s']
   yaw=math.atan2(B[1,0],B[0,0]);row=dict(simulation_time_s=sim,wall_time_unix=time.time(),xy=B[:2,3].tolist(),yaw=yaw)
   rows.append(row);window.append(row);window=[r for r in window if sim-r['simulation_time_s']<=stable_window+.025]
   if len(window)>1:
    positions=np.asarray([r['xy'] for r in window]);spread=float(np.max(np.linalg.norm(positions-positions[-1],axis=1)))
    yaw_spread=max(abs(wrap(r['yaw']-yaw)) for r in window)
    stable=sim-window[0]['simulation_time_s']>=stable_window-.025 and spread<.0005 and yaw_spread<.001
    if sim-first['simulation_time_s']>=minimum and stable:
     atomic_json(out/'work_stop_settlement.json',dict(passed=True,rows=rows,position_window_spread_m=spread,yaw_window_spread_rad=yaw_spread,elapsed_sim_s=sim-first['simulation_time_s'],elapsed_wall_s=time.monotonic()-started))
     return B
   if sim-first['simulation_time_s']>3.5 or time.monotonic()-started>20.:raise RuntimeError('Native work base did not remain stopped')
   time.sleep(.025)
 except Exception:
  atomic_json(out/'work_stop_settlement.json',dict(passed=False,rows=rows,elapsed_wall_s=time.monotonic()-started));raise

def axle_reference_pose(pose,offset=(.228,0.)):
 """The differential-drive reference is the axle, not the USD base origin."""
 x,y,yaw=map(float,pose);c,s=math.cos(yaw),math.sin(yaw);ox,oy=offset
 return np.array([x+c*ox-s*oy,y+s*ox+c*oy,yaw])

def body_reference_pose(axle,offset=(.228,0.)):
 x,y,yaw=map(float,axle);c,s=math.cos(yaw),math.sin(yaw);ox,oy=offset
 return np.array([x-c*ox+s*oy,y-s*ox-c*oy,yaw])

def axle_turn_path(body_pose,heading,offset=(.228,0.),step_rad=.02):
 """Shortest in-place axle turn, including the asymmetric body-origin arc."""
 start=axle_reference_pose(body_pose,offset);delta=wrap(float(heading)-start[2])
 n=max(1,int(math.ceil(abs(delta)/step_rad)))
 return np.array([body_reference_pose([start[0],start[1],start[2]+a*delta],offset)
                  for a in np.linspace(0.,1.,n+1)])

def braking_twist_path(B,v,w,acceleration,yaw_acceleration,offset=(.228,0.),step_s=.02,latency_s=.10):
 """Predicted stop: bounded command latency then independent twist braking.

 This is the configured kinematic prediction, not a proof of physical motor
 braking under arbitrary slip or disturbances. Actual poses are checked too.
 """
 if not all(math.isfinite(float(x)) for x in (v,w,acceleration,yaw_acceleration,step_s,latency_s)) or min(acceleration,yaw_acceleration,step_s)<=0 or latency_s<0:raise ValueError('Invalid stopping-prediction limits')
 B=np.asarray(B,float);body=[B[0,3],B[1,3],math.atan2(B[1,0],B[0,0])]
 axle=axle_reference_pose(body,offset);v,w=float(v),float(w);points=[body]
 braking_duration=max(abs(v)/acceleration,abs(w)/yaw_acceleration)
 if braking_duration<=1e-9:return np.array(points)
 duration=float(latency_s)+braking_duration
 n=max(1,int(math.ceil(duration/step_s)));dt=duration/n
 for k in range(n):
  braking_time=max(0.,(k+.5)*dt-latency_s)
  vk=math.copysign(max(0.,abs(v)-acceleration*braking_time),v)
  wk=math.copysign(max(0.,abs(w)-yaw_acceleration*braking_time),w)
  if abs(wk)>1e-10:
   next_yaw=axle[2]+wk*dt;axle[0]+=vk/wk*(math.sin(next_yaw)-math.sin(axle[2]));axle[1]-=vk/wk*(math.cos(next_yaw)-math.cos(axle[2]));axle[2]=next_yaw
  else:axle[:2]+=vk*dt*np.array([math.cos(axle[2]),math.sin(axle[2])])
  points.append(body_reference_pose(axle,offset))
 return np.array(points)

def checked_braking_predictions(guard,B,measured,previous,proposed,acceleration,yaw_acceleration,offset=(.228,0.)):
 """Check all three relevant twists before sending the proposed command."""
 result={}
 for label,(v,w) in [('measured_axle',measured),('previous_command',previous),('proposed_command',proposed)]:
  try:result[label]=guard.audit_path(braking_twist_path(B,v,w,acceleration,yaw_acceleration,offset),reference='body',path_kind='braking_prediction',certify_coarse_intervals=True)
  except RuntimeError as exc:raise RuntimeError('Stopping footprint guard ('+label+'): '+str(exc)) from exc
 result['policy']='0.10s constant-twist latency then independent configured linear/yaw deceleration; a kinematic prediction, not arbitrary physical braking proof'
 return result

def audit_carried_can_projection(poses,can_offset_body_m,distance_grid,axle_offset=(.228,0.),minimum_m=.06,spacing_m=.02):
 """Apply the existing carried-can centre guard to the planned pre-gate path."""
 poses=np.asarray(poses,float);local=np.asarray(can_offset_body_m,float);relative=local[:2]-np.asarray(axle_offset,float);radius=float(np.linalg.norm(relative));minimum=float('inf');nearest=None;count=0
 for i in range(len(poses)):
  a=poses[max(0,i-1)];b=poses[i];angle=wrap(b[2]-a[2]);steps=max(1,int(math.ceil((np.linalg.norm(b[:2]-a[:2])+radius*abs(angle))/spacing_m)))
  for alpha in np.linspace(0.,1.,steps+1)[1:]:
   p=a+alpha*(b-a);yaw=a[2]+alpha*angle;c,s=math.cos(yaw),math.sin(yaw);point=p[:2]+np.array([[c,-s],[s,c]])@relative;col,row=grid(point,len(distance_grid));gap=float(distance_grid[row,col])if 0<=row<distance_grid.shape[0]and 0<=col<distance_grid.shape[1]else 0.;count+=1
   if gap<minimum:minimum=gap;nearest=dict(path_segment_index=i,can_xy_world_m=point.tolist(),map_distance_m=gap)
   if gap<minimum_m:raise RuntimeError('Planned carried can projects into transit obstacle: '+str(nearest))
 return dict(passed=True,checked_before_following=True,measured_can_offset_body_m=local.tolist(),minimum_map_distance_m=minimum,required_map_distance_m=minimum_m,sample_max_motion_m=spacing_m,checked_samples=count,nearest=nearest,scope='Measured held-can centre projected along the planned pre-gate path; same .06m map-distance guard as live transit, with slip monitor retained. This is not a full held-object shape clearance certificate.')

def forward_departure_plan(nav,source,destination,clearance,operating_guard,planning_guard):
 """Choose a short checked reverse exit and a forward-facing open-space turn.

 A coarse map route selects only the turn heading. Nav2 still owns the
 executable forward route; no coarse guide is used for transit tracking.
 """
 nominal=np.array(nav['stations'][source]['gate_pose'],float);offset=np.array(nav['drive_axle_offset_base_m']);entry=axle_reference_pose(nav2_entry_pose(nav['stations'],destination),offset);forward=np.array([math.cos(nominal[2]),math.sin(nominal[2])]);rejections=[]
 for extension in (0.,.05,.10,.15,.20):
  stop=nominal.copy();stop[:2]-=extension*forward;start=axle_reference_pose(stop,offset)
  coarse=plan(start[:2].tolist(),entry[:2].tolist(),clearance=nav['minimum_clearance_m'],inflation_radius=nav['inflation_radius_m'],cost_weight=nav['inflation_cost_weight'])
  if not coarse['success']:rejections.append(dict(extension_m=extension,error='No coarse route'));continue
  points=np.array(coarse['waypoints_world'],float);ahead=next((p for p in points if np.linalg.norm(p-start[:2])>=.35),None)
  if ahead is None:rejections.append(dict(extension_m=extension,error='Degenerate coarse route'));continue
  heading=math.atan2(ahead[1]-start[1],ahead[0]-start[0]);turn=axle_turn_path(stop,heading,offset)
  try:
   exit_check=operating_guard.audit_path([nominal,stop],reference='body',path_kind='departure_extension')
   turn_check=operating_guard.audit_path(turn,reference='body',path_kind='turning_sweep')
   final_check=planning_guard.check_pose(turn[-1],reference='body')
  except RuntimeError as exc:rejections.append(dict(extension_m=extension,error=str(exc)));continue
  return dict(stop_gate_pose=stop.tolist(),nominal_gate_pose=nominal.tolist(),extra_reverse_exit_m=extension,heading_rad=heading,turn_body_poses=turn.tolist(),turn_axle_pose=[float(start[0]),float(start[1]),heading],exit_clearance=exit_check,turn_clearance=turn_check,planning_start_clearance=final_check,rejected=rejections)
 raise RuntimeError('No safe forward-transit departure turn: '+str(rejections))

def curved_departure_heading(nav,source,destination):
 """A coarse route supplies a heading hint, never executable transit commands."""
 start=axle_reference_pose(nav['stations'][source]['gate_pose'],nav['drive_axle_offset_base_m'])
 entry=axle_reference_pose(nav2_entry_pose(nav['stations'],destination),nav['drive_axle_offset_base_m'])
 coarse=plan(start[:2].tolist(),entry[:2].tolist(),clearance=nav['minimum_clearance_m'],inflation_radius=nav['inflation_radius_m'],cost_weight=nav['inflation_cost_weight'])
 if not coarse['success']:raise RuntimeError('No coarse heading hint for curved departure')
 ahead=next((np.asarray(p) for p in coarse['waypoints_world'] if np.linalg.norm(np.asarray(p)-start[:2])>=.35),None)
 if ahead is None:raise RuntimeError('Degenerate curved-departure heading hint')
 return math.atan2(ahead[1]-start[1],ahead[0]-start[0])

def private_departure_guards(m):
 """Independent FK states for the read-only geometry worker; no SDK owner."""
 guards=[]
 for name in ('work_table_guard','left_hand_box_guard'):
  original=getattr(m,name,None)
  if original is None:continue
  guard=copy.copy(original)
  if hasattr(guard,'_state'):
   guard._state=m.d.make_state(guard._links,m.sdk.model.robot_joint_names)
  elif hasattr(guard,'state'):
   guard.state=m.d.make_state(guard.links,m.sdk.model.robot_joint_names)
  else:raise RuntimeError('Departure geometry guard has no private FK state')
  guards.append((name,guard))
 return guards

def require_finite_departure_geometry(*values):
 if any(not np.all(np.isfinite(np.asarray(value,float))) for value in values):
  raise RuntimeError('Non-finite departure collision geometry')

def held_posture_broadphase(guard,q):
 """Conservative complete guard geometry at fixed q, in the body frame.

 A separated AABB certifies the original capsule/hand geometry is separated.
 An overlapping AABB makes no claim and falls back to the exact guard.
 """
 require_finite_departure_geometry(q)
 table=hasattr(guard,'_shapes')
 state=guard._state if table else guard.state;dynamics=guard._dynamics if table else guard.dynamics
 indices=guard._indices if table else guard.indices;shapes=guard._shapes if table else guard.shapes
 state.set_q(np.asarray(q));dynamics.compute_forward_kinematics(state)
 transforms={name:np.asarray(dynamics.compute_transformation(state,0,index)) for name,index in indices.items()}
 points=[]
 for shape in shapes:
  pose=transforms[shape['link']];a=pose[:3,:3]@shape['a']+pose[:3,3];b=pose[:3,:3]@shape['b']+pose[:3,3];r=shape['radius']
  points.extend((np.minimum(a,b)-r,np.maximum(a,b)+r))
 hand=transforms['ee_right']@guard._tool if table else transforms['link_left_arm_6']@guard.tool
 for _,vertices,_,_ in guard._hand_hulls if table else guard.hulls:
  points.extend(np.asarray(vertices)@hand[:3,:3].T+hand[:3,3])
 if table and hasattr(guard,'_left_tool'):
  hand=transforms['ee_left']@guard._left_tool
  for _,vertices,_,_ in guard._open_hulls:points.extend(np.asarray(vertices)@hand[:3,:3].T+hand[:3,3])
 points=np.asarray(points);lo=points.min(axis=0);hi=points.max(axis=0)
 corners=np.array([[x,y,z] for x in (lo[0],hi[0]) for y in (lo[1],hi[1]) for z in (lo[2],hi[2])])
 boxes=[(box['lo'],box['hi']) for box in guard._boxes] if table else [(lo,hi) for _,lo,hi in guard.boxes]
 require_finite_departure_geometry(corners,boxes)
 return corners,np.asarray(boxes,float)

def held_bounds_gap(B,bounds):
 corners,boxes=bounds;require_finite_departure_geometry(B,corners,boxes)
 world=corners@B[:3,:3].T+B[:3,3];require_finite_departure_geometry(world);lo=world.min(axis=0);hi=world.max(axis=0)
 # AABB distance is a lower bound for every contained capsule/hand pair.
 boxes=np.asarray(boxes,float)
 gap=float(np.linalg.norm(np.maximum(0.,np.maximum(boxes[:,0]-hi,lo-boxes[:,1])),axis=1).min())
 require_finite_departure_geometry(gap);return gap

def posture_pair_axis_separation(guard,B,q):
 """Per-shape box-axis certificate; otherwise retain the exact 8mm guard.

 Every capsule and complete hand hull gets its own conservative AABB. The
 coordinate-axis gap is included in the original hand SAT certificate; a
 diagonal Euclidean gap would not preserve that guard's same 8mm policy.
 """
 require_finite_departure_geometry(B,q)
 table=hasattr(guard,'_shapes');state=guard._state if table else guard.state
 dynamics=guard._dynamics if table else guard.dynamics;indices=guard._indices if table else guard.indices
 shapes=guard._shapes if table else guard.shapes
 state.set_q(np.asarray(q));dynamics.compute_forward_kinematics(state)
 transforms={name:B@np.asarray(dynamics.compute_transformation(state,0,index)) for name,index in indices.items()}
 shape_bounds=[]
 for shape in shapes:
  pose=transforms[shape['link']];a=pose[:3,:3]@shape['a']+pose[:3,3];b=pose[:3,:3]@shape['b']+pose[:3,3];r=shape['radius']
  shape_bounds.append([np.minimum(a,b)-r,np.maximum(a,b)+r])
 hand=transforms['ee_right']@guard._tool if table else transforms['link_left_arm_6']@guard.tool
 for _,vertices,_,_ in guard._hand_hulls if table else guard.hulls:
  vertices=np.asarray(vertices)@hand[:3,:3].T+hand[:3,3];shape_bounds.append([vertices.min(0),vertices.max(0)])
 if table and hasattr(guard,'_left_tool'):
  hand=transforms['ee_left']@guard._left_tool
  for _,vertices,_,_ in guard._open_hulls:
   vertices=np.asarray(vertices)@hand[:3,:3].T+hand[:3,3];shape_bounds.append([vertices.min(0),vertices.max(0)])
 boxes=np.array([(box['lo'],box['hi']) for box in guard._boxes] if table else [(lo,hi) for _,lo,hi in guard.boxes])
 shape_bounds=np.asarray(shape_bounds)
 require_finite_departure_geometry(shape_bounds,boxes)
 axes=np.maximum(shape_bounds[:,None,0,:]-boxes[None,:,1,:],boxes[None,:,0,:]-shape_bounds[:,None,1,:])
 require_finite_departure_geometry(axes)
 return float(axes.max(axis=2).min())

def split_departure_torso_reference(m,timed,torso_time_scale=1.4):
 """Keep arm timing, prevalidate slower coordinated Z against original limits."""
 from tools.departure_joint_timing import SplitTorsoCurve,TimeScaledCurve
 from tools.unified_motion import finite_difference_sample_times,limits
 from scipy.spatial.transform import Rotation
 curve=SplitTorsoCurve(timed.curve,timed.duration,m.ti,torso_time_scale)
 knots=np.unique(np.r_[timed.times,timed.times*torso_time_scale])
 times=finite_difference_sample_times(curve.duration,knots,max(601,int(curve.duration/.005)+1))
 qs=curve(times);state=m.d.make_state(['base','ee_right','link_torso_5'],m.sdk.model.robot_joint_names)
 guards=private_departure_guards(m);ee=[];xy=[];level=[];work={name:float('inf') for name,_ in guards};broad={name:0 for name,_ in guards};exact={name:0 for name,_ in guards}
 reference=np.asarray(m.torso_xy_reference);cfg=limits(m.speed_profile)
 for i,q in enumerate(qs):
  state.set_q(q);m.d.compute_forward_kinematics(state)
  ee.append(m.B@np.asarray(m.d.compute_transformation(state,0,1))@m.tool)
  torso=np.asarray(m.d.compute_transformation(state,0,2));xy.append(np.linalg.norm(torso[:2,3]-reference));level.append(torso[2,2])
  if xy[-1]>.004 or level[-1]<math.cos(math.radians(1.2)):raise RuntimeError('Split departure torso XY/level preflight failed')
  # Original departure paths are checked at the fixed source stance. Keeping
  # that same conservative stance avoids assuming that retreat creates space.
  if i%3==0 or i==len(qs)-1:
   for name,guard in guards:
    gap=posture_pair_axis_separation(guard,m.B,q)
    if gap<.008:
     diagnostic=guard.check(m.B,q);gap=diagnostic.get('minimum_gap_m',diagnostic.get('minimum',{}).get('gap_m',float('inf')));exact[name]+=1
    else:broad[name]+=1
    work[name]=min(work[name],gap)
 ee=np.asarray(ee);dt=np.diff(times);velocity=np.diff(ee[:,:3,3],axis=0)/dt[:,None]
 angular=Rotation.from_matrix(ee[1:,:3,:3]@np.transpose(ee[:-1,:3,:3],(0,2,1))).as_rotvec()/dt[:,None];mid=(dt[:-1]+dt[1:])/2.
 metrics=dict(ee_speed_m_s=float(np.linalg.norm(velocity,axis=1).max()),ee_acceleration_m_s2=float(np.linalg.norm(np.diff(velocity,axis=0)/mid[:,None],axis=1).max()),angular_speed_rad_s=float(np.linalg.norm(angular,axis=1).max()),angular_acceleration_rad_s2=float(np.linalg.norm(np.diff(angular,axis=0)/mid[:,None],axis=1).max()))
 # Splitting torso and arm clocks can increase their combined TCP speed even
 # when each joint curve is slower. Preserve that checked geometry and apply
 # only the common time scaling required by the original coupled limits.
 ratio=max(1.,*(value/cfg[key] if 'acceleration' not in key else math.sqrt(value/cfg[key]) for key,value in metrics.items()))
 for order,key,limit in((1,'joint_speed_rad_s',m.sdk._model_velocity_limits),(2,'joint_acceleration_rad_s2',m.sdk._model_acceleration_limits)):
  peak=np.max(abs(curve.derivative(order)(times)[:,m.ix]),axis=0);allowed=np.minimum(cfg[key],limit[m.ix])
  ratio=max(ratio,float(np.max(peak/allowed))**(1./order))
  metrics[key]=float(peak.max())
 if not math.isfinite(ratio):raise RuntimeError('Non-finite split departure timing limit')
 raw_metrics=dict(metrics);scale=ratio*1.03 if ratio>1.+1e-6 else 1.
 if scale>1.:
  curve=TimeScaledCurve(curve,curve.duration,scale)
  metrics={key:value/scale**(2 if 'acceleration' in key else 1) for key,value in metrics.items()}
 checked=np.unique(np.r_[np.arange(0,len(qs),3),len(qs)-1]).astype(int)
 return curve,dict(passed=True,policy='Split torso clock with common retiming only if required by coupled limits',arm_duration_sim_s=timed.duration*scale,torso_duration_sim_s=curve.duration,torso_time_scale=torso_time_scale,common_time_scale=scale,unscaled_fk_metrics=raw_metrics,total_departure_duration_sim_s=curve.duration,exact_endpoints_preserved=True,torso_xy_max_m=float(max(xy)),torso_level_min_cosine=float(min(level)),fixed_source_3d_minimum_gap_m=work,fixed_source_3d_checked_samples=len(checked),fixed_source_conservative_axis_certificates=broad,fixed_source_exact_checks=exact,maximum_3d_joint_sample_step_rad=float(np.max(abs(np.diff(qs[checked][:,m.ix],axis=0)))),fk_metrics=metrics,samples=len(times),base_policy='Existing reverse/gate braking caps unchanged; remaining arm-and-torso duration budgets reverse progress, and curve activation waits for both clocks')

def validate_curved_departure(curve,operating_guard,can_offset_body_m,distance_grid,nav,work_guards,q,empty_hand=False):
 """Payload, planned braking envelopes and held-posture3D table/box checks."""
 from tools.curved_departure import pose_matrix
 payload=dict(checked=False,reason="Verified empty-hand transfer") if empty_hand else audit_carried_can_projection(curve.axle_poses,can_offset_body_m,distance_grid,curve.offset)
 commands=[];command=curve.twists[0].copy()
 for i,t in enumerate(curve.times):
  desired,_=curve.tracking_twist(curve.body_poses[i],t)
  desired=np.clip(desired,[-nav.get('max_speed_m_s',.5),-nav.get('max_yaw_rate_rad_s',.8)],[nav.get('max_speed_m_s',.5),nav.get('max_yaw_rate_rad_s',.8)])
  dt=0. if i==0 else t-curve.times[i-1]
  step=np.array([nav['acceleration_m_s2'],nav['yaw_acceleration_rad_s2']])*dt
  command=command+np.clip(desired-command,-step,step);commands.append(command.copy())
 minimum=float('inf');count=0
 for i in np.unique(np.r_[np.arange(0,len(curve.times),5),len(curve.times)-1]).astype(int):
  stop=checked_braking_predictions(operating_guard,pose_matrix(curve.body_poses[i]),curve.twists[i],commands[max(0,i-1)],commands[i],nav['acceleration_m_s2'],nav['yaw_acceleration_rad_s2'],curve.offset)
  for diagnostic in stop.values():
   if isinstance(diagnostic,dict):minimum=min(minimum,diagnostic['continuous_padded_clearance_lower_bound_m']);count+=1
 work=[]
 for name,guard in work_guards:
  gap=float('inf');exact=0;broad=0;bounds=held_posture_broadphase(guard,q)
  for pose in curve.body_poses:
   B=pose_matrix(pose);value=held_bounds_gap(B,bounds)
   if value<float(getattr(guard,'minimum_gap_m',.008)):
    diagnostic=guard.check(B,q);exact+=1
    value=diagnostic.get('minimum_gap_m',diagnostic.get('minimum',{}).get('gap_m',float('inf')))
   else:broad+=1
   gap=min(gap,float(value))
  work.append(dict(guard=name,checked_poses=len(curve.body_poses),minimum_gap_m=gap,exact_checks=exact,conservative_aabb_separation_checks=broad,broadphase_policy='Complete original capsule and open-hand geometry is enclosed; only separated bounds certify clearance, otherwise unchanged exact guard'))
 return dict(carried_can_projection=payload,future_braking=dict(passed=True,checked_stop_paths=count,maximum_planned_sample_time_step_s=.10,minimum_continuous_padded_clearance_m=minimum,command_scope='Nominal motion twist plus zero-error lag-feedforward command with unchanged physical velocity/slew limits; actual measured/previous/proposed stopping remains checked online'),held_posture_3d=work)

def target_table_departure_map(image,guard):
 """Replace only the checked table projection; retain every other obstacle."""
 checked=image.copy();rows,cols=np.indices(image.shape)
 points=ORIGIN+RES*np.column_stack((cols.ravel()+.5,image.shape[0]-rows.ravel()-.5))
 target=guard.target_table_map_mask(points,resolution=RES).reshape(image.shape)
 checked[target & (image==0)]=254
 return checked,distance_transform_edt(checked==254)*RES

def measured_departure_station(station,B):
 """Plan the reverse prefix from the attained pose, without realigning the base."""
 work=np.asarray(station['work_pose'],float);gate=np.asarray(station['gate_pose'],float)
 actual=np.r_[np.asarray(B)[:2,3],math.atan2(B[1,0],B[0,0])]
 heading=math.atan2(math.sin(actual[2]-work[2]),math.cos(actual[2]-work[2]))
 if np.linalg.norm(actual[:2]-work[:2])>.10 or abs(heading)>.15:
  raise RuntimeError('Measured departure pose is outside the validated source workspace')
 forward=np.array([math.cos(work[2]),math.sin(work[2])]);reverse=-float((gate[:2]-work[:2])@forward)
 if not .05<=reverse<=1.0:raise RuntimeError('Invalid measured departure reverse corridor')
 result=dict(station);result['work_pose']=actual.tolist();target=actual.copy()
 target[:2]-=reverse*np.array([math.cos(actual[2]),math.sin(actual[2])]);result['gate_pose']=target.tolist()
 return result


def transfer(m,source,destination,out,place_box=None,source_station=None,empty_hand=False,empty_return=None,dock_approach=None):
 if empty_hand and m.loaded:raise ValueError("Cannot request empty-hand transit while carrying an object")
 out.mkdir(parents=True,exist_ok=True);tuning=getattr(m,'remote_profile',{});dock_speed=tuning.get('dock_speed_m_s',.12);nav=copy.deepcopy(getattr(m,'navigation_config',None) or json.loads((CONFIG_DIR/'base_navigation.json').read_text()))
 if source_station is not None:
  for key in ('work_pose','gate_pose'):
   value=np.asarray(source_station[key],float)
   if value.shape!=(3,) or not np.all(np.isfinite(value)):raise ValueError('Invalid source station override')
  nav['stations'][source]=dict(source_station)
 else:
  nav['stations'][source]=measured_departure_station(nav['stations'][source],m.B)
  atomic_json(out/'measured_source_station.json',dict(station=nav['stations'][source],automatic_base_realignment=False))
 scale=float(getattr(m,'speed_profile',{}).get('base',1.));nav.update({k:nav[k]*scale for k in ('max_speed_m_s','max_yaw_rate_rad_s','acceleration_m_s2','yaw_acceleration_rad_s2')});atomic_json(out/'effective_navigation.json',nav);image=np.array(Image.open(MAP/'pantry_map.png').convert('L'));D=distance_transform_edt(image==254)*RES;bounds=np.array(nav['base_footprint_bounds_m']);foot=np.array([[x,y] for x in np.linspace(bounds[0,0],bounds[1,0],28) for y in np.linspace(bounds[0,1],bounds[1,1],25)]);carry=m.q.copy();carry_goal=carry.copy();offset=np.array(nav['drive_axle_offset_base_m']);phase='DEPART';v=w=0.;previous=None;stable=0;guide=None;phase_start=time.monotonic();records=[];blend=dock_approach;blend_progress=0.;overlap=0;m.mobile_mode=True
 prefix_duration=0. if empty_return is None else empty_return.duration
 prefix_clock=None;prefix_sampler_active=False;return_overlap=0;common_ready_recorded=False
 motion_previous=None
 work_guard=getattr(m,'work_table_guard',None)
 work_image,work_D=target_table_departure_map(image,work_guard) if work_guard is not None else (image,D)
 unified=tuning.get('unified_motion_speed',False);motion_limits=None;dock_state=None;dock_clock=None
 use_nav2=tuning.get('navigation_backend')=='nav2';nav2_client=None;nav2_status={};handoffs=[];carry_map_offset=None;carry_map_evidence=None
 forward_only=use_nav2 and tuning.get('forward_only_transit',True);transit_guard=planning_guard=None;turn_plan=None;turn_reference=None
 curved=bool(tuning.get('curved_departure',False))
 if curved and not forward_only:raise ValueError('Curved departure requires forward-only Nav2')
 egress_curve=egress_future=egress_pool=None;egress_started=None;egress_initial=None;egress_follow_requested=False;egress_tracking=None;egress_diagnostic=None
 empty_join_time=None
 egress_lead=float(tuning.get('curved_departure_lead_s',.65))
 if curved and not .35<=egress_lead<=1.2:raise ValueError('Curved departure lead must be0.35..1.2simulation seconds')
 if use_nav2:
  from tools.navigation_clearance import RasterFootprintGuard
  guard_args=dict(image=image,resolution=RES,origin_xy=ORIGIN,body_bounds=bounds,axle_offset_xy=offset)
  transit_guard=RasterFootprintGuard(**guard_args,padding_m=.08)
  planning_guard=RasterFootprintGuard(**guard_args,padding_m=.12)
  if forward_only:
   if curved:
    turn_plan=dict(heading_rad=curved_departure_heading(nav,source,destination),extra_reverse_exit_m=0.,policy='curved_departure_heading_hint_only')
   else:
    turn_plan=forward_departure_plan(nav,source,destination,None,transit_guard,planning_guard)
    nav['stations'][source]['gate_pose']=turn_plan['stop_gate_pose']
   atomic_json(out/'forward_departure_plan.json',turn_plan)
   atomic_json(out/'effective_navigation.json',nav)
 if unified:
  from tools.unified_motion import limits,braking_speed
  motion_limits=limits(m.speed_profile);nav['max_speed_m_s']=motion_limits['base_speed_m_s'];nav['acceleration_m_s2']=motion_limits['base_acceleration_m_s2'];dock_speed=nav['max_speed_m_s'];atomic_json(out/'effective_navigation.json',nav)
 departure=None;departure_start=None;departure_clock=None;departure_duration=0.
 if hasattr(m,'pending_carry_path'):
  from tools.joint_path import continuous_joint_path
  from tools.simulation_clock import SimulationClock,SmoothSimulationClock
  targets=[m.q.copy()]+list(m.pending_carry_path);carry_goal=targets[-1].copy();del m.pending_carry_path
  if unified:
   from tools.unified_motion import execution_timed_motion
   timed=execution_timed_motion(m,targets[1:]);timed=timed.scaled(float(getattr(m,'work_torso_time_scale',1.)));departure_duration=timed.duration;departure=timed.curve
   if curved and work_guard is not None and np.max(abs(targets[-1][m.ti]-targets[0][m.ti]))>math.radians(5):
    departure,torso_timing=split_departure_torso_reference(m,timed)
    departure_duration=departure.duration;atomic_json(out/'departure_torso_timing.json',torso_timing)
  else:
   times=np.array([max(.12,np.max(abs(b[m.ix]-a[m.ix]))/.25*1.5) for a,b in zip(targets,targets[1:])])/(m.speed_scale*tuning.get('carry_multiplier',.8));departure_duration=float(times.sum());departure=continuous_joint_path(np.r_[0.,np.cumsum(times)],targets)
  def departure_sample(now,command):
   q=departure(np.clip(departure_clock.now(now)-departure_start,0,departure_duration));return ControlCommand(q[m.ai],q[m.ti],command.vx,command.wz,command.status)
 def clearance(p):
  c,r=grid(p,len(image));return float(D[r,c]) if 0<=r<len(image) and 0<=c<image.shape[1] else 0.
 def reference(B):return B[:2,3]+B[:2,:2]@offset
 def route(B):
  goal=np.array(nav['stations'][destination]['gate_pose']);forward=np.array([math.cos(goal[2]),math.sin(goal[2])]);target=goal[:2]+forward*offset[0];entry=target-(.75 if destination=='table2' else .35)*forward;start=reference(B);coarse=plan(start.tolist(),entry.tolist(),clearance=nav['minimum_clearance_m'],inflation_radius=nav['inflation_radius_m'],cost_weight=nav['inflation_cost_weight'])
  if not coarse['success']:raise RuntimeError('Loaded transfer global route failed')
  points=np.array(coarse['waypoints_world']);initial=points[min(1,len(points)-1)]-start;heading=math.atan2(B[1,0],B[0,0]) if tuning.get('actual_route_heading',False) else math.atan2(initial[1],initial[0]);
  if tuning.get('actual_route_heading',False):points,gears=hybrid_route(start,heading,entry,goal[2],clearance,nav['minimum_clearance_m']+.05)
  else:points=directional_route(start,heading,entry,goal[2],clearance,nav['minimum_clearance_m']+.05);gears=np.ones(len(points),int)
  straight=np.linspace(entry,target,66)[1:]
  if any(clearance(p)<nav['minimum_clearance_m'] for p in straight):raise RuntimeError('Loaded transfer entry clearance failed')
  gears=np.r_[gears,np.ones(len(straight),int)];points=np.vstack((points,straight));coarse.update(waypoints_world=points.tolist(),tracking_reference='drive_axle_midpoint',source=source,destination=destination,loaded=not empty_hand,gear=gears.tolist());atomic_json(out/'route.json',coarse);atomic_json(RUNTIME_DIR/'usv_global/navigation_path.json',coarse);work=np.array(nav['stations'][destination]['work_pose']);end=work[:2]+np.array([math.cos(work[2]),math.sin(work[2])])*offset[0];extension=np.linspace(target,end,40)[1:];g=SignedPathGuide(np.vstack((points,extension)),np.r_[gears,np.ones(len(extension),int)]) if tuning.get('actual_route_heading',False) else PathGuide(np.vstack((points,extension)));g.gate_s=float(np.linalg.norm(np.diff(points,axis=0),axis=1).sum());return g
 planned_guide=None
 if tuning.get('actual_route_heading',False) and not use_nav2:
  gate=np.array(nav['stations'][source]['gate_pose']);predicted=np.array(snapshot()['world_transforms']['base']);predicted[:2,3]=gate[:2];predicted[:3,:3]=__import__('scipy').spatial.transform.Rotation.from_euler('z',gate[2]).as_matrix();planned_guide=route(predicted)
 if tuning.get('preplan_docking',False) and place_box is not None:
  from tools.docked_place_blend import DockedPlaceBlend
  from scipy.spatial.transform import Rotation
  gate=np.array(nav['stations'][destination]['gate_pose']);predicted=np.array(snapshot()['world_transforms']['base']);predicted[:2,3]=gate[:2];predicted[:3,:3]=Rotation.from_euler('z',gate[2]).as_matrix();saved_q=m.q.copy()
  try:
   m.q=carry_goal.copy();blend=getattr(m,'dock_blend_factory',DockedPlaceBlend)(m,place_box,predicted,np.array(nav['stations'][destination]['work_pose']))
  finally:m.q=saved_q
 if use_nav2:
  from tools.navigation_reference_client import create_transfer_client as Nav2TransferClient
  def axle_pose(p):
   p=np.asarray(p,float);return [float(p[0]+offset[0]*math.cos(p[2])),float(p[1]+offset[0]*math.sin(p[2])),float(p[2])]
  entry=nav2_entry_pose(nav['stations'],destination)
  def validate_nav2_plan(poses,metadata):
   n=metadata['planner_point_count'];gate_index=metadata['handoff_gate_path_index']
   if forward_only and carry_map_offset is None and not empty_hand:raise RuntimeError('Measured settled carry offset is required before forward Nav2 planning')
   carried=audit_carried_can_projection(poses[:gate_index+1],carry_map_offset,D,offset)if carry_map_offset is not None else dict(checked=False,reason='Verified empty-hand transfer' if empty_hand else 'Legacy planning occurs before carry settles')
   return dict(planner=planning_guard.audit_path(poses[:n],reference='axle',path_kind='nav2_planner'),approach_tail=planning_guard.audit_path(poses[n-1:gate_index+1],reference='axle',path_kind='continuation_to_handoff'),carried_can_projection=carried,carry_measurement=carry_map_evidence,required_operating_padding_m=.08,planned_padding_m=.12,after_gate_preview_excluded=True)
  def make_nav2_client():return Nav2TransferClient(axle_pose(entry),out/'nav2',continuation_goal_xyyaw=axle_pose(nav['stations'][destination]['work_pose']),handoff_gate_xyyaw=axle_pose(nav['stations'][destination]['gate_pose']),forward_only=forward_only,plan_validator=validate_nav2_plan,required_clearance_m=.08,reject_extra_winding=tuning.get('reject_extra_winding',False))
  nav2_client=make_nav2_client()
  if not forward_only:
   try:
    nav2_client.start(axle_pose(nav['stations'][source]['gate_pose']),snapshot()['simulation_time_s'],follow_immediately=False)
    planning_deadline=time.monotonic()+40
    while True:
     m.check();nav2_status=nav2_client.poll()
     if nav2_status.get('error'):raise RuntimeError('Nav2 planning: '+str(nav2_status['error']))
     if nav2_status.get('plan_ready'):break
     if time.monotonic()>planning_deadline:raise RuntimeError('Nav2 planning timeout')
     m.sdk.send(ControlCommand(carry[m.ai],carry[m.ti],0.,0.,{}));time.sleep(.03)
   except BaseException:
    nav2_client.close()
    raise
 if unified and blend is not None:
  from tools.unified_motion import coupled_dock_speed
  dock_speed,nav['acceleration_m_s2']=coupled_dock_speed(blend,m,nav['acceleration_m_s2'])
  atomic_json(out/'effective_navigation.json',nav)
  atomic_json(out/'motion_speed_policy.json',dict(policy='initial_reach_limits',limits=motion_limits,effective_dock_speed_m_s=dock_speed,dock_constraints=getattr(blend,'speed_diagnostics',{}),departure_arm_duration_s=departure_duration,legacy_fixed_dock_speed_unused=True))
 def dock_sample(now,command):
  B,observed_sim,command_v=dock_state;predicted=B.copy();delta=float(np.clip(dock_clock.now(now)-observed_sim,0,.05));predicted[:2,3]+=predicted[:2,0]*command_v*delta
  q,_=blend.sample(predicted)
  return ControlCommand(q[m.ai],q[m.ti],command.vx,command.wz,command.status)
 if departure is not None:
  departure_start_snapshot=snapshot();departure_start=departure_start_snapshot['simulation_time_s'];departure_clock=(SmoothSimulationClock if tuning.get('smooth_phase_clock',False) else SimulationClock)(departure_start,departure_start_snapshot['wall_time_unix']);m.sdk.set_command_sampler(departure_sample)
 if curved:
  egress_work_guards=private_departure_guards(m)
  egress_pool=ThreadPoolExecutor(max_workers=1,thread_name_prefix='curved-departure-preflight')
 try:
  if curved and empty_hand:
   # Plan the whole empty-hand exit while stationary. Dense native cart
   # triangle checks must not race a moving, time-limited preflight lead.
   from tools.curved_departure import choose_curve,pose_matrix
   now=snapshot();B=np.array(now['world_transforms']['base']);initial_exit_base=B.copy()
   if empty_return is not None:
    empty_return.validate(m,transit_guard,egress_work_guards,nav,out)
    B=empty_return.B(prefix_duration);held=empty_return.goal.copy();egress_initial=np.array([empty_return.end_velocity,0.])
   else:held=carry.copy();egress_initial=np.array([-.20,0.])
   pose=np.r_[B[:2,3],math.atan2(B[1,0],B[0,0])]
   for _,guard in egress_work_guards:guard.minimum_gap_m=max(float(getattr(guard,'minimum_gap_m',.008)),.020)
   transit_guard.check_pose(B,reference='body')
   def empty_curve_checks(curve):return validate_curved_departure(curve,transit_guard,None,D,nav,egress_work_guards,held,empty_hand=True)
   egress_future=egress_pool.submit(choose_curve,pose,egress_initial,turn_plan['heading_rad'],transit_guard,planning_guard,path_validator=empty_curve_checks,maximum_speed_m_s=nav['max_speed_m_s'],maximum_yaw_rate_rad_s=nav['max_yaw_rate_rad_s'],acceleration_m_s2=nav['acceleration_m_s2'],yaw_acceleration_rad_s2=nav['yaw_acceleration_rad_s2'],lead_s=egress_lead,offset=tuple(offset))
   deadline=time.monotonic()+45
   while not egress_future.done():
    m.phase='EMPTY_EXIT_PREFLIGHT';m.check();m.sdk.send(ControlCommand(carry[m.ai],carry[m.ti],0.,0.,{}))
    if time.monotonic()>deadline:raise RuntimeError('Empty cart exit preflight timeout')
    time.sleep(.03)
   egress_curve,egress_diagnostic=egress_future.result()
   attempts=[]
   for trial,join_distance in enumerate((.22,.20,.24,.18,.26,.16)):
    if trial:nav2_client.close();nav2_client=make_nav2_client()
    empty_join_time=egress_curve.duration+join_distance/egress_curve.profile['forward_speed_m_s']
    nav2_client.start(egress_curve.sample(empty_join_time)[0].tolist(),snapshot()['simulation_time_s'],follow_immediately=False)
    deadline=time.monotonic()+35
    while True:
     m.phase='EMPTY_NAV2_PREFLIGHT';m.check();m.sdk.send(ControlCommand(carry[m.ai],carry[m.ti],0.,0.,{}));nav2_status=nav2_client.poll()
     if nav2_status.get('error') or nav2_status.get('plan_ready'):break
     if time.monotonic()>deadline:raise RuntimeError('Empty Nav2 preflight timeout')
     time.sleep(.03)
    attempts.append(dict(join_distance_m=join_distance,status=nav2_status))
    if nav2_status.get('plan_ready'):break
   else:raise RuntimeError('No Nav2 path from any fully checked exit-bridge join: '+str(attempts))
   atomic_json(out/'empty_nav2_join_preflight.json',dict(passed=True,attempts=attempts,join_time_s=empty_join_time,join_distance_m=join_distance,all_candidates_on_checked_forward_bridge=True))
   started_snapshot=snapshot();egress_started=started_snapshot['simulation_time_s'];phase='EGRESS'
   if empty_return is not None:
    from tools.simulation_clock import SmoothSimulationClock
    prefix_clock=SmoothSimulationClock(egress_started,started_snapshot['wall_time_unix'])
    def moving_return_sample(now,command):
     q=empty_return.q(prefix_clock.now(now)-egress_started)
     return ControlCommand(q[m.ai],q[m.ti],command.vx,command.wz,command.status)
    m.sdk.set_command_sampler(moving_return_sample);prefix_sampler_active=True
   atomic_json(out/'curved_departure_plan.json',dict(curve=egress_curve.as_dict(),validation=egress_diagnostic,started_simulation_time_s=egress_started,source_base_world=initial_exit_base.tolist(),curve_start_base_world=B.tolist(),moving_return_duration_s=prefix_duration,same_sdk_owner=True,no_stationary_turn=True,preflight_completed_before_motion=True))
   handoffs.append(dict(event='stationary_preflight_to_curved_empty_exit',simulation_time_s=egress_started,base_world=initial_exit_base.tolist(),initial_reference_twist=[0.,0.] if empty_return is not None else egress_initial.tolist(),live_velocity_slew_and_braking_checks=True))
  with (out/'history.jsonl').open('w') as log:
   while True:
    m.phase='LOADED_'+phase+'_'+destination.upper();s=m.check();sim=s['simulation_time_s']
    if previous==sim:time.sleep(.01);continue
    dt=.05 if previous is None else min(.1,max(.001,sim-previous));previous=sim;B=np.array(s['world_transforms']['base']);xy=B[:2,3];yaw=math.atan2(B[1,0],B[0,0]);sdk_state=m.sdk.state();actual=np.array(sdk_state.position)
    body_pose=np.array([xy[0],xy[1],yaw]);measured_v,measured_w=v,w
    previous_body=None
    if motion_previous is not None:
     previous_body,previous_axle,previous_sim=motion_previous;elapsed=max(1e-6,sim-previous_sim);dyaw=wrap(yaw-previous_body[2]);mid_yaw=previous_body[2]+dyaw/2;measured_v=float((reference(B)-previous_axle)@np.array([math.cos(mid_yaw),math.sin(mid_yaw)])/elapsed);measured_w=dyaw/elapsed
    motion_previous=(body_pose.copy(),reference(B),sim)
    if departure is not None:
     departure_clock.observe(sim,s['wall_time_unix']);carry=np.array(departure(np.clip(sim-departure_start,0,departure_duration)));m.q=carry.copy()
     if sim-departure_start>=departure_duration:m.sdk.set_command_sampler(None);departure=None
    previous_return_q=carry.copy()
    if empty_return is not None and phase=='EGRESS':
     prefix_clock.observe(sim,s['wall_time_unix']);carry=empty_return.q(sim-egress_started);m.q=carry.copy()
     return_overlap+=int(abs(v)>.01 and np.max(abs(carry[m.ix]-previous_return_q[m.ix]))>1e-5)
     if sim-egress_started>=prefix_duration and prefix_sampler_active:
      m.sdk.set_command_sampler(None);prefix_sampler_active=False
     indices=m.ix+list(m.sdk.model.left_arm_idx)
     error=float(np.max(abs(actual[indices]-empty_return.goal[indices])))
     if not common_ready_recorded and sim-egress_started>=prefix_duration and error<math.radians(.5):
      common_ready_recorded=True;atomic_json(out.parent/'common_ready.json',dict(passed=True,joint_error_rad=error,joint_position_rad=actual.tolist(),base_world=B.tolist(),simulation_time_s=sim,base_velocity_m_s=v,ready_reached_while_moving=abs(v)>.01))
    tracking_target=np.array(sdk_state.target_position) if unified else carry
    if np.max(abs(actual[m.ix]-tracking_target[m.ix]))>math.radians(3):raise RuntimeError('Loaded carry joint tracking guard')
    work_guard=getattr(m,'work_table_guard',None)
    table_work_departure=phase=='DEPART' and work_guard is not None and work_guard.can_replace_map_check(B)
    work_clearance=None
    if table_work_departure or (phase=='EGRESS' and work_guard is not None):
     work_clearance=work_guard.check(B,actual)
    active_image=work_image if table_work_departure else image
    for point in foot@B[:2,:2].T+xy:
     c,r=grid(point,len(image))
     if not(0<=r<len(image) and 0<=c<image.shape[1]) or active_image[r,c]!=254:raise RuntimeError('Loaded oriented base footprint overlaps map')
    measured=clearance(reference(B) if phase=='TRANSIT' else xy)
    # Nav2 collision-checks the asymmetric axle-relative footprint. A .65m
    # circle at the axle incorrectly rejects valid poses (.10m front extent).
    minimum=(.10 if use_nav2 else nav['minimum_clearance_m']-.02) if phase in ('TRANSIT','TURNING','EGRESS') else nav['docking_minimum_clearance_m']
    active_clearance=measured
    if table_work_departure:
     c,r=grid(xy,len(image));active_clearance=float(work_D[r,c])
    if active_clearance<minimum-1e-6:raise RuntimeError(f'Loaded map clearance guard: {active_clearance:.3f}m')
    transit_clearance=None;stopping_clearance=None
    if use_nav2 and phase in ('TURNING','TRANSIT','EGRESS'):
     transit_clearance=transit_guard.check_pose(B,reference='body')
     if previous_body is not None:transit_guard.audit_path([previous_body,body_pose],reference='body',path_kind='actual_transit')
    desired_v=desired_w=0.;next_phase=None;distance=cross=0.;pose_completion=None
    if curved and phase=='DEPART' and departure is None and egress_future is None and v<-.01 and (not table_work_departure or empty_hand):
     ready=transit_guard.inspect_pose(B,reference='body')
     if ready['passed']:
      from tools.curved_departure import choose_curve
      measured_can=None if empty_hand else np.asarray(m.obj(),float);carry_map_offset=None if empty_hand else B[:3,:3].T@(measured_can-B[:3,3]);carry_map_evidence=dict(empty_hand=True,simulation_time_s=sim) if empty_hand else dict(simulation_time_s=sim,object_id=m.object_id,base_world=B.tolist(),can_world_m=measured_can.tolist(),offset_body_m=carry_map_offset.tolist(),source='Measured physical can after carry folding; base still reversing, slip/contact guards active')
      atomic_json(out/'measured_carry_offset.json',carry_map_evidence)
      egress_started=sim;egress_initial=np.array([v,w]);held=carry.copy();pose=body_pose.copy();payload_offset=None if empty_hand else carry_map_offset.copy()
      def extra_curve_checks(curve):return validate_curved_departure(curve,transit_guard,payload_offset,D,nav,egress_work_guards,held,empty_hand=empty_hand)
      egress_future=egress_pool.submit(choose_curve,pose,egress_initial,turn_plan['heading_rad'],transit_guard,planning_guard,path_validator=extra_curve_checks,maximum_speed_m_s=nav['max_speed_m_s'],maximum_yaw_rate_rad_s=nav['max_yaw_rate_rad_s'],acceleration_m_s2=nav['acceleration_m_s2'],yaw_acceleration_rad_s2=nav['yaw_acceleration_rad_s2'],lead_s=egress_lead,offset=tuple(offset))
      handoffs.append(dict(event='departure_to_curved_egress',simulation_time_s=sim,vx=v,wz=w,base_world=B.tolist(),carry_folding_complete=True,initial_padded_clearance=ready))
      phase='EGRESS';m.phase='LOADED_EGRESS_'+destination.upper();phase_start=time.monotonic();stable=0
      transit_clearance=transit_guard.check_pose(B,reference='body')
      if previous_body is not None:transit_guard.audit_path([previous_body,body_pose],reference='body',path_kind='actual_transit')
      if work_guard is not None:work_clearance=work_guard.check(B,actual)
    if phase=='EGRESS':
     from tools.curved_departure import lead_twist,pose_matrix
     if not empty_hand and clearance(m.obj()[:2])<.06:raise RuntimeError('Carried can projects into curved-departure obstacle')
     elapsed=sim-egress_started-prefix_duration
     if egress_curve is None:
      if elapsed>=egress_lead:raise RuntimeError('Curved departure preflight missed its checked straight-lead deadline; pivot fallback disabled')
      if egress_future.done():
       egress_curve,egress_diagnostic=egress_future.result()
       atomic_json(out/'curved_departure_plan.json',dict(curve=egress_curve.as_dict(),validation=egress_diagnostic,started_simulation_time_s=egress_started,source_base_world=pose_matrix(pose).tolist(),same_sdk_owner=True,no_stationary_turn=True))
       nav2_client.start(egress_curve.sample(egress_curve.duration)[0].tolist(),sim,follow_immediately=False)
     if empty_return is not None and elapsed<0:
      desired_v,desired_w=empty_return.twist(sim-egress_started,B);egress_tracking=dict(moving_ready_return=True,return_progress=float(np.clip((sim-egress_started)/prefix_duration,0,1)),elapsed_sim_s=sim-egress_started)
     elif egress_curve is None:
      desired_v,desired_w=lead_twist(egress_initial,elapsed,egress_lead);egress_tracking=dict(preflight_pending=True,elapsed_sim_s=elapsed,lead_duration_s=egress_lead)
     else:
      desired,egress_tracking=egress_curve.tracking_twist(body_pose,elapsed);desired_v,desired_w=desired;egress_tracking.update(preflight_pending=False,elapsed_sim_s=elapsed,curve_duration_s=egress_curve.duration)
      nav2_status=nav2_client.poll()
      if nav2_status.get('error'):raise RuntimeError('Curved departure Nav2 planning/tracking: '+str(nav2_status['error']))
      join_time=empty_join_time if empty_hand else egress_curve.duration
      if elapsed>=join_time-.3 and nav2_status.get('plan_ready') and not egress_follow_requested:
       nav2_client.start_following();egress_follow_requested=True
      if elapsed>=join_time and nav2_status.get('fresh') and nav2_status.get('vx',0.)>.01 and v>.01:
       planning_guard.check_pose(B,reference='body');handoffs.append(dict(event='curved_egress_to_nav2',simulation_time_s=sim,wall_time_unix=time.time(),vx=v,wz=w,base_world=B.tolist(),nav2_fresh=True,nav2_command_seq=nav2_status.get('command_seq'),nav2_command_age_s=nav2_status.get('cmd_age_s'),nav2_state=nav2_status.get('state'),nav2_twist=[nav2_status['vx'],nav2_status['wz']]))
       next_phase='TRANSIT'
      if elapsed>=egress_curve.duration+egress_curve.bridge_duration-.05 and next_phase is None:raise RuntimeError('Curved departure forward bridge exhausted before a fresh positive Nav2 handoff')
     distance=max(0.,egress_curve.duration-elapsed) if egress_curve is not None else max(0.,egress_lead-elapsed)
    elif phase=='TURNING':
     nav2_status=nav2_client.poll()
     if nav2_status.get('error'):raise RuntimeError('Nav2 planning: '+str(nav2_status['error']))
     if np.linalg.norm(reference(B)-turn_reference)>.025:raise RuntimeError('Open-space turn axle position drifted')
     error=wrap(turn_plan['heading_rad']-yaw);desired_v=0.;desired_w=float(np.clip(2.*error,-nav['max_yaw_rate_rad_s'],nav['max_yaw_rate_rad_s']))
     stable=stable+1 if abs(error)<.025 and abs(w)<.035 else 0
     if stable>=4 and nav2_status.get('plan_ready'):
      nav2_client.start_following();handoffs.append(dict(event='turn_to_forward_nav2',simulation_time_s=sim,vx=v,wz=w,base_world=B.tolist(),heading_error_rad=error));next_phase='TRANSIT'
    elif phase=='TRANSIT':
     if not empty_hand and clearance(m.obj()[:2])<.06:raise RuntimeError('Carried can projects into transit obstacle')
     if use_nav2:
      nav2_status=nav2_client.poll();desired_v=nav2_status['vx'];desired_w=nav2_status['wz']
      if nav2_status.get('error'):raise RuntimeError('Nav2 tracking: '+str(nav2_status['error']))
      distance=float(np.linalg.norm(xy-np.array(nav['stations'][destination]['gate_pose'])[:2]));cross=0.
     else:desired_v,desired_w,distance,cross=guide.step(reference(B),yaw,nav)
     gate=np.array(nav['stations'][destination]['gate_pose']);forward=np.array([math.cos(gate[2]),math.sin(gate[2])]);side=np.array([-forward[1],forward[0]]);delta=xy-gate[:2];along=float(delta@forward);lateral=float(delta@side);heading_error=wrap(gate[2]-yaw)
     approach_cap=np.sqrt(dock_speed**2+2*nav['acceleration_m_s2']*max(0.,-along-.02)) if unified else dock_speed+(.25*scale-dock_speed)*float(np.clip((np.linalg.norm(delta)-.25)/.5,0,1))
     if not use_nav2:desired_v=math.copysign(min(abs(desired_v),approach_cap),desired_v)
     gate_ready=along>=-.02 and np.linalg.norm(delta)<.2 and (use_nav2 or guide.progress>=guide.gate_s-.1)
     if use_nav2:
      from tools.nav2_transfer_client import handoff_geometry
      capture=float(m.speed_profile.get('handoff_capture_distance_m',.25))
      handoff=handoff_geometry([xy[0],xy[1],yaw],gate,nav['stations'][destination]['work_pose'],along_window_m=(-capture,.04),lateral_tolerance_m=.045,heading_tolerance_rad=.12)
      gate_ready=handoff['ready']
      if handoff['past_handoff'] or nav2_status.get('state')=='SUCCEEDED':raise RuntimeError('Nav2 missed the checked moving handoff corridor')
     if gate_ready:
      if abs(lateral)>.045 or abs(heading_error)>.12:raise RuntimeError('Loaded directional gate alignment guard')
      next_phase='DOCK'
      if use_nav2:
       nav2_client.cancel();handoffs.append(dict(event='nav2_to_blending',simulation_time_s=sim,vx=v,wz=w,base_world=B.tolist(),lateral_error_m=lateral,heading_error_rad=heading_error))
    else:
     target=np.array(nav['stations'][source]['gate_pose'] if phase=='DEPART' else nav['stations'][destination]['work_pose']);forward=np.array([math.cos(target[2]),math.sin(target[2])]);side=np.array([-forward[1],forward[0]]);delta=target[:2]-xy;along=float(delta@forward);cross=float(delta@side);error=wrap(target[2]-yaw);direction=-1 if phase=='DEPART' else 1;distance=float(np.linalg.norm(delta))
     if abs(cross)>.045 or abs(error)>.15:raise RuntimeError('Loaded departure/docking corridor guard')
     speed=min(dock_speed,.8*abs(along))
     if unified:
      if phase=='DEPART' and (planned_guide is not None or use_nav2):
       speed=braking_speed(abs(along),nav['acceleration_m_s2'],nav['max_speed_m_s']) if forward_only else nav['max_speed_m_s']
       # Transit acceleration must not lengthen the short reverse/turn sweep
       # past the previously checked Nav2 joining corridor.
       if forward_only:speed=min(speed,.23)
       if departure is not None:
        remaining_time=max(.001,departure_duration-(sim-departure_start));speed=min(speed,.9*max(0.,abs(along)-.015)/remaining_time)
      else:speed=braking_speed(abs(along),nav['acceleration_m_s2'],dock_speed)
     desired_v=direction*speed if direction*along>0 else 0.;desired_w=float(np.clip(1.8*error+direction*1.5*cross,-.15,.15));pose_completion=local_pose_completion(phase,along,cross,error);stable=stable+1 if pose_completion['ready']else 0
     if phase=='DOCK':
      if pose_completion['ready']:desired_v=desired_w=0.
      stable=stable if dock_is_physically_stopped(pose_completion,measured_v,measured_w) else 0
     depart_continuous=phase=='DEPART' and not forward_only and (planned_guide is not None or use_nav2) and abs(along)<.025 and abs(cross)<.025 and abs(error)<.025
     if (depart_continuous or (stable>=8 and abs(v)<.006)) and departure is None:
      if phase=='DEPART':
       if curved:raise RuntimeError('No safe moving curved-departure join before gate braking; stationary pivot fallback disabled')
       if forward_only:
        turn_reference=reference(B);actual_turn=axle_turn_path([xy[0],xy[1],yaw],turn_plan['heading_rad'],offset);turn_check=transit_guard.audit_path(actual_turn,reference='body',path_kind='turning_sweep');planning_guard.check_pose(actual_turn[-1],reference='body');atomic_json(out/'actual_departure_turn.json',dict(base_world=B.tolist(),axle_world=turn_reference.tolist(),target_heading_rad=turn_plan['heading_rad'],clearance=turn_check))
        measured_can=None if empty_hand else np.asarray(m.obj(),float);carry_map_offset=None if empty_hand else B[:3,:3].T@(measured_can-B[:3,3]);carry_map_evidence=dict(empty_hand=True,simulation_time_s=sim) if empty_hand else dict(simulation_time_s=sim,object_id=m.object_id,base_world=B.tolist(),can_world_m=measured_can.tolist(),offset_body_m=carry_map_offset.tolist(),source='Measured physical can after carry folding and departure braking settled')
        atomic_json(out/'measured_carry_offset.json',carry_map_evidence)
        nav2_client.start([float(turn_reference[0]),float(turn_reference[1]),turn_plan['heading_rad']],sim,follow_immediately=False);handoffs.append(dict(event='departure_to_checked_turn',simulation_time_s=sim,vx=v,wz=w,base_world=B.tolist()));next_phase='TURNING'
       elif use_nav2:
        nav2_client.start_following();handoffs.append(dict(event='departure_to_nav2',simulation_time_s=sim,vx=v,wz=w,base_world=B.tolist()))
       else:guide=planned_guide if planned_guide is not None else route(B)
       if not forward_only:next_phase='TRANSIT'
      else:
       if blend is not None:carry,blend_progress=blend.sample(B);m.q=carry.copy()
       m.sdk.set_command_sampler(None)
       break
    if blend is not None and phase=='DOCK':
     previous_carry=carry.copy();carry,blend_progress=blend.sample(B);m.q=carry.copy();overlap+=int(abs(v)>.01 and np.max(abs(carry[m.ai]-previous_carry[m.ai]))>1e-5)
    if use_nav2 and phase=='TRANSIT':
     from tools.nav2_transfer_client import bounded_twist
     desired_v,desired_w=bounded_twist(desired_v,desired_w,min(nav['max_speed_m_s'],approach_cap),nav['max_yaw_rate_rad_s'])
    else:
     desired_v=float(np.clip(desired_v,-nav['max_speed_m_s'],nav['max_speed_m_s']));desired_w=float(np.clip(desired_w,-nav['max_yaw_rate_rad_s'],nav['max_yaw_rate_rad_s']))
    candidate_v=v+float(np.clip(desired_v-v,-nav['acceleration_m_s2']*dt,nav['acceleration_m_s2']*dt));candidate_w=w+float(np.clip(desired_w-w,-nav['yaw_acceleration_rad_s2']*dt,nav['yaw_acceleration_rad_s2']*dt))
    if use_nav2 and phase in ('TURNING','TRANSIT','EGRESS'):
     stopping_clearance=checked_braking_predictions(transit_guard,B,(measured_v,measured_w),(v,w),(candidate_v,candidate_w),nav['acceleration_m_s2'],nav['yaw_acceleration_rad_s2'],offset)
    v,w=candidate_v,candidate_w;m.sdk.send(ControlCommand(carry[m.ai],carry[m.ti],v,w,{}));record=dict(phase=phase,simulation_time_s=sim,wall_time_unix=time.time(),base_xy_m=xy.tolist(),base_world=B.tolist(),yaw_rad=yaw,measured_axle_v_m_s=measured_v,measured_yaw_rate_rad_s=measured_w,vx=v,wz=w,clearance_m=measured,cross_track_m=cross,goal_distance_m=distance,loaded=not empty_hand,place_blend_progress=blend_progress,arm_base_overlap_samples=overlap,return_arm_base_overlap_samples=return_overlap,joint_position_rad=actual.tolist(),joint_target_rad=carry.tolist(),dock_approach_kind=getattr(dock_approach,'kind',None))
    if use_nav2:record.update(command_source='nav2' if phase=='TRANSIT' else 'whole_body',nav2_state=nav2_status.get('state'),nav2_command_seq=nav2_status.get('command_seq'),nav2_initial_direction=nav2_status.get('initial_direction'))
    if pose_completion is not None:record['local_pose_completion']=pose_completion
    if transit_clearance is not None:record['transit_footprint_clearance']=transit_clearance
    if stopping_clearance is not None:record['stopping_footprint_clearance']=stopping_clearance
    record['table_work_3d_guard']=bool(table_work_departure or (phase=='EGRESS' and work_guard is not None))
    if phase=='EGRESS':record['curved_egress_tracking']=egress_tracking
    if work_clearance is not None:record['table_work_clearance']=work_clearance
    records.append(record);log.write(json.dumps(record)+'\n');log.flush();atomic_json(out/'status.json',record)
    if unified and phase=='DOCK' and blend is not None:
     dock_clock.observe(sim,s['wall_time_unix']);dock_state=(B.copy(),sim,v)
    if next_phase=='DOCK' and hasattr(m,'destination_work_guard'):
     m.work_table_guard=m.destination_work_guard
    if next_phase=='DOCK' and dock_approach is not None:
     if np.max(abs(carry[m.ix]-dock_approach.curve(0.)[m.ix]))>math.radians(1.):raise RuntimeError('Sink approach must begin from the common ready pose')
     if unified:
      from tools.simulation_clock import SmoothSimulationClock
      dock_state=(B.copy(),sim,v);dock_clock=SmoothSimulationClock(sim,s['wall_time_unix']);m.sdk.set_command_sampler(dock_sample)
     atomic_json(out/'dock_pick_plan.json',dict(kind=dock_approach.kind,checks=dock_approach.checks,base_stops_before_full_pregrasp=True))
    if next_phase=='DOCK' and place_box is not None:
     from tools.docked_place_blend import DockedPlaceBlend
     if hasattr(m,'destination_work_guard'):m.work_table_guard=m.destination_work_guard
     if blend is None:
      blend=getattr(m,'dock_blend_factory',DockedPlaceBlend)(m,place_box,B,np.array(nav['stations'][destination]['work_pose']))
      if unified:
       from tools.unified_motion import coupled_dock_speed
       dock_speed,nav['acceleration_m_s2']=coupled_dock_speed(blend,m,nav['acceleration_m_s2'])
       atomic_json(out/'effective_navigation.json',nav)
     if unified:
      from tools.simulation_clock import SmoothSimulationClock
      dock_state=(B.copy(),sim,v);dock_clock=SmoothSimulationClock(sim,s['wall_time_unix']);m.sdk.set_command_sampler(dock_sample)
     atomic_json(out/'dock_place_plan.json',dict(checks=blend.checks,torso_yaw_fixed=getattr(blend,'torso_yaw_fixed',True),torso_z_enabled=True,torso_height_goal_m=m.place_torso_height_m,above_world=blend.above.tolist(),release_world=blend.release.tolist(),base_start=blend.start.tolist(),base_finish=blend.finish.tolist()))
    if next_phase:phase=next_phase;phase_start=time.monotonic();stable=0;print(m.phase+' -> '+phase,flush=True)
    if time.monotonic()-phase_start>180:raise RuntimeError('Loaded transfer phase timeout')
    time.sleep(.015)
  m.sdk.set_command_sampler(None);m.sdk.send(ControlCommand(carry[m.ai],carry[m.ti],0.,0.,{}))
  m.B=capture_stopped_work_base(m,out)
  m.mobile_mode=False
  if blend is not None and dock_approach is None:m.pending_place_poses=(blend.above.copy(),blend.release.copy())
  result=dict(passed=True,source=source,destination=destination,loaded=not empty_hand,navigation_backend='nav2' if use_nav2 else 'custom',handoffs=handoffs,minimum_transit_clearance_m=min(r['clearance_m'] for r in records if r['phase']=='TRANSIT'),base_world=m.B.tolist(),place_blend_progress=blend_progress,arm_base_overlap_samples=overlap,return_arm_base_overlap_samples=return_overlap)
  if use_nav2:
   guarded=[r for r in records if 'transit_footprint_clearance'in r]
   result.update(forward_only_transit=forward_only,extra_reverse_exit_m=turn_plan['extra_reverse_exit_m']if turn_plan is not None else None,required_footprint_padding_m=.08,planning_footprint_padding_m=.12,minimum_logged_padded_clearance_lower_bound_m=min(r['transit_footprint_clearance']['minimum_padded_clearance_m']for r in guarded),transit_reverse_command_samples=sum(r['vx'] < -1e-4 for r in records if r['phase']=='TRANSIT'),custom_dock_excluded_from_nav2_padding_claim=True,common_ready_reached_during_exit=common_ready_recorded if empty_return is not None else None)
   if curved:result.update(curved_departure=True,curve_duration_sim_s=egress_curve.duration,curve_reverse_distance_m=egress_curve.profile['reverse_distance_m'],stationary_turn_fallback_used=False)
  atomic_json(out/'result.json',result);return result
 finally:
  if egress_pool is not None:egress_pool.shutdown(wait=False,cancel_futures=True)
  if nav2_client is not None:nav2_client.close()
  m.sdk.set_command_sampler(None)
  m.sdk.send(ControlCommand(carry[m.ai],carry[m.ti],0.,0.,{}));m.mobile_mode=False
