"""Physical pantry pick/place integration, with measured lift and release checks."""
import argparse,json,time,re,subprocess,math,os
from bisect import bisect_right
from threading import Lock
from pathlib import Path
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation,Slerp
from tools.context import PROJECT_ROOT,RUNTIME_DIR,CONFIG_DIR
from tools.scene import snapshot
from tools.pose_goal import measured_controlled_tool
from tools.visual_mobile_workspace import config
from tools.gripper import state as hand_state,command as hand_command
from rby1_mobile_manipulation.adapters.sdk import LocalSdk
from rby1_mobile_manipulation.models import ControlCommand
from rby1_mobile_manipulation.runtime import command_lock,atomic_json

def unexpected_table_contacts(contacts,escape,phase,simulation_time_s):
 allowed=set()
 if escape and phase=='PARK_LEFT_CLEARANCE' and simulation_time_s<=escape['until_sim_s']:
  allowed={tuple(pair) for pair in escape['pairs'] if '/DG3FB_left/' in pair[0] and pair[1].endswith('/pink_box_front')}
 return [c for c in contacts if (c.get('hand_body'),c.get('environment_body')) not in allowed]

def furniture_contact_evidence(grip):
 """Keep observed zero distinct from an absent legacy monitor, without IO."""
 evidence=dict(furniture_contacts=grip.get('pantry_table_contacts',[]),
  furniture_contact_count=len(grip['pantry_table_contacts']) if 'pantry_table_contacts' in grip else None,
  furniture_contact_scope='gripper_links_only',
  furniture_contact_source_wall_time_unix=grip.get('wall_time_unix'),
  full_body_furniture_monitor_available='full_body_furniture_monitor' in grip)
 for key in ('full_body_furniture_contacts','full_body_furniture_contact_event_count',
             'full_body_furniture_recent_events','full_body_furniture_monitor'):
  if key in grip:evidence[key]=grip[key]
 return evidence

def full_body_furniture_fault(m,grip):
 """Retained begin counter catches contact pulses between normal checks."""
 counter=grip.get('full_body_furniture_contact_event_count')
 if 'full_body_furniture_contact_event_count' in grip:
  if isinstance(counter,bool) or not isinstance(counter,int) or counter<0:
   return 'Invalid full-body furniture contact event counter'
  if not hasattr(m,'_full_body_furniture_event_baseline_count'):
   m._full_body_furniture_event_baseline_count=counter
  if counter<m._full_body_furniture_event_baseline_count:
   return 'Full-body furniture contact monitor counter regressed'
 if grip.get('full_body_furniture_contacts'):
  return 'Full-body/furniture contact'
 if counter is not None and counter>m._full_body_furniture_event_baseline_count:
  return 'Full-body/furniture contact event since baseline'
 return None

class Manipulator:
 def __init__(self,out,start_stream=True,speed_scale=1.,sdk=None):
  if not 0<speed_scale<=2:raise ValueError('Trial speed scale must be in (0, 2]')
  if sdk is not None and start_stream:raise ValueError('A shared SDK stream is started only by its owner')
  self.speed_scale=float(speed_scale);self.enable_adaptive_descent=True
  cfg,_,_=config();cfg.update(sdk_send_period_s=.02,sdk_control_hold_time_s=.5,max_joint_speed_rad_s=.5*self.speed_scale,max_joint_acceleration_rad_s2=.8*self.speed_scale**2)
  self._owns_sdk=sdk is None;self.sdk=LocalSdk(cfg) if self._owns_sdk else sdk;self.q=np.array(self.sdk.initial.position if self._owns_sdk else self.sdk.state().position);self.ai=list(self.sdk.model.right_arm_idx);self.ti=list(self.sdk.model.torso_idx);self.ix=self.ti+self.ai;self.B=np.array(snapshot()['world_transforms']['base']);self.tool=np.array(cfg['tool_frame']['ee_to_tcp']);self.d=self.sdk.dynamics;self.ds=self.d.make_state(['base','ee_right','link_torso_5'],self.sdk.model.robot_joint_names);self.ds.set_q(self.q);self.d.compute_forward_kinematics(self.ds);self.lo=np.array(self.d.get_limit_q_lower(self.ds)).ravel();self.hi=np.array(self.d.get_limit_q_upper(self.ds)).ravel();self.out=out;self.phase='PREFLIGHT';self.loaded=False;self.offset=None;self.lastcheck=0.;self.lastsim=None;self.log=(out/'history.jsonl').open('w')
  if start_stream:self.sdk.start();self.send(self.q)
 def send(self,q):
  if getattr(self,'mobile_mode',False):
   # During a transfer self.B is the previous work frame. A zero hold must
   # never run that old frame's stationary position correction.
   self.sdk.send(ControlCommand(q[self.ai],q[self.ti],0.,0.,{}));return
  B=getattr(self,'measured_base',self.B);yaw=math.atan2(B[1,0],B[0,0]);refyaw=math.atan2(self.B[1,0],self.B[0,0]);e=math.atan2(math.sin(refyaw-yaw),math.cos(refyaw-yaw));axle=B[:2,3]+B[:2,:2]@np.array([.228,0.]);ref=self.B[:2,3]+self.B[:2,:2]@np.array([.228,0.]);v=float(np.clip((ref-axle)@B[:2,0],-.03,.03));w=float(np.clip(2*e,-.08,.08));self.sdk.send(ControlCommand(q[self.ai],q[self.ti],v,w,{}))
 def fault_hold(self):
  # Faults must never replay position corrections from a stale base snapshot.
  if getattr(self.sdk,'left_arm_hold',None) is not None:
   self.sdk.left_arm_hold=self.q[list(self.sdk.model.left_arm_idx)].copy()
  self.sdk.send(ControlCommand(self.q[self.ai],self.q[self.ti],0.,0.,{}))
 def obj(self):
  if os.environ.get('RBY1_GATEWAY_SOCKET'):
   return self.obj_at_scene(snapshot())
  from rby1_mobile_manipulation.adapters.sim_json import read_sim_json
  raw=read_sim_json('rby1_pantry_state.json',self.sdk.config.get('simulator_container','rby1-research-isaac61'));o=next(x for x in raw['two_tables']['objects'] if x['id']==getattr(self,'object_id','red_can'))
  if o.get('kinematic_enabled',True):raise RuntimeError('Physical dynamic '+getattr(self,'object_id','red_can')+' required')
  return np.array(o['position_world_m'])
 def obj_at_scene(self,scene):
  if not os.environ.get('RBY1_GATEWAY_SOCKET'):return self.obj()
  from rby1_mobile_manipulation.adapters.sim_json import read_remote_state_at_sim
  raw=read_remote_state_at_sim('pantry_state',scene['simulation_time_s'])
  o=next(x for x in raw['two_tables']['objects'] if x['id']==getattr(self,'object_id','red_can'))
  if o.get('kinematic_enabled',True):raise RuntimeError('Physical dynamic '+getattr(self,'object_id','red_can')+' required')
  self.last_object_observation=dict(raw['coherence'],source_wall_time_unix=raw['source_wall_time_unix'],
   simulation_time_s=raw['simulation_time_s'])
  return np.array(o['position_world_m'])
 def _write_history(self,entry):
  entry['monotonic_s'] = time.monotonic()
  if hasattr(self,'_full_body_furniture_event_baseline_count'):
   entry['full_body_furniture_event_baseline_count']=self._full_body_furniture_event_baseline_count
  self.log.write(json.dumps(entry)+'\n');self.log.flush();atomic_json(self.out/'status.json',entry)
 def _record_guard_fault(self,s,B,reason,grip=None,position=None,tcp=None,fixed_base=None,diagnostic=None):
  entry=dict(record_type='guard_fault',guard_fault=reason,object_id=getattr(self,'object_id','red_can'),
   phase=self.phase,wall_time_unix=time.time(),simulation_time_s=s.get('simulation_time_s'),
   base_world=B.tolist(),joint_target_rad=self.q.tolist(),loaded=self.loaded)
  if 'joint_positions_rad' in s:entry['joint_position_rad']=s['joint_positions_rad']
  if position is not None:entry['can_world_m']=position.tolist()
  if tcp is not None:entry['tcp_world']=tcp.tolist()
  if grip is not None:entry.update(furniture_contact_evidence(grip))
  if fixed_base is not None:entry['fixed_blue_work_base_guard']=fixed_base
  if diagnostic is not None:entry.update(diagnostic)
  self._write_history(entry)
 def check(self):
  if (RUNTIME_DIR/'stop_pick_place').exists() or any(p.exists() for p in getattr(self,'stop_paths',[])):raise RuntimeError('Stop requested')
  s=snapshot();B=np.array(s['world_transforms']['base']);self.measured_base=B
  self.last_checked_simulation_time_s = s['simulation_time_s']
  if (not getattr(self,'mobile_mode',False) and np.linalg.norm(B[:2,3]-self.B[:2,3])>.05) or abs(B[2,3])>.04 or B[2,2]<.98:raise RuntimeError('Stationary base stability guard')
  fixed_base=None;fixed_guard=getattr(self,'fixed_blue_work_base_guard',None)
  if fixed_guard is not None:
   try:fixed_base=fixed_guard.check(B)
   except RuntimeError as error:
    self._record_guard_fault(s,B,str(error));raise
  if time.monotonic()-self.lastcheck<.15:return s
  self.lastcheck=time.monotonic();g=hand_state();p=self.obj_at_scene(s);tcp=measured_controlled_tool(s)
  contacts=g.get('pantry_table_contacts',[])
  escape=getattr(self,'left_clearance_contact_escape',None)
  contact_fault=full_body_furniture_fault(self,g)
  if contact_fault is None and unexpected_table_contacts(contacts,escape,self.phase,s['simulation_time_s']):contact_fault='Hand/furniture contact'
  if contact_fault:
   self._record_guard_fault(s,B,contact_fault,g,p,tcp,fixed_base);raise RuntimeError(contact_fault)
  relative=tcp[:3,:3].T@(p-tcp[:3,3]) if hasattr(self,'grasp_relative') else p-tcp[:3,3];expected=self.grasp_relative if hasattr(self,'grasp_relative') else self.offset
  if self.loaded and np.linalg.norm(relative-expected)>.045:
   self._record_guard_fault(s,B,'Object slip relative to TCP',g,p,tcp,fixed_base,dict(
    object_relative_tcp_m=relative.tolist(),expected_relative_tcp_m=np.asarray(expected).tolist(),
    slip_error_m=float(np.linalg.norm(relative-expected)),slip_limit_m=.045,
    object_observation=getattr(self,'last_object_observation',None)))
   raise RuntimeError('Object slip relative to TCP')
  trace = getattr(self, '_descent_feedback', None)
  if trace is not None:
   request_mono = time.monotonic()
   request_wall = time.time()
  sdk_state = self.sdk.state()
  if trace is not None:
   received_mono = time.monotonic()
   received_wall = time.time()
   sent_target = self.sdk.last_traced_command_before(request_mono)
  measured_q=np.array(sdk_state.position);self.ds.set_q(measured_q);self.d.compute_forward_kinematics(self.ds);measured_torso=np.array(self.d.compute_transformation(self.ds,0,2))
  if trace is not None:
   trace.append(dict(request_monotonic_s=request_mono, request_wall_time_unix=request_wall,
                     received_monotonic_s=received_mono, received_wall_time_unix=received_wall,
                     sdk_timestamp=sdk_state.timestamp.isoformat(),
                     scene_wall_time_unix=s.get('source_wall_time_unix', s['wall_time_unix']), scene_simulation_time_s=s['simulation_time_s'],
                     joint_position_rad=measured_q.tolist(), torso_xy_base_m=measured_torso[:2,3].tolist(),
                     torso_xy_reference_m=np.asarray(self.torso_xy_reference).tolist(),
                     completed_send_sequence=None if sent_target is None else sent_target['sequence'],
                     target_phase_s=None if sent_target is None or sent_target['trajectory'] is None
                     else sent_target['trajectory']['phase_time_s'],
                     torso_tracking_error_rad=None if sent_target is None or sent_target['torso_target_rad'] is None
                     else (measured_q[self.ti] - sent_target['torso_target_rad']).tolist()))
  if hasattr(self,'torso_xy_reference'):
   torso_error=float(np.linalg.norm(measured_torso[:2,3]-self.torso_xy_reference))
   if torso_error>.008:
    self._record_guard_fault(s,B,'Measured torso XY constraint',g,p,tcp,fixed_base,dict(
     torso_in_base=measured_torso.tolist(),torso_xy_reference_m=np.asarray(self.torso_xy_reference).tolist(),
     torso_xy_error_m=torso_error,torso_xy_limit_m=.008,joint_position_rad=measured_q.tolist(),
     joint_position_source='Same SDK state as torso forward kinematics'))
    raise RuntimeError('Measured torso XY constraint')
  work_guard=getattr(self,'work_table_guard',None)
  table_clearance=None
  if work_guard is not None and work_guard.can_replace_map_check(B):
   try:table_clearance=work_guard.check(B,measured_q)
   except RuntimeError as error:
    self._record_guard_fault(s,B,str(error),g,p,tcp,fixed_base);raise
  left_clearance=None;left_guard=getattr(self,'left_hand_box_guard',None)
  if left_guard is not None:
   try:
    diagnostic=left_guard.check(B,measured_q)
    if diagnostic is not None:left_clearance={key:value for key,value in diagnostic.items() if key!='rows'}
   except RuntimeError as error:
    self._record_guard_fault(s,B,str(error),g,p,tcp,fixed_base);raise
  entry=dict(object_id=getattr(self,'object_id','red_can'),joint_position_rad=measured_q.tolist(),joint_target_rad=self.q.tolist(),wall_time_unix=time.time(),phase=self.phase,simulation_time_s=s['simulation_time_s'],tcp_world=tcp.tolist(),can_world_m=p.tolist(),base_world=B.tolist(),torso_in_base=measured_torso.tolist(),loaded=self.loaded,contacts=g.get('pantry_object_contacts',{}).get(getattr(self,'object_id','red_can'),[]))
  if hasattr(self,'torso_xy_reference'):
   entry['torso_xy_error_m'] = torso_error
  entry.update(furniture_contact_evidence(g))
  if table_clearance is not None:entry['work_table_clearance']=table_clearance
  if left_clearance is not None:entry['left_hand_box_clearance']=left_clearance
  if fixed_base is not None:entry['fixed_blue_work_base_guard']=fixed_base
  self._write_history(entry)
  return s
 def wait(self,seconds):
  start=snapshot()['simulation_time_s']
  while True:
   s=self.check();self.send(self.q)
   if s['simulation_time_s']-start>=seconds:return
   time.sleep(.03)
 def solve(self,world,seed,body_xy=None,torso_yaw=None):
  target=np.linalg.inv(self.B)@world;q=seed.copy();initial=q[self.ix].copy()
  # Torso yaw and height are task variables. Keep ready torso XY and level
  # roll/pitch fixed; never gain reach by translating the chest forward.
  ready=json.loads((CONFIG_DIR/'default_pose.json').read_text());reference=q.copy();reference[self.ti]=np.deg2rad(ready['torso_deg']);self.ds.set_q(reference);self.d.compute_forward_kinematics(self.ds);body_reference=np.array(self.d.compute_transformation(self.ds,0,2));bodyR=body_reference[:3,:3]
  if body_xy is not None:body_reference[:2,3]=body_xy
  def residual(x):
   q[self.ix]=x;self.ds.set_q(q);self.d.compute_forward_kinematics(self.ds);a=np.array(self.d.compute_transformation(self.ds,0,1))@self.tool;b=np.array(self.d.compute_transformation(self.ds,0,2))
   yaw_cost=[] if torso_yaw is None else [.2*math.atan2(math.sin(math.atan2(b[1,0],b[0,0])-torso_yaw),math.cos(math.atan2(b[1,0],b[0,0])-torso_yaw))]
   height_cost=[] if not hasattr(self,'place_torso_height_m') else [2*(b[2,3]-self.place_torso_height_m)]
   return np.r_[height_cost,yaw_cost,5*(a[:3,3]-target[:3,3]),Rotation.from_matrix(target[:3,:3]@a[:3,:3].T).as_rotvec(),5*b[:2,2],20*(b[:2,3]-body_reference[:2,3]),.005*(x-initial),2*max(0.,1.05-b[2,3]),2*max(0.,b[2,3]-1.3)]
  lower=self.lo[self.ix].copy()+.03;upper=self.hi[self.ix].copy()-.03
  if hasattr(self,'torso_posture_limits_deg'):
   limits=np.deg2rad(self.torso_posture_limits_deg);lower[:len(self.ti)]=np.maximum(lower[:len(self.ti)],-limits);upper[:len(self.ti)]=np.minimum(upper[:len(self.ti)],limits)
  if getattr(self,'place_z_only',False):
   lower[len(self.ti)-1]=initial[len(self.ti)-1]-1e-7;upper[len(self.ti)-1]=initial[len(self.ti)-1]+1e-7
  if getattr(self,'fixed_torso_for_ik',False):
   lower[:len(self.ti)]=initial[:len(self.ti)]-1e-7;upper[:len(self.ti)]=initial[:len(self.ti)]+1e-7
  epsilon=np.minimum(1e-4,(upper-lower)/4)
  sol=least_squares(residual,np.clip(initial,lower+epsilon,upper-epsilon),bounds=(lower,upper),max_nfev=250);q[self.ix]=sol.x;residual(sol.x);a=np.array(self.d.compute_transformation(self.ds,0,1))@self.tool;pe=np.linalg.norm(a[:3,3]-target[:3,3]);ae=np.linalg.norm(Rotation.from_matrix(target[:3,:3]@a[:3,:3].T).as_rotvec())
  b=np.array(self.d.compute_transformation(self.ds,0,2));body_xy_error=np.linalg.norm(b[:2,3]-body_reference[:2,3]);body_angle=math.acos(float(np.clip(b[2,2],-1,1)))
  if pe>.003 or ae>math.radians(1.5) or body_xy_error>.003 or body_angle>math.radians(1):raise RuntimeError(f'Yaw/Z torso IK failed: TCP {pe:.4f}m, torso XY {body_xy_error:.4f}m')
  return q.copy()
 def execute(self,points,phase):
  self.phase=phase;print(phase,flush=True)
  if self.speed_scale>1:
   # One phase clock avoids a feedback-frame wait at every short waypoint.
   # A timing reference can reproduce a measured baseline at the requested rate.
   if getattr(self,'remote_profile',{}).get('unified_motion_speed',False):
    from tools.unified_motion import execution_timed_motion,limits
    timed=execution_timed_motion(self,points)
    phase_scale=float(getattr(self,'phase_time_scale',{}).get(phase,1.))
    if phase == 'DESCEND' or phase.startswith('DESCEND_'):
     phase_scale *= getattr(self, 'descend_time_scale', 1.)
    if not math.isfinite(phase_scale) or phase_scale<1.:raise ValueError('Phase time scale must be finite and at least one')
    timed=timed.scaled(phase_scale);total=timed.duration;cum=timed.times;trajectory=timed.curve
    atomic_json(self.out/(phase.lower()+'_timing.json'),dict(policy='initial_reach_limits',duration_s=total,phase_time_scale=phase_scale,limits=limits(self.speed_profile)))
   else:
    targets=[self.q.copy()]+[p.copy() for p in points];durations=np.array([max(.12,float(np.max(np.abs(b[self.ix]-a[self.ix])))/.25*1.5) for a,b in zip(targets,targets[1:])]);multiplier=getattr(self,'phase_speed_multiplier',{}).get(phase,1.);total=getattr(self,'phase_duration_reference',{}).get(phase,float(durations.sum()))/(self.speed_scale*multiplier);durations*=total/durations.sum();cum=np.r_[0.,np.cumsum(durations)]
    from tools.joint_path import continuous_joint_path
    trajectory=continuous_joint_path(cum,targets)
   # Check the actual interpolant as well as the sparse planning waypoints.
   work_guard=getattr(self,'work_table_guard',None)
   table_work=work_guard is not None and work_guard.can_replace_map_check(self.B)
   left_guard=getattr(self,'left_hand_box_guard',None);left_minimum=None;left_sample_count=0
   if hasattr(self,'torso_xy_reference') or left_guard is not None:
    for sample in np.unique(np.r_[cum,np.linspace(0,total,max(3,int(total/.02)))]):
     sample_q=trajectory(sample)
     if hasattr(self,'torso_xy_reference'):
      self.ds.set_q(sample_q);self.d.compute_forward_kinematics(self.ds);torso=np.array(self.d.compute_transformation(self.ds,0,2))
      if np.linalg.norm(torso[:2,3]-self.torso_xy_reference)>.004 or torso[2,2]<math.cos(math.radians(1.2)):raise RuntimeError('Continuous path torso constraint')
     if table_work:work_guard.check(self.B,sample_q)
     if left_guard is not None:
      diagnostic=left_guard.check(self.B,sample_q);left_sample_count+=1
      if diagnostic is not None:
       compact={key:value for key,value in diagnostic.items() if key!='rows'}
       gap=compact.get('minimum',{}).get('gap_m',compact.get('minimum_gap_m',float('inf')))
       if left_minimum is None or gap<left_minimum['gap_m']:left_minimum=dict(gap_m=gap,phase_time_s=float(sample),diagnostic=compact)
   if left_guard is not None:
    atomic_json(self.out/(phase.lower()+'_interpolant_clearance.json'),dict(phase=phase,
     checked_curve=True,sample_count=left_sample_count,phase_duration_s=float(total),left_hand_box_minimum=left_minimum))
   from tools.simulation_clock import SimulationClock,SmoothSimulationClock
   clock_type=SmoothSimulationClock if getattr(self,'remote_profile',{}).get('smooth_phase_clock',False) else SimulationClock
   scene=snapshot();t0=scene['simulation_time_s'];wall=time.monotonic();clock=clock_type(t0,scene['wall_time_unix'])
   trace_descent = (phase == 'DESCEND' or phase.startswith('DESCEND_')) and hasattr(self, 'torso_xy_reference')
   if trace_descent and getattr(self, 'enable_adaptive_descent', False) and not hasattr(self, 'adaptive_descent_config'):
    self.adaptive_descent_config = json.loads((CONFIG_DIR/'short_can_motion.json').read_text())['descend_adaptive_provisional']
   adaptive_config = getattr(self, 'adaptive_descent_config', None) if trace_descent else None
   adaptive = None
   if adaptive_config is not None:
    from tools.adaptive_descent import AdaptiveDescentClock
    adaptive = AdaptiveDescentClock(total, **adaptive_config)
   clock_sample_lock = Lock()
   original_scene_wall = scene.get('source_wall_time_unix', scene['wall_time_unix'])
   def sample_command(now,command):
    with clock_sample_lock:
     source_elapsed = clock.now(now)-t0
     phase_time = (float(np.clip(source_elapsed, 0., total)) if adaptive is None
                   else adaptive.advance(source_elapsed, time.monotonic()))
     phase_rate = 1. if adaptive is None else adaptive.rate
     source_wall, source_sim = original_scene_wall, clock.sim
    q = np.asarray(trajectory(phase_time))
    status = command.status
    if trace_descent:
     status = dict(status, descent_trace=dict(phase_time_s=phase_time, phase_rate=phase_rate,
                   phase_progress=phase_time / total,
                   clock_scene_wall_time_unix=source_wall, clock_scene_simulation_time_s=source_sim))
    return ControlCommand(q[self.ai],q[self.ti],command.vx,command.wz,status)
   if trace_descent:
    self._descent_feedback = []
    self.sdk.begin_command_trace()
   self.sdk.set_command_sampler(sample_command)
   feedback_index = 0
   last_sdk_stamp = None
   try:
    while True:
     s = self.check()
     with clock_sample_lock:
      previous_sim = clock.sim
      clock.observe(s['simulation_time_s'], s['wall_time_unix'])
      if clock.sim > previous_sim:
       original_scene_wall = s.get('source_wall_time_unix', s['wall_time_unix'])
      elapsed = s['simulation_time_s']-t0
      done = elapsed >= total
      if adaptive is not None:
       if len(self._descent_feedback) > feedback_index:
        feedback = self._descent_feedback[feedback_index]
        feedback_index += 1
        stamp = feedback['sdk_timestamp']
        if last_sdk_stamp is not None and stamp < last_sdk_stamp:
         raise RuntimeError('SDK feedback timestamp regressed during descent')
        if stamp != last_sdk_stamp and feedback['target_phase_s'] is not None:
         joint_error = max(abs(x) for x in feedback['torso_tracking_error_rad'][1:4])
         xy_error = np.linalg.norm(np.asarray(feedback['torso_xy_base_m'])-self.torso_xy_reference)
         adaptive.observe(joint_error, xy_error, feedback['request_monotonic_s'], feedback['target_phase_s'])
        last_sdk_stamp = stamp
       elapsed = adaptive.phase_time_s
       done = adaptive.finished(time.monotonic())
     self.q = np.asarray(trajectory(np.clip(elapsed,0,total)))
     self.send(self.q)
     if done:break
     if time.monotonic()-wall>120:raise RuntimeError('Phase trajectory timeout')
     time.sleep(.01)
   finally:
    self.sdk.set_command_sampler(None)
    if trace_descent:
     sends = self.sdk.end_command_trace()
     feedback = self._descent_feedback
     self._descent_feedback = None
     send_times = [row['send_monotonic_s'] for row in sends]
     for row in feedback:
      before = bisect_right(send_times, row['request_monotonic_s'])
      through = bisect_right(send_times, row['received_monotonic_s'])
      row['last_send_sequence_before_request'] = before-1 if before else None
      row['send_sequences_during_request'] = list(range(before, through))
     atomic_json(self.out/('descend_sdk_trace.json' if phase=='DESCEND' else phase.lower()+'_sdk_trace.json'), dict(sender_targets=sends, feedback=feedback,
                            adaptive=adaptive_config, phase_time_s=None if adaptive is None else adaptive.phase_time_s,
                            nominal_duration_s=total, elapsed_wall_s=time.monotonic()-wall,
                            observed_elapsed_sim_s=clock.sim-t0))
   from tools.task_speed_profile import phase_settle_time
   self.q=points[-1].copy();self.send(self.q);self.wait(phase_settle_time(self,phase))
   if np.max(np.abs(np.array(self.sdk.state().position)[self.ix]-self.q[self.ix]))>.04:raise RuntimeError('Joint trajectory tracking error')
   return
  for target in points:
   start=self.q.copy();duration=max(.12,float(np.max(np.abs(target[self.ix]-start[self.ix])))/.25*1.5)/self.speed_scale;t0=snapshot()['simulation_time_s'];wall=time.monotonic()
   while True:
    s=self.check();alpha=float(np.clip((s['simulation_time_s']-t0)/duration,0,1));blend=alpha*alpha*(3-2*alpha);self.q=start+(target-start)*blend;self.send(self.q)
    if alpha>=1:break
    if time.monotonic()-wall>60:raise RuntimeError('Joint segment timeout')
    time.sleep(.025)
  self.q=points[-1].copy();self.wait(.4)
  measured=np.array(self.sdk.state().position)
  if np.max(np.abs(measured[self.ix]-self.q[self.ix]))>.04:raise RuntimeError('Joint trajectory tracking error')
 def cartesian(self,start,end,seed,torso_yaw=None):
  n=max(3,int(np.linalg.norm(end[:3,3]-start[:3,3])/getattr(self,'cartesian_step_m',.008))+1);rots=Slerp([0,1],Rotation.from_matrix(np.array([start[:3,:3],end[:3,:3]])));points=[];q=seed.copy();self.ds.set_q(q);self.d.compute_forward_kinematics(self.ds);b=np.array(self.d.compute_transformation(self.ds,0,2));initial_yaw=math.atan2(b[1,0],b[0,0])
  for alpha in np.linspace(0,1,n)[1:]:
   T=end.copy();T[:3,3]=(1-alpha)*start[:3,3]+alpha*end[:3,3];T[:3,:3]=rots(alpha).as_matrix();yaw=None if torso_yaw is None else initial_yaw+alpha*math.atan2(math.sin(torso_yaw-initial_yaw),math.cos(torso_yaw-initial_yaw));sol=self.solve(T,q,torso_yaw=yaw)
   if np.max(np.abs(sol[self.ix]-q[self.ix]))>.25:raise RuntimeError(f'IK branch discontinuity toward {end[:3,3].tolist()}: {float(np.max(np.abs(sol[self.ix]-q[self.ix]))):.3f}rad')
   points.append(sol);q=sol
  return points
 def close(self):
  if self._owns_sdk:self.sdk.close()
  self.log.close()

def main():
 p=argparse.ArgumentParser();p.add_argument('--candidate',type=Path,required=True);p.add_argument('--detection',type=Path,required=True);p.add_argument('--name',required=True);p.add_argument('--place-held',action='store_true');p.add_argument('--carry-only',action='store_true');a=p.parse_args();out=PROJECT_ROOT/'verification/pick_place_20261027'/a.name;out.mkdir(parents=True,exist_ok=True);(RUNTIME_DIR/'stop_pick_place').unlink(missing_ok=True);f=json.loads(a.candidate.read_text());d=json.loads(a.detection.read_text());boxes=[m for m in d['matches']['place'] if m.get('container_geometry',{}).get('ok')];box=boxes[0]['container_geometry'];center=np.array(box['position_world_m']);pre=np.array(f['pregrasp_pose_world']);grasp=np.array(f['grasp_pose_world']);result={'passed':False,'object_attachment':False,'candidate_id':f['id']};m=None
 with command_lock():
  try:
   m=Manipulator(out);initial=measured_controlled_tool(snapshot());paths={};gain=None
   if a.place_held:
    g=hand_state();right=next(h for h in g['hands'] if h['side']=='right')
    if right['command']!='grasp_force':raise RuntimeError('No active force grasp to resume')
    lift=initial.copy();seed=m.q.copy();m.offset=m.obj()-initial[:3,3];m.loaded=True
   else:
    hand_command('open');seed=m.q.copy();prior=json.loads((PROJECT_ROOT/'verification/frozen_blend_20261023/facing_plan.json').read_text())['selected'];seed[m.ti]=prior['torso_joint_rad'];seed[m.ai]=prior['right_arm_rad'];qpre=m.solve(pre,seed);qgrasp=m.cartesian(pre,grasp,qpre);lift=grasp.copy();lift[2,3]=max(1.04,center[2]+.13);qlift=m.cartesian(grasp,lift,qgrasp[-1]);seed=qlift[-1];paths.update(PREGRASP=[qpre],DESCEND=qgrasp,LIFT=qlift)
   if a.carry_only:
    carry=lift.copy();carry[:3,3]=(m.B@np.array([.36,-.22,1.07,1.]))[:3];paths['CARRY_POSTURE']=m.cartesian(lift,carry,seed)
   else:
    above=lift.copy();above[:2,3]=center[:2];above[2,3]=max(lift[2,3],center[2]+.13);qabove=m.cartesian(lift,above,seed);release=above.copy();release[2,3]=center[2]+.08;qrelease=m.cartesian(above,release,qabove[-1]);retreat=release.copy();retreat[2,3]+=.08;retreat[:2,3]=(release[:2,3]+pre[:2,3])/2;qretreat=m.cartesian(release,retreat,qrelease[-1]);paths.update(TRANSFER_ABOVE_BOX=qabove,LOWER_ABOVE_BOX=qrelease,RETREAT=qretreat)
   atomic_json(out/'preflight.json',dict(candidate=f,place_detection=boxes[0],joint_paths={k:[q.tolist() for q in v] for k,v in paths.items()},uses_simulator_object_poses_for_targets=False))
   if not a.place_held:
    m.execute(paths['PREGRASP'],'PREGRASP');m.execute(paths['DESCEND'],'DESCEND');m.wait(.5);m.phase='CLOSE';hand_command('grasp_force',force_n=5.);m.wait(2.);g=hand_state();cs=g.get('pantry_object_contacts',{}).get(getattr(self,'object_id','red_can'),[]);fingers={int(re.search(r'l_dg_(\d)_',c['body']).group(1)) for c in cs if '/DG3FB_right/' in c['body'] and re.search(r'l_dg_(\d)_',c['body'])}
    if not (1 in fingers and bool(fingers & {2,3})):raise RuntimeError('No opposing finger contact; lift skipped')
    start_can=m.obj();m.offset=start_can-measured_controlled_tool(snapshot())[:3,3];m.loaded=True;m.execute(paths['LIFT'],'LIFT');m.wait(1.);gain=float(m.obj()[2]-start_can[2])
    if gain<.08:raise RuntimeError('Physical lift not established')
   if a.carry_only:
    m.execute(paths['CARRY_POSTURE'],'CARRY_POSTURE');m.wait(2.);result.update(passed=True,scope='Physical can lift and compact carry posture; no navigation or placement yet',lift_gain_m=gain,body_joint_positions=m.q.tolist(),can_to_tcp_world_m=m.offset.tolist(),tcp_world=measured_controlled_tool(snapshot()).tolist(),continuous_final_hold=True)
   else:
    m.execute(paths['TRANSFER_ABOVE_BOX'],'TRANSFER_ABOVE_BOX');m.execute(paths['LOWER_ABOVE_BOX'],'LOWER_ABOVE_BOX');m.loaded=False;m.phase='RELEASE';hand_command('open');m.wait(3.);m.execute(paths['RETREAT'],'RETREAT');m.wait(2.);can=m.obj();half=np.sort(np.array(box['outer_rim_size_m']))/2-.025;inside=bool(np.all(abs(can[:2]-center[:2])<half) and .76<can[2]<center[2]);g=hand_state();right=next(h for h in g['hands'] if h['side']=='right');result.update(passed=inside and right['position_error_deg']<5,place_query=d['queries']['place'],lift_gain_m=gain,resumed_held_object=a.place_held,released_can_world_m=can.tolist(),box_center_world_m=center.tolist(),inside_box=inside,hand_open_error_deg=right['position_error_deg'],continuous_final_hold=True,scope='Simulator physical dynamic can; whole-body pick/place; object truth only for outcome/slip verification')
   atomic_json(out/'result.json',result)
   if not result['passed']:raise RuntimeError('Release result not inside box')
   m.phase='HOLD';print(json.dumps(result),flush=True)
   while not (RUNTIME_DIR/'stop_pick_place').exists():m.wait(.2)
  except Exception as e:
   result.update(passed=False,error=str(e));atomic_json(out/'result.json',result);raise
  finally:
   if m:m.close()
if __name__=='__main__':main()
