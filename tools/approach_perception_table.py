"""Bounded simulator-only straight approach for stationary detection validation."""
import time,json,subprocess,argparse
from pathlib import Path
import numpy as np
import rby1_sdk as r
from tools.context import SIMULATOR_CONTAINER,PROJECT_ROOT
from rby1_mobile_manipulation.runtime import command_lock

def base():
 d=json.loads(subprocess.check_output(['docker','exec',SIMULATOR_CONTAINER,'cat','/tmp/rby1_frame_snapshot.json'],text=True))
 if time.time()-d['wall_time_unix']>1:raise RuntimeError('Base telemetry stale')
 return np.array(d['world_transforms']['base'])
def main():
 p=argparse.ArgumentParser();p.add_argument('--target-y',type=float,default=.25);p.add_argument('--head-pitch',type=float,default=20.);a=p.parse_args()
 if not -.1<=a.target_y<=.3:raise ValueError('Validation stop must retain >=0.9m base-center/table-edge clearance')
 robot=r.create_robot('127.0.0.1:50051','a');assert robot.connect();model=robot.model();q=np.array(robot.get_state().position);B=base();initial=B.copy();yaw0=np.arctan2(B[1,0],B[0,0]);assert abs(yaw0-np.pi/2)<.15
 def cmd(v,w=0.):
  body=r.BodyComponentBasedCommandBuilder()
  for group,idx in [('torso',model.torso_idx),('left_arm',model.left_arm_idx),('right_arm',model.right_arm_idx)]:
   jp=r.JointPositionCommandBuilder().set_position(q[idx]).set_minimum_time(.05).set_velocity_limit(np.full(len(idx),.2)).set_command_header(r.CommandHeaderBuilder().set_control_hold_time(.3));getattr(body,'set_'+group+'_command')(jp)
  mobility=r.SE2VelocityCommandBuilder().set_velocity([v,0.],w).set_minimum_time(.05).set_acceleration_limit([.15,.15],.3).set_command_header(r.CommandHeaderBuilder().set_control_hold_time(.3))
  head=r.JointPositionCommandBuilder().set_position(np.deg2rad([0.,a.head_pitch])).set_minimum_time(.05).set_velocity_limit(np.full(2,.2)).set_command_header(r.CommandHeaderBuilder().set_control_hold_time(.3))
  return r.RobotCommandBuilder().set_command(r.ComponentBasedCommandBuilder().set_body_command(body).set_mobility_command(mobility).set_head_command(head))
 with command_lock():
  stream=robot.create_command_stream();deadline=time.monotonic()+120
  try:
   while time.monotonic()<deadline:
    B=base();yaw=np.arctan2(B[1,0],B[0,0]);remaining=a.target_y-B[1,3]
    if abs(B[0,3]-initial[0,3])>.15 or abs(yaw-yaw0)>.15:raise RuntimeError('Straight approach guard')
    if remaining<.015:break
    stream.send_command(cmd(min(.20,max(.025,remaining*.65)),np.clip(yaw0-yaw,-.08,.08)));time.sleep(.08)
   else:raise RuntimeError('Approach timeout')
  finally:
   for _ in range(5):stream.send_command(cmd(0.));time.sleep(.1)
   stream.cancel();stream.wait();robot.send_command(cmd(0.),1).get()
  result={'before':initial.tolist(),'after':base().tolist(),'head_pitch_deg':a.head_pitch,'minimum_base_center_to_table_edge_m':1.225-a.target_y,'scope':'Straight free-aisle setup motion only; arm/torso held, no pick or gaze tracking.'};(PROJECT_ROOT/'verification/perception_approach_20261021.json').write_text(json.dumps(result,indent=2));print(json.dumps(result),flush=True)
if __name__=='__main__':main()
