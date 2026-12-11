"""Prepare a filming take: hold ready pose, return simulator base to start, place far goal."""
import json,time
from tools.context import PROJECT_ROOT as ROOT, CONFIG_DIR, RUNTIME_DIR as RUN
import numpy as np
import rby1_sdk as rby
from tools.scene import snapshot, place
from rby1_mobile_manipulation.core.base_workspace_policy import base_pose_velocity


def main():
    import argparse
    parser = argparse.ArgumentParser(description='Return the simulator to filming origin and place a far goal')
    parser.parse_args()
    RUN.mkdir(parents=True, exist_ok=True)
    stop=RUN/'stop_live_blend';stop.touch();time.sleep(.5)
    robot=rby.create_robot('127.0.0.1:50051','a')
    if not robot.connect():raise RuntimeError('Simulator unavailable')
    if robot.get_control_manager_state().state!=rby.ControlManagerState.State.Enabled:raise RuntimeError('Control manager not enabled')
    model=robot.model();cfg=json.loads((CONFIG_DIR/'live_blending_config.json').read_text());pose=json.loads((CONFIG_DIR/'default_pose.json').read_text());ref=json.loads((CONFIG_DIR/'torso_z_reference.json').read_text())
    positions={'torso':np.array(ref['torso_joint_positions_rad']),'right_arm':np.deg2rad(pose['right_arm_deg']),'left_arm':np.deg2rad(pose['left_arm_deg'])}
    def command(v,w,minimum=.05):
     body=rby.BodyComponentBasedCommandBuilder()
     for group,q in positions.items():
      getattr(body,'set_'+group+'_command')(rby.JointPositionCommandBuilder().set_minimum_time(minimum).set_position(q).set_velocity_limit(np.full(len(q),.35)).set_command_header(rby.CommandHeaderBuilder().set_control_hold_time(.3)))
     mobility=rby.SE2VelocityCommandBuilder().set_minimum_time(minimum).set_velocity([v,0.],w).set_acceleration_limit([.1,.1],.25).set_command_header(rby.CommandHeaderBuilder().set_control_hold_time(.3))
     return rby.RobotCommandBuilder().set_command(rby.ComponentBasedCommandBuilder().set_body_command(body).set_mobility_command(mobility))
    feedback=robot.send_command(command(0.,0.,5.),1).get()
    if feedback.finish_code!=rby.RobotCommandFeedback.FinishCode.Ok:raise RuntimeError(str(feedback.finish_code))
    print('Travel-ready pose applied; returning base to filming origin',flush=True)
    reset_cfg=dict(cfg,max_base_speed_m_s=.1,base_position_tolerance_m=.015)
    # Explicit pose reset only: the filming demo uses the task-based controller.
    artificial_goal=np.r_[reset_cfg['preferred_target_xy_m'],1.]
    stream=robot.create_command_stream();start=time.monotonic();pv=pw=0.;last=start
    try:
     while time.monotonic()-start<120:
      now=time.monotonic();dt=min(now-last,.15);last=now
      s=snapshot();B=np.array(s['world_transforms']['base'])
      v,w,d,e,_=base_pose_velocity(B,artificial_goal,0.,reset_cfg)
      v=float(np.clip(v,pv-.1*dt,pv+.1*dt));w=float(np.clip(w,-.22,.22));w=float(np.clip(w,pw-.25*dt,pw+.25*dt))
      if d<.015 and abs(e)<.02:v=0.;w=0.;break
      stream.send_command(command(v,w));pv=v;pw=w
      time.sleep(max(0.,.05-(time.monotonic()-now)))
     else:raise RuntimeError('Base return timed out')
    finally:
     stream.cancel();stream.wait()
     deadline=time.monotonic()+5
     while robot.get_control_manager_state().control_state!=rby.ControlManagerState.ControlState.Idle and time.monotonic()<deadline:time.sleep(.02)
     robot.send_command(command(0.,0.,.5),1).get()
    time.sleep(.5)
    actual=snapshot();B=np.array(actual['world_transforms']['base']);point=(B@np.array([2.2,0.,1.2,1.]))[:3];place(point)
    q=np.array(robot.get_state().position);errors={k:float(np.max(np.abs(np.rad2deg(q[getattr(model,k+'_idx')]-v)))) for k,v in positions.items()}
    if max(errors.values())>2.:raise RuntimeError('Ready posture error: '+str(errors))
    report={'wall_time_unix':time.time(),'base_world':B.tolist(),'far_goal_world_m':point.tolist(),'ready_joint_error_deg':errors}
    (RUN/'filming_start.json').write_text(json.dumps(report,indent=2)+'\n');print(json.dumps(report,indent=2),flush=True)


if __name__ == '__main__':
    main()
