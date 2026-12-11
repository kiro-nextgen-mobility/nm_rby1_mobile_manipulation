"""Single-owner SDK command stream, isolated from control math."""
import os
import time
import threading
import numpy as np


class LocalSdk:
    def __init__(self, config):
        # Lazy import: core/tests and ROS interface can import without the SDK.
        import rby1_sdk as rby
        self.rby = rby
        self.config = config
        self.address = config.get('sdk_address') or os.environ.get('RBY1_SDK_ADDRESS') or '127.0.0.1:50051'
        self.robot = rby.create_robot(self.address, 'a')
        if not self.robot.connect():
            raise RuntimeError(f'Simulator SDK unavailable at {self.address}')
        self.require_enabled()
        self.model = self.robot.model()
        self.dynamics = self.robot.get_dynamics()
        self.initial = self.robot.get_state()
        limits_state=self.dynamics.make_state(['base'],self.model.robot_joint_names)
        limits_state.set_q(np.asarray(self.initial.position))
        self.dynamics.compute_forward_kinematics(limits_state)
        self._model_velocity_limits=np.minimum(np.abs(np.asarray(self.dynamics.get_limit_qdot_lower(limits_state)).ravel()),np.asarray(self.dynamics.get_limit_qdot_upper(limits_state)).ravel())
        self._model_acceleration_limits=np.minimum(np.abs(np.asarray(self.dynamics.get_limit_qddot_lower(limits_state)).ravel()),np.asarray(self.dynamics.get_limit_qddot_upper(limits_state)).ravel())
        self.stream = None
        self._sender_thread = None
        self._sender_stop = threading.Event()
        self._latest_command = None
        self._latest_command_time = 0.
        self._sender_error = None
        self.sender_times = []
        self._command_sampler = None
        self._last_sampled_command = None

    def require_enabled(self):
        state = self.robot.get_control_manager_state()
        if state.state != self.rby.ControlManagerState.State.Enabled:
            raise RuntimeError('Control manager not enabled; initialize simulator ready pose first')

    def state(self):
        self.require_enabled()
        return self.robot.get_state()

    def build(self, arm, vx, wz, torso=None, hold_time=.25):
        rby = self.rby
        cfg = self.config
        hold_time=cfg.get('sdk_control_hold_time_s',hold_time)
        body = rby.BodyComponentBasedCommandBuilder()
        left_hold=getattr(self,'left_arm_hold',None)
        positions = [('torso', np.array(self.initial.position)[self.model.torso_idx] if torso is None else torso),
                     ('left_arm', np.array(self.initial.position)[self.model.left_arm_idx] if left_hold is None else left_hold),
                     ('right_arm', arm)]
        for group, q in positions:
            velocity=cfg.get('left_arm_hold_speed_rad_s',.25) if group=='left_arm' and left_hold is not None else cfg['max_joint_speed_rad_s']
            acceleration=cfg.get('left_arm_hold_acceleration_rad_s2',.8) if group=='left_arm' and left_hold is not None else cfg['max_joint_acceleration_rad_s2']
            jp = (rby.JointPositionCommandBuilder().set_minimum_time(.05)
                  .set_command_header(rby.CommandHeaderBuilder().set_control_hold_time(hold_time))
                  .set_position(q).set_velocity_limit(np.minimum(np.full(len(q), velocity),self._model_velocity_limits[getattr(self.model,group+'_idx')]))
                  .set_acceleration_limit(np.minimum(np.full(len(q), acceleration),self._model_acceleration_limits[getattr(self.model,group+'_idx')])))
            getattr(body, 'set_' + group + '_command')(jp)
        mobility = (rby.SE2VelocityCommandBuilder().set_minimum_time(.05)
                    .set_command_header(rby.CommandHeaderBuilder().set_control_hold_time(hold_time))
                    .set_velocity([vx, 0.], wz).set_acceleration_limit([cfg.get('base_command_acceleration_m_s2', .15)] * 2, cfg.get('base_command_yaw_acceleration_rad_s2', .3)))
        return rby.RobotCommandBuilder().set_command(rby.ComponentBasedCommandBuilder()
               .set_body_command(body).set_mobility_command(mobility))

    def start(self):
        self.stream = self.robot.create_command_stream()
        period=self.config.get('sdk_send_period_s',0.)
        if period:
            self._sender_stop.clear()
            def run():
                deadline=time.monotonic()
                try:
                    while not self._sender_stop.is_set():
                        command=self._latest_command
                        if command is not None:
                            command=self.command_for_time(time.monotonic())
                            self._send_periodic(command)
                            self.sender_times.append(time.monotonic())
                        deadline+=period
                        self._sender_stop.wait(max(0.,deadline-time.monotonic()))
                        if time.monotonic()-deadline>period:deadline=time.monotonic()
                except Exception as exc:self._sender_error=exc
            self._sender_thread=threading.Thread(target=run,daemon=True,name='rby1-sdk-sender')
            self._sender_thread.start()

    def begin_command_trace(self):
        self._command_trace = (threading.Lock(), [])

    def end_command_trace(self):
        lock, rows = self._command_trace
        with lock:
            self._command_trace = None
        return rows

    def last_traced_command_before(self, monotonic_time):
        trace = getattr(self, '_command_trace', None)
        if trace is None:
            return None
        # Records are appended after a successful send. Never block behind an
        # in-flight SDK call while pairing a feedback sample.
        for row in reversed(trace[1]):
            if row['send_return_monotonic_s'] <= monotonic_time:
                return row
        return None

    def _send_periodic(self, command):
        trace = getattr(self, '_command_trace', None)
        build_started = time.monotonic() if trace is not None else None
        packet = self.build(command.right_arm, command.vx, command.wz, command.torso)
        send_starts = getattr(self, 'send_start_times', None)
        if trace is None:
            if send_starts is not None:
                send_starts.append(time.monotonic())
            self.stream.send_command(packet)
            return
        lock, rows = trace
        with lock:
            if trace is not self._command_trace:
                if send_starts is not None:
                    send_starts.append(time.monotonic())
                self.stream.send_command(packet)
                return
            send_wall = time.time()
            send_mono = time.monotonic()
            if send_starts is not None:
                send_starts.append(send_mono)
            self.stream.send_command(packet)
            rows.append(dict(
                sequence=len(rows), build_start_monotonic_s=build_started,
                send_wall_time_unix=send_wall, send_monotonic_s=send_mono,
                send_return_monotonic_s=time.monotonic(),
                torso_target_rad=None if command.torso is None else np.asarray(command.torso).tolist(),
                right_arm_target_rad=np.asarray(command.right_arm).tolist(),
                vx_m_s=command.vx, wz_rad_s=command.wz,
                trajectory=getattr(command, 'status', {}).get('descent_trace'),
            ))

    def set_command_sampler(self, sampler):
        """Optional pure trajectory sampler; lease renewal stays with the control owner."""
        self._command_sampler=sampler
        self._last_sampled_command=None

    def command_for_time(self, now):
        from ..models import ControlCommand
        command=self._latest_command
        stop_requested=getattr(self,'stop_requested',None)
        fresh=(stop_requested is None or not stop_requested()) and now-self._latest_command_time<self.config.get('sdk_command_lease_s',.5)
        sampler=getattr(self,'_command_sampler',None)
        if fresh and sampler is not None:
            command=sampler(time.time(),command)
            self._last_sampled_command=command
        elif not fresh:
            last=getattr(self,'_last_sampled_command',None)
            command=last if last is not None else command
            command=ControlCommand(command.right_arm,command.torso,0.,0.,getattr(command,'status',{}))
        return command

    def send(self, command):
        if self._sender_error is not None:raise RuntimeError('SDK periodic sender failed') from self._sender_error
        if self._sender_thread is not None:
            self._latest_command_time=time.monotonic()
            self._latest_command=command
        else:self.stream.send_command(self.build(command.right_arm, command.vx, command.wz, command.torso))

    def close(self):
        if self.stream is None:
            return
        try:
            self._sender_stop.set()
            if self._sender_thread is not None:
                self._sender_thread.join(timeout=2.)
                if self._sender_thread.is_alive():raise RuntimeError('SDK sender did not stop')
            self.stream.cancel()
            self.stream.wait()
            deadline = time.monotonic() + 5.
            while self.robot.get_control_manager_state().control_state != self.rby.ControlManagerState.ControlState.Idle:
                if time.monotonic() > deadline:
                    raise RuntimeError('SDK command stream did not become idle')
                time.sleep(.02)
            if self.robot.get_control_manager_state().state == self.rby.ControlManagerState.State.Enabled:
                q = np.array(self.robot.get_state().position)
                feedback = self.robot.send_command(self.build(q[self.model.right_arm_idx], 0., 0., q[self.model.torso_idx]), 1).get()
                if getattr(self, 'verify_final_hold', False) and feedback.finish_code != self.rby.RobotCommandFeedback.FinishCode.Ok:
                    raise RuntimeError('SDK did not confirm the measured hold')
            elif getattr(self, 'verify_final_hold', False):
                raise RuntimeError('SDK cannot confirm hold because control is not enabled')
        finally:
            self.stream = None
