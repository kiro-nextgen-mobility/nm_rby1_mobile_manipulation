"""ROS boundary for the existing single-owner Thor short manipulation executor."""

from hashlib import sha256
import json
import math
import os
from pathlib import Path
import subprocess
from threading import Event
import time
from uuid import uuid4

import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.serialization import serialize_message
from std_msgs.msg import String

from rby1_interfaces.action import ExecuteSkill
from rby1_interfaces.srv import ControlLease, FreezeTargets

from .adapters.sim_json import check_remote_state_age
from .runtime import atomic_json
from .skill_ownership import SkillOwnership


def outcome(code, message, *, holding=False, placed=False, ready=False):
    return dict(success=not code, holding_object=holding, placement_verified=placed,
                ready_verified=ready, error_code=code, message=message)


def read_json(path):
    try:
        return json.loads(path.read_text())
    except FileNotFoundError:
        return None


def finish_worker(report, stop_reason):
    if report is None:
        message = 'Worker did not confirm SDK and sensor cleanup'
        if stop_reason:
            message = f'{stop_reason[0]} {stop_reason[1]}\n{message}'
        return outcome('OUTCOME_UNKNOWN', message, holding=True)
    holding = report.get('holding_object', False)
    placed, ready = report.get('placement_verified', False), report.get('ready_verified', False)
    if not report.get('safe_cleanup'):
        primary = f'{stop_reason[0]} {stop_reason[1]}' if stop_reason else report.get('message')
        cleanup = report.get('recovery_error', 'SDK or sensor recovery was not verified')
        message = '\n'.join(filter(None, (primary, cleanup)))
        return outcome('OUTCOME_UNKNOWN', message, holding=holding or not report.get('sdk_cleanup_verified'),
                       placed=placed, ready=ready)
    if stop_reason:
        code, message = stop_reason
    elif report.get('success') and placed and ready:
        code, message = '', 'Short pick and place verified'
    else:
        message = report.get('message', 'Existing executor did not verify success')
        if 'clock mismatch' in message.lower():
            code = 'CLOCK_UNCERTAIN'
        elif 'stale' in message.lower() or 'not advancing' in message.lower():
            code = 'STALE_SENSOR'
        elif 'owns the local SDK stream' in message or 'active control owner' in message:
            code = 'CONTROL_BUSY'
        elif 'footprint' in message.lower():
            code = 'MAP_COLLISION'
        elif 'torso xy' in message.lower():
            code = 'TORSO_XY_GUARD'
        elif 'opposing contacts' in message.lower():
            code = 'GRASP_NOT_CONFIRMED'
        else:
            code = 'PLACE_NOT_VERIFIED'
    return outcome(code, message, holding=holding, placed=placed, ready=ready)


class SkillCoordinator(Node):
    def __init__(self, worker=None, *, parameter_overrides=None):
        super().__init__('rby1_skill_coordinator', parameter_overrides=parameter_overrides)

        def param(name, default):
            return self.declare_parameter(name, default, ParameterDescriptor(read_only=True)).value

        self.enabled = param('enable_motion', False)
        self.runtime = Path(param('runtime_dir', ''))
        self.root = Path(param('project_root', ''))
        self.sdk_python = Path(param('sdk_python', ''))
        self.ros_python = Path(param('ros_python', ''))
        self.calibration = Path(param('source_clock_calibration', ''))
        self.max_age = param('target_max_age_s', 7.)
        if not self.runtime.is_absolute() or not 0 < self.max_age <= 10.:
            raise ValueError('Set absolute runtime_dir and target_max_age_s in (0, 10]')
        if self.enabled and worker is None and not all(path.is_absolute() and path.exists()
                for path in (self.root, self.sdk_python, self.ros_python, self.calibration)):
            raise ValueError('Motion requires explicit backend paths and current clock calibration')
        self.runtime.mkdir(parents=True, exist_ok=True)
        self.ownership = SkillOwnership(self.runtime/'skill_requests.sqlite3')
        self.worker = worker or self.run_worker
        self.prepare_on_lease = self.enabled and worker is None
        self.prepared = None
        self.receipt = None
        self.shutting_down = Event()
        self.group = ReentrantCallbackGroup()
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                         durability=DurabilityPolicy.VOLATILE)
        self.create_subscription(String, '/rby1/sim/scene_state', self.scene, qos)
        self.freeze = self.create_client(FreezeTargets, '/rby1/perception/freeze_targets',
                                         callback_group=self.group)
        self.lease_service = self.create_service(ControlLease, '/rby1/control/lease', self.lease)
        if self.prepare_on_lease:
            self.create_timer(.1, self.expire_prepared)
        self.action = ActionServer(self, ExecuteSkill, '/rby1/skills/execute', execute_callback=self.execute,
                                   goal_callback=self.goal, cancel_callback=self.cancel, callback_group=self.group)

    def scene(self, msg):
        try:
            data = json.loads(msg.data)
            source = float(data['wall_time_unix'])
            sim = float(data['simulation_time_s'])
            if math.isfinite(source) and math.isfinite(sim):
                previous = self.receipt
                if previous is None or (source > previous['source_wall_time_unix'] and
                                        sim > previous['simulation_time_s']):
                    self.receipt = dict(source_wall_time_unix=source,
                                        received_monotonic_s=time.monotonic(), simulation_time_s=sim)
        except (KeyError, ValueError, TypeError):
            return

    def stop_prepared(self, *, wait=False):
        if self.prepared is None:
            return
        _, directory, child = self.prepared
        if child.poll() is None:
            (directory/'stop').touch()
            if wait:
                child.wait(timeout=3.)

    def expire_prepared(self):
        if self.prepared is not None and not self.ownership.lease_current(self.prepared[0]):
            self.stop_prepared()

    def prepare_lease(self, token):
        self.stop_prepared(wait=True)
        directory = self.runtime/uuid4().hex
        directory.mkdir()
        env = os.environ.copy()
        for key in ('RBY1_GATEWAY_SOCKET', 'RBY1_CONFIG_DIR', 'RBY1_SOURCE_CLOCK_CALIBRATION'):
            env.pop(key, None)
        env['PYTHONPATH'] = str(self.root)
        with (directory/'runner.log').open('w') as log:
            child = subprocess.Popen([str(self.sdk_python), '-u', '-m', 'tools.short_skill_runner',
                                      str(directory), str(self.ros_python)], cwd=self.root, env=env,
                                     stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        self.prepared = token, directory, child
        deadline = time.monotonic()+10.
        while self.ownership.lease_current(token) and time.monotonic() < deadline:
            if child.poll() is not None:
                report = read_json(directory/'skill_result.json') or {}
                raise RuntimeError(report.get('message', 'Short skill preparation exited'))
            if (directory/'prepared.json').is_file():
                return
            if self.shutting_down.is_set() or not rclpy.ok(context=self.context):
                break
            time.sleep(.02)
        raise RuntimeError('Short skill preparation timed out or lease expired')

    def lease(self, req, response):
        token, reason = self.ownership.lease_request(req.operation, req.owner_id, req.execution_id,
                                                     req.lease_token, req.ttl_s, self.enabled)
        if self.prepare_on_lease and token is not None:
            if req.operation == req.ACQUIRE:
                try:
                    self.prepare_lease(token)
                except (OSError, RuntimeError, subprocess.TimeoutExpired) as exc:
                    self.stop_prepared()
                    self.ownership.lease_request(req.RELEASE, req.owner_id, req.execution_id,
                                                 token, 0., self.enabled)
                    token, reason = None, str(exc)
            elif req.operation == req.RELEASE:
                self.stop_prepared()
        response.granted = token is not None
        response.lease_token = token or ''
        response.ttl_s = req.ttl_s if response.granted and req.operation != req.RELEASE else 0.
        response.message = reason
        return response

    def goal(self, request):
        target = request.targets
        if (request.skill != ExecuteSkill.Goal.SHORT_PICK_PLACE or not request.request_id
                or not request.task_id or request.task_id != target.task_id or not target.frozen_target_id
                or not request.configuration_id or not request.lease_token
                or request.configuration_id != target.configuration_id):
            self.get_logger().warning('Rejected unsupported skill or invalid target identity')
            return GoalResponse.REJECT
        digest = sha256(serialize_message(request)).hexdigest()
        reason = self.ownership.reserve(request.request_id, request.task_id, request.lease_token, digest, self.enabled)
        if reason:
            self.get_logger().warning(f'Rejected skill goal: {reason}')
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def cancel(self, handle):
        if self.ownership.replay(handle.request.request_id) is not None:
            return CancelResponse.REJECT
        return CancelResponse.ACCEPT

    def stop_reason(self, handle, clock, *, check_scene=True):
        if handle.is_cancel_requested:
            return 'CANCELLED', 'Cancel requested'
        if self.shutting_down.is_set() or not rclpy.ok(context=self.context):
            return 'OUTCOME_UNKNOWN', 'Coordinator is shutting down'
        if not self.ownership.lease_valid():
            return 'CONTROL_BUSY', 'Control lease expired'
        if not check_scene:
            return None
        try:
            calibration = json.loads(clock.read_text())
            check_remote_state_age('scene_state', self.receipt or {}, .5, calibration=calibration)
        except (OSError, ValueError, RuntimeError) as exc:
            return ('STALE_SENSOR' if 'stale' in str(exc).lower() else 'CLOCK_UNCERTAIN'), str(exc)
        return None

    def verified_target(self, handle):
        goal = handle.request
        target = goal.targets
        if not self.freeze.service_is_ready():
            raise RuntimeError('FreezeTargets service is unavailable')
        request = FreezeTargets.Request(task_id=goal.task_id, pick_object_id=target.pick.object_id,
                                        place_object_id=target.place.object_id, max_observation_age_s=self.max_age)
        future = self.freeze.call_async(request)
        end = time.monotonic()+2.
        try:
            while not future.done() and time.monotonic() < end:
                reason = self.stop_reason(handle, self.calibration)
                if reason:
                    return None, reason
                time.sleep(.02)
            if not future.done():
                raise RuntimeError('FreezeTargets confirmation timed out')
            response = future.result()
        finally:
            if not future.done():
                self.freeze.remove_pending_request(future)
        if not response.success or serialize_message(response.targets) != serialize_message(target):
            raise ValueError('Goal differs from the perception server’s verified frozen targets')
        if (target.pick.object_id, target.place.object_id) != ('red_can', 'yellow_box'):
            raise ValueError('Only the verified red-can/yellow-box skill is supported')
        if any(not o.pose_valid or o.camera_id != 'table1' or o.pose.header.frame_id != 'world'
               for o in (target.pick, target.place)) or target.pick.source != target.place.source:
            raise ValueError('Invalid camera target provenance')
        if target.pick.source.clock_domain != '3090ti_capture_wall':
            raise ValueError('Frozen source clock domain is unsupported')
        pick, place = (json.loads(o.geometry_json) for o in (target.pick, target.place))
        candidate = pick['frozen_candidate']
        if candidate['id'] != target.frozen_target_id or not place['container_geometry']['ok']:
            raise ValueError('Frozen candidate ID or place fit is invalid')
        source = target.pick.source.source_wall_time
        return dict(pick=pick, place=place, candidate=candidate,
                    source_wall_time_s=source.sec+source.nanosec*1e-9, max_age_s=self.max_age), None

    def run_worker(self, handle, directory, payload):
        token, _, child = self.prepared
        clock = directory/'source_clock_calibration.json'
        reason = self.stop_reason(handle, clock)
        stop_deadline = None
        recovery_allowed = False
        try:
            if reason is None and child.poll() is None and self.ownership.lease_current(token):
                pending = directory/'request.pending'
                pending.write_text(json.dumps(payload, allow_nan=False))
                pending.replace(directory/'request.json')
            else:
                (directory/'stop').touch()
                stop_deadline = time.monotonic()+30.
            while child.poll() is None:
                shutdown = read_json(directory/'shutdown_phase.json') or {}
                if reason is None:
                    reason = self.stop_reason(handle, clock, check_scene=not recovery_allowed)
                    if reason:
                        (directory/'stop').touch()
                        stop_deadline = time.monotonic()+30.
                if not recovery_allowed and shutdown.get('phase') == 'SDK_CLOSED':
                    # The worker keeps rendering suspended until this final motion check has run.
                    cleanup = read_json(directory/'executor/skill_cleanup.json') or {}
                    if (cleanup.get('sdk_cleanup_complete') is True and
                            (cleanup.get('sdk_stream_started') is False or
                             cleanup.get('measured_hold_confirmed') is True)):
                        atomic_json(directory/'sensor_recovery_allowed.json',
                                    dict(monotonic_s=time.monotonic(), motion_error=reason))
                        recovery_allowed = True
                if reason is None:
                    self.feedback(handle, directory, shutdown)
                if stop_deadline is not None and time.monotonic() >= stop_deadline:
                    break
                time.sleep(.05)
        finally:
            if child.poll() is None:
                (directory/'stop').touch()
                remaining = 30. if stop_deadline is None else max(0., stop_deadline-time.monotonic())
                try:
                    child.wait(timeout=remaining)
                except subprocess.TimeoutExpired:
                    # A worker without verified cleanup keeps its OS lock.
                    # The durable unknown result blocks a second dispatch.
                    self.unresolved_worker = child
        report = read_json(directory/'skill_result.json') if child.poll() is not None else None
        if report and report.get('success') and not (recovery_allowed and report.get('sensor_recovered') is True):
            report.update(safe_cleanup=False, recovery_error='Worker did not verify post-restoration scene freshness')
        reason = reason or self.stop_reason(handle, clock, check_scene=False)
        return finish_worker(report, reason)

    def feedback(self, handle, directory, shutdown):
        if not rclpy.ok(context=self.context) or handle.is_cancel_requested:
            return
        root = directory/'executor'
        status = read_json(root/'pick_place/status.json') or read_json(root/'status.json') or {}
        feedback = ExecuteSkill.Feedback()
        msg = feedback.status
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.task_id, msg.execution_id = handle.request.task_id, handle.request.request_id
        msg.phase = shutdown.get('phase', status.get('phase', 'PREFLIGHT'))
        msg.active_module = 'mobile_manipulation'
        msg.motion_active = shutdown.get('motion_active', msg.phase not in ('PREFLIGHT', 'STARTING'))
        msg.holding_object = bool(status.get('loaded', False))
        handle.publish_feedback(feedback)

    def execute(self, handle):
        req = handle.request
        result = self.ownership.replay(req.request_id)
        if result is None:
            invoked = False
            try:
                reason = self.stop_reason(handle, self.calibration)
                payload = None
                if reason is None:
                    payload, reason = self.verified_target(handle)
                reason = reason or self.stop_reason(handle, self.calibration)
                if reason:
                    result = outcome(*reason)
                else:
                    if self.prepare_on_lease:
                        prepared = self.prepared
                        if (prepared is None or prepared[0] != req.lease_token or
                                prepared[2].poll() is not None or (prepared[1]/'stop').exists()):
                            raise RuntimeError('Prepared short skill is unavailable')
                        directory = prepared[1]
                        ready = read_json(directory/'prepared.json')
                        stamp = req.targets.frozen_at
                        if ready is None or stamp.sec + stamp.nanosec*1e-9 < ready['wall_time_unix']:
                            raise ValueError('FreezeTargets must follow short-skill lease preparation')
                    else:
                        directory = self.runtime/uuid4().hex
                        directory.mkdir()
                    invoked = True
                    result = self.worker(handle, directory, payload)
            except Exception as exc:
                code = 'OUTCOME_UNKNOWN' if invoked else 'INVALID_GOAL' if isinstance(exc, (ValueError, KeyError)) else 'NOT_READY'
                result = outcome(code, str(exc), holding=invoked)
            if self.prepared is not None and self.prepared[0] == req.lease_token:
                self.stop_prepared()
            if handle.is_cancel_requested and result['success']:
                result.update(success=False, error_code='CANCELLED', message='Canceled after cleanup')
            self.ownership.finish(req.request_id, result)
        if result['success']:
            handle.succeed()
        elif result['error_code'] == 'CANCELLED' and handle.is_cancel_requested:
            handle.canceled()
        else:
            handle.abort()
        return ExecuteSkill.Result(**result)


def main():
    rclpy.init()
    node = SkillCoordinator()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.shutting_down.set()
        executor.shutdown()
        node.stop_prepared()
        node.action.destroy()
        node.ownership.db.close()
        node.destroy_node()
        rclpy.try_shutdown()
