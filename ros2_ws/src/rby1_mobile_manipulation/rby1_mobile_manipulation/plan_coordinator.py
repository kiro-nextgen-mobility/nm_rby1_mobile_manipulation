"""Single leased ROS command owner for a checked continuous task plan."""
from hashlib import sha256
import json,math,os,subprocess,time
from pathlib import Path
from threading import Event
from uuid import uuid4
import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer,GoalResponse,CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor,ExternalShutdownException
from rclpy.qos import QoSProfile,ReliabilityPolicy,DurabilityPolicy
from rclpy.serialization import serialize_message
from std_msgs.msg import String
from rby1_interfaces.action import ExecutePlan
from rby1_interfaces.msg import ControlStatus
from rby1_interfaces.srv import ControlLease
from .task_plan_policy import validate_plan
from .task_plan_wire import plan_dict
from .skill_coordinator import outcome,finish_worker,read_json
from .skill_ownership import SkillOwnership
from .task_plan_contract import configuration_id,optional_metric
from .adapters.sim_json import check_remote_state_age
from .runtime import atomic_json

class PlanCoordinator(Node):
    def __init__(self,worker=None,*,parameter_overrides=None,launcher=None):
        super().__init__('rby1_plan_coordinator',parameter_overrides=parameter_overrides)
        self.enabled=self.declare_parameter('enable_motion',False).value
        self.runtime=Path(self.declare_parameter('runtime_dir','').value)
        self.root=Path(self.declare_parameter('project_root','').value)
        self.sdk_python=Path(self.declare_parameter('sdk_python','').value)
        self.calibration=Path(self.declare_parameter('source_clock_calibration','').value)
        if not all(p.is_absolute() for p in (self.runtime,self.root,self.sdk_python,self.calibration)):
            raise ValueError('Absolute runtime, backend, SDK and clock paths are required')
        self.configuration=configuration_id(self.root/'ros2_ws/src/rby1_mobile_manipulation/config')
        self.runtime.mkdir(parents=True,exist_ok=True);self.ownership=SkillOwnership(self.runtime/'skill_requests.sqlite3')
        self.worker=worker or self.run_worker;self.receipt=None;self.shutting_down=Event();self.child=None;self.age_upper=math.nan
        self.launcher=launcher or subprocess.Popen
        self.group=ReentrantCallbackGroup()
        self.create_service(ControlLease,'/rby1/control/lease',self.lease,callback_group=self.group)
        self.create_subscription(String,'/rby1/sim/scene_state',self.scene,QoSProfile(depth=1,
          reliability=ReliabilityPolicy.BEST_EFFORT,durability=DurabilityPolicy.VOLATILE))
        self.control=self.create_publisher(ControlStatus,'/rby1/control/status',1)
        self.action=ActionServer(self,ExecutePlan,'/rby1/skills/execute_plan',goal_callback=self.goal,
          execute_callback=self.execute,cancel_callback=lambda h:CancelResponse.ACCEPT,callback_group=self.group)
    def scene(self,msg):
        try:
            d=json.loads(msg.data);source=float(d['wall_time_unix']);sim=float(d['simulation_time_s']);old=self.receipt
            if math.isfinite(source) and math.isfinite(sim) and (old is None or source>old['source_wall_time_unix'] and sim>old['simulation_time_s']):
                self.receipt=dict(source_wall_time_unix=source,received_monotonic_s=time.monotonic(),simulation_time_s=sim)
        except (ValueError,KeyError,TypeError):pass
    def lease(self,req,res):
        token,reason=self.ownership.lease_request(req.operation,req.owner_id,req.execution_id,req.lease_token,req.ttl_s,self.enabled)
        res.granted=token is not None;res.lease_token=token or '';res.ttl_s=req.ttl_s if res.granted and req.operation!=3 else 0.;res.message=reason
        return res
    def goal(self,req):
        try:
            if not req.request_id or not req.task_id or not req.lease_token:raise ValueError('Missing plan identity')
            validate_plan(plan_dict(req.plan),self.configuration)
        except (ValueError,KeyError,TypeError):return GoalResponse.REJECT
        reason=self.ownership.reserve(req.request_id,req.task_id,req.lease_token,sha256(serialize_message(req)).hexdigest(),self.enabled)
        return GoalResponse.REJECT if reason else GoalResponse.ACCEPT
    def stop_reason(self,handle,clock,check_scene=True):
        if handle.is_cancel_requested:return 'CANCELLED','Cancel requested'
        if self.shutting_down.is_set():return 'OUTCOME_UNKNOWN','Coordinator shutdown requested'
        if not self.ownership.lease_valid():return 'CONTROL_BUSY','Control lease expired'
        if check_scene:
            try:self.age_upper=check_remote_state_age('scene_state',self.receipt or {},.5,calibration=json.loads(clock.read_text()))['source_age_upper_s']
            except Exception as exc:return 'STALE_SENSOR' if 'stale' in str(exc).lower() else 'CLOCK_UNCERTAIN',str(exc)
        return None
    def feedback(self,handle,directory,shutdown):
        paths=[directory/'episode/executor/pick_place/cart_sink/sink/status.json',
          directory/'episode/executor/pick_place/status.json',directory/'episode/executor/status.json']
        status=next((read_json(p) for p in paths if p.is_file()),{}) or {}
        feedback=ExecutePlan.Feedback();msg=feedback.status;req=handle.request
        msg.task_id=req.task_id;msg.execution_id=req.request_id;msg.header.stamp=self.get_clock().now().to_msg()
        task_phase=read_json(directory/'task_phase.json') or {}
        msg.phase=shutdown.get('phase',status.get('phase','PREFLIGHT'));msg.active_module='navigation' if 'TRANSIT' in msg.phase else 'mobile_manipulation'
        if not shutdown and task_phase.get('active'):
            msg.phase=task_phase['phase'];msg.active_module=task_phase['module']
        msg.holding_object=bool(status.get('loaded',False));msg.motion_active=shutdown.get('motion_active',bool(status))
        if not handle.is_cancel_requested:handle.publish_feedback(feedback)
        self.control.publish(ControlStatus(header=msg.header,execution_id=req.request_id,owner_id=req.task_id,
          lease_token=req.lease_token,mode=msg.phase,stopped=not msg.motion_active,
          source_age_upper_bound_s=self.age_upper,last_send_gap_s=optional_metric(status.get('sender_recent_gap_s'))))
    def run_worker(self,handle,directory):
        atomic_json(directory/'plan.json',plan_dict(handle.request.plan))
        env=os.environ.copy()
        for key in ('RBY1_GATEWAY_SOCKET','RBY1_CONFIG_DIR','RBY1_SOURCE_CLOCK_CALIBRATION'):env.pop(key,None)
        env['PYTHONPATH']=os.pathsep.join([str(self.root),str(self.root/'ros2_ws/src/rby1_mobile_manipulation'),str(self.root/'ros2_ws/src/rby1_task_orchestrator')])
        env['RBY1_PLAN_COORDINATION_DIR']=str(directory)
        with (directory/'runner.log').open('w') as log:
            child=self.launcher([str(self.sdk_python),'-u','-m','tools.plan_skill_runner',str(directory)],cwd=self.root,
              env=env,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
        self.child=(child,directory);reason=None;recovery=False;stop_deadline=None
        clock=directory/'episode/source_clock_calibration.json'
        try:
            while child.poll() is None:
                shutdown=read_json(directory/'shutdown_phase.json') or {}
                if reason is None:reason=self.stop_reason(handle,clock if clock.exists() else self.calibration,not recovery)
                if reason and stop_deadline is None:
                    (directory/'stop').touch();stop_deadline=time.monotonic()+30.
                if not recovery and shutdown.get('phase')=='SDK_CLOSED':
                    cleanup=read_json(directory/'episode/executor/skill_cleanup.json') or {}
                    if cleanup.get('sdk_cleanup_complete') and (not cleanup.get('sdk_stream_started') or cleanup.get('measured_hold_confirmed')):
                        atomic_json(directory/'sensor_recovery_allowed.json',dict(monotonic_s=time.monotonic(),motion_error=reason));recovery=True
                try:self.feedback(handle,directory,shutdown)
                except (TypeError,ValueError,OSError) as exc:
                    atomic_json(directory/'feedback_error.json',dict(error=str(exc),control_watchdog_remains_active=True))
                if stop_deadline is not None and time.monotonic()>=stop_deadline:break
                time.sleep(.04)
        finally:
            if child.poll() is None:
                (directory/'stop').touch()
                try:child.wait(timeout=max(0.,(stop_deadline or time.monotonic()+30.)-time.monotonic()))
                except subprocess.TimeoutExpired:self.unresolved_worker=child
        report=read_json(directory/'skill_result.json') if child.poll() is not None else None
        if report and report.get('success') and not recovery:report.update(safe_cleanup=False,recovery_error='Missing SDK shutdown boundary')
        reason=reason or self.stop_reason(handle,clock if clock.exists() else self.calibration,False)
        result=finish_worker(report,reason)
        if result['success']:result['message']='Continuous task plan verified'
        result['artifact_uri']=directory.as_uri();return result
    def execute(self,handle):
        req=handle.request;result=self.ownership.replay(req.request_id)
        if result is None:
            directory=self.runtime/uuid4().hex;directory.mkdir()
            try:
                reason=self.stop_reason(handle,self.calibration)
                result=dict(outcome(*reason),artifact_uri=directory.as_uri()) if reason else self.worker(handle,directory)
            except Exception as exc:result=dict(outcome('OUTCOME_UNKNOWN',str(exc),holding=True),artifact_uri=directory.as_uri())
            if handle.is_cancel_requested and result['success']:result.update(success=False,error_code='CANCELLED',message='Cancelled after cleanup')
            self.ownership.finish(req.request_id,result);atomic_json(directory/'action_result.json',result)
        if result['success']:handle.succeed()
        elif result['error_code']=='CANCELLED' and handle.is_cancel_requested:handle.canceled()
        else:handle.abort()
        return ExecutePlan.Result(**result)

def main():
    rclpy.init();node=PlanCoordinator();executor=MultiThreadedExecutor(num_threads=6);executor.add_node(node)
    try:executor.spin()
    except (KeyboardInterrupt,ExternalShutdownException):pass
    finally:
        node.shutting_down.set()
        if node.child is not None:(node.child[1]/'stop').touch()
        executor.shutdown();node.action.destroy();node.ownership.db.close();node.destroy_node();rclpy.try_shutdown()
