"""Task Action: language -> observed semantic objects -> one leased Plan Action."""
from hashlib import sha256
import json,time
from pathlib import Path
from uuid import uuid4
from threading import Event
from urllib.parse import urlparse,unquote
import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer,ActionClient,GoalResponse,CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor,ExternalShutdownException
from rclpy.qos import QoSProfile,ReliabilityPolicy,DurabilityPolicy
from rclpy.serialization import serialize_message
from rby1_interfaces.action import ExecuteTask,ExecutePlan
from rby1_interfaces.msg import TaskStatus
from rby1_interfaces.srv import ParseInstruction,QuerySemantic,CaptureScene,ControlLease
from rby1_mobile_manipulation.task_plan_contract import configuration_id
from .planning import CATALOG,split_instructions,object_ids,resolve_step,make_plan
from .wire import plan_message
from .journal import Journal

class Cancelled(RuntimeError):pass

class Orchestrator(Node):
    def __init__(self,*,parameter_overrides=None):
        super().__init__('rby1_task_orchestrator',parameter_overrides=parameter_overrides)
        self.enabled=self.declare_parameter('enable_motion',False).value
        self.runtime=Path(self.declare_parameter('runtime_dir','').value)
        root=Path(self.declare_parameter('project_root','').value)
        if not self.runtime.is_absolute() or not root.is_absolute():raise ValueError('Absolute runtime and backend paths required')
        self.runtime.mkdir(parents=True,exist_ok=True);self.configuration=configuration_id(root/'ros2_ws/src/rby1_mobile_manipulation/config')
        self.journal=Journal(self.runtime/'task_requests.sqlite3');self.group=ReentrantCallbackGroup();self.shutting_down=Event()
        self.parser=self.create_client(ParseInstruction,'/rby1/language/parse',callback_group=self.group)
        self.memory=self.create_client(QuerySemantic,'/rby1/semantic/query',callback_group=self.group)
        self.capture=self.create_client(CaptureScene,'/rby1/perception/capture_scene',callback_group=self.group)
        self.lease=self.create_client(ControlLease,'/rby1/control/lease',callback_group=self.group)
        self.skills=ActionClient(self,ExecutePlan,'/rby1/skills/execute_plan',callback_group=self.group)
        self.status=self.create_publisher(TaskStatus,'/rby1/tasks/status',QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.action=ActionServer(self,ExecuteTask,'/rby1/tasks/execute',goal_callback=self.goal,
          cancel_callback=lambda h:CancelResponse.ACCEPT,execute_callback=self.execute,callback_group=self.group)
    def goal(self,req):
        try:split_instructions(req.instruction)
        except ValueError:return GoalResponse.REJECT
        if not req.request_id:return GoalResponse.REJECT
        digest=sha256(req.instruction.encode()).hexdigest()
        return GoalResponse.REJECT if self.journal.reserve(req.request_id,digest,self.enabled) else GoalResponse.ACCEPT
    def phase(self,handle,execution,phase,module,detail=''):
        msg=TaskStatus(task_id=handle.request.request_id,execution_id=execution,phase=phase,active_module=module,detail=detail)
        msg.header.stamp=self.get_clock().now().to_msg();self.status.publish(msg)
        handle.publish_feedback(ExecuteTask.Feedback(status=msg))
    def terminal(self,handle,result,holding=None):
        code=result['error_code'];unknown=code=='OUTCOME_UNKNOWN'
        ref=urlparse(result['artifact_uri']);record=Path(unquote(ref.path))/'terminal_status.json'
        if holding is None and record.is_file():holding=json.loads(record.read_text())['holding_object']
        phase='SUCCEEDED' if result['success'] else ('CANCELLED' if code=='CANCELLED' else 'OUTCOME_UNKNOWN' if unknown else 'FAILED')
        msg=TaskStatus(task_id=handle.request.request_id,execution_id=result['execution_id'],phase=phase,
            active_module='task_orchestrator',progress=1. if result['success'] else 0.,error_code=code,
            detail=result['message'],holding_object=unknown if holding is None else holding,motion_active=unknown)
        msg.header.stamp=self.get_clock().now().to_msg();self.status.publish(msg)
        handle.publish_feedback(ExecuteTask.Feedback(status=msg))
        record.write_text(json.dumps(dict(phase=phase,holding_object=msg.holding_object,motion_active=msg.motion_active),indent=2))
    def wait(self,future,handle,timeout):
        deadline=time.monotonic()+timeout
        while not future.done() and time.monotonic()<deadline:
            if handle.is_cancel_requested or self.shutting_down.is_set():raise Cancelled('Task cancelled before motion dispatch')
            time.sleep(.02)
        if not future.done():raise RuntimeError('Module response timeout')
        return future.result()
    def service(self,client,req,handle,timeout=5.):
        if not client.wait_for_service(timeout_sec=3.):raise RuntimeError(client.srv_name+' unavailable')
        future=client.call_async(req)
        try:return self.wait(future,handle,timeout)
        finally:
            if not future.done():client.remove_pending_request(future)
    def execute(self,handle):
        key=handle.request.request_id;replay=self.journal.replay(key)
        if replay is not None:
            self.terminal(handle,replay)
            (handle.succeed if replay['success'] else handle.abort)();return ExecuteTask.Result(**replay)
        execution=uuid4().hex;directory=self.runtime/execution;directory.mkdir();token='';child=None;child_result=None;lease_lost=False;dispatch_started=False
        result=dict(success=False,execution_id=execution,error_code='NOT_READY',message='',artifact_uri=directory.as_uri())
        try:
            parsed=[]
            for index,text in enumerate(split_instructions(handle.request.instruction)):
                self.phase(handle,execution,'PARSING','language',text)
                pair=self.service(self.parser,ParseInstruction.Request(task_id=key+':'+str(index),instruction=text),handle,65.)
                if not pair.success:raise ValueError(pair.error_code+': '+pair.message)
                parsed.append((text,pair.pick_query,pair.place_query))
            (directory/'parsed.json').write_text(json.dumps(parsed,ensure_ascii=False,indent=2))
            ids=set(x for _,p,d in parsed for q in (p,d) for x in object_ids(q))
            self.phase(handle,execution,'RESOLVING','semantic_memory')
            query=self.service(self.memory,QuerySemantic.Request(object_ids=sorted(ids),frame_id='world'),handle)
            # Semantic memory is last observed context. The command owner
            # always obtains fresh frozen geometry before any SDK command.
            cameras={CATALOG[x][1] for x in ids} if not query.success else set()
            groups=[sorted(cameras&{'table1','table2'})]+[[c] for c in ('cart','sink') if c in cameras]
            for cameras_group in groups:
                if not cameras_group:continue
                self.phase(handle,execution,'OBSERVING','perception',','.join(cameras_group))
                capture=self.service(self.capture,CaptureScene.Request(request_id=uuid4().hex,camera_ids=cameras_group,
                  pick_label='blue can' if 'blue_can' in ids and 'red_can' not in ids else 'red can',place_label='yellow box',
                  min_frames=10 if cameras_group[0].startswith('table') else 6,max_observation_age_s=7.),handle,130.)
                if not capture.success:raise RuntimeError(capture.error_code+': '+capture.message)
            if cameras:query=self.service(self.memory,QuerySemantic.Request(object_ids=sorted(ids),frame_id='world'),handle)
            if not query.success:raise ValueError(query.error_code+': '+query.message)
            (directory/'semantic_query.cdr').write_bytes(serialize_message(query))
            observed={o.object_id:dict(pose_valid=o.pose_valid,frame_id=o.pose.header.frame_id,camera_id=o.camera_id,
              source_session_id=o.source.session_id) for o in query.objects}
            (directory/'semantic_sources.json').write_text(json.dumps(observed,indent=2))
            steps=[resolve_step(i,text,p,d,observed) for i,(text,p,d) in enumerate(parsed)]
            plan=make_plan(steps,self.configuration);(directory/'plan.json').write_text(json.dumps(plan,ensure_ascii=False,indent=2))
            self.phase(handle,execution,'ACQUIRING_CONTROL','mobile_manipulation')
            granted=self.service(self.lease,ControlLease.Request(operation=1,owner_id=key,execution_id=execution,ttl_s=30.),handle)
            if not granted.granted:raise RuntimeError(granted.message)
            token=granted.lease_token
            if not self.skills.wait_for_server(timeout_sec=3.):raise RuntimeError('Plan skill server unavailable')
            dispatch_started=True
            pending=self.skills.send_goal_async(ExecutePlan.Goal(request_id=execution,task_id=key,lease_token=token,plan=plan_message(plan)),
              feedback_callback=lambda feedback:self.on_feedback(handle,feedback.feedback.status))
            # If cancellation races acceptance, acquire the handle and cancel
            # it; never abandon a potentially active command owner.
            deadline=time.monotonic()+8.
            while not pending.done() and time.monotonic()<deadline:time.sleep(.01)
            if not pending.done():raise RuntimeError('Plan acceptance outcome is unknown')
            child=pending.result()
            if not child.accepted:raise RuntimeError('Plan goal rejected')
            future=child.get_result_async();renew_at=time.monotonic()+5.;cancel_sent=False
            while not future.done():
                if (handle.is_cancel_requested or self.shutting_down.is_set() or lease_lost) and not cancel_sent:
                    child.cancel_goal_async();cancel_sent=True
                if time.monotonic()>=renew_at:
                    renewal=self.lease.call_async(ControlLease.Request(operation=2,owner_id=key,execution_id=execution,lease_token=token,ttl_s=30.))
                    end=time.monotonic()+3.
                    while not renewal.done() and time.monotonic()<end:time.sleep(.01)
                    lease_lost=not renewal.done() or not renewal.result().granted;renew_at=time.monotonic()+5.
                time.sleep(.03)
            child_result=future.result().result
            result.update(success=child_result.success,error_code=child_result.error_code,message=child_result.message)
            (directory/'plan_skill_result.json').write_text(json.dumps(dict(success=child_result.success,error_code=child_result.error_code,
              message=child_result.message,artifact_uri=child_result.artifact_uri),indent=2))
        except Cancelled as exc:result.update(error_code='CANCELLED',message=str(exc))
        except ValueError as exc:result.update(error_code='INVALID_GOAL',message=str(exc))
        except Exception as exc:result.update(error_code='OUTCOME_UNKNOWN' if child is not None and child.accepted else 'NOT_READY',message=str(exc))
        finally:
            if token and (not dispatch_started or child is not None and (not child.accepted or child_result is not None)):
                released=self.lease.call_async(ControlLease.Request(operation=3,owner_id=key,execution_id=execution,lease_token=token))
                end=time.monotonic()+3.
                while not released.done() and time.monotonic()<end:time.sleep(.01)
                if not released.done() or not released.result().granted:
                    result.update(success=False,error_code='OUTCOME_UNKNOWN',message='Control lease release was not verified')
            self.journal.finish(key,result);(directory/'result.json').write_text(json.dumps(result,indent=2))
        self.terminal(handle,result,child_result.holding_object if child_result is not None else None)
        if result['success']:handle.succeed()
        elif result['error_code']=='CANCELLED' and handle.is_cancel_requested:handle.canceled()
        else:handle.abort()
        return ExecuteTask.Result(**result)
    def on_feedback(self,handle,status):
        self.status.publish(status);handle.publish_feedback(ExecuteTask.Feedback(status=status))

def main():
    rclpy.init();node=Orchestrator();executor=MultiThreadedExecutor(num_threads=6);executor.add_node(node)
    try:executor.spin()
    except (KeyboardInterrupt,ExternalShutdownException):pass
    finally:node.shutting_down.set();executor.shutdown();node.action.destroy();node.journal.db.close();node.destroy_node();rclpy.try_shutdown()
