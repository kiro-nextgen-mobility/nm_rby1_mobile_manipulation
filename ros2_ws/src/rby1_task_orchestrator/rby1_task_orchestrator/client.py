"""Send an actual language task and preserve Action feedback and outcome."""
import argparse,json,time
from pathlib import Path
from uuid import uuid4
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rby1_interfaces.action import ExecuteTask
from rosidl_runtime_py.convert import message_to_ordereddict

def main():
    p=argparse.ArgumentParser();p.add_argument('instruction');p.add_argument('--output',type=Path,required=True)
    p.add_argument('--request-id',default=None);p.add_argument('--cancel-after',type=float)
    a=p.parse_args();a.output.mkdir(parents=True,exist_ok=False);rclpy.init();node=Node('rby1_task_client')
    client=ActionClient(node,ExecuteTask,'/rby1/tasks/execute')
    try:
        if not client.wait_for_server(timeout_sec=10.):raise RuntimeError('Task server unavailable')
        req=ExecuteTask.Goal(request_id=a.request_id or uuid4().hex,instruction=a.instruction)
        (a.output/'request.json').write_text(json.dumps(message_to_ordereddict(req),ensure_ascii=False,indent=2))
        last_log=[None,0.]
        def feedback(value):
            row=dict(wall_time_unix=time.time(),status=message_to_ordereddict(value.feedback.status))
            with (a.output/'feedback.jsonl').open('a') as log:log.write(json.dumps(row,ensure_ascii=False)+'\n')
            identity=(row['status']['active_module'],row['status']['phase'])
            if identity!=last_log[0] or time.monotonic()-last_log[1]>5.:
                print(*identity,row['status']['detail'],flush=True);last_log[:]=[identity,time.monotonic()]
        pending=client.send_goal_async(req,feedback_callback=feedback);rclpy.spin_until_future_complete(node,pending)
        handle=pending.result()
        if not handle.accepted:
            (a.output/'result.json').write_text(json.dumps(dict(accepted=False)))
            raise RuntimeError('Task rejected')
        future=handle.get_result_async();start=time.monotonic();cancelled=False
        while not future.done():
            rclpy.spin_once(node,timeout_sec=.1)
            if a.cancel_after is not None and not cancelled and time.monotonic()-start>=a.cancel_after:
                handle.cancel_goal_async();cancelled=True
        reply=future.result();result=dict(accepted=True,status=reply.status,result=message_to_ordereddict(reply.result))
        (a.output/'result.json').write_text(json.dumps(result,ensure_ascii=False,indent=2));print(json.dumps(result,ensure_ascii=False))
        if not reply.result.success and not cancelled:raise SystemExit(1)
    except KeyboardInterrupt:
        if 'handle' in locals() and handle.accepted:
            handle.cancel_goal_async()
            while 'future' in locals() and not future.done():rclpy.spin_once(node,timeout_sec=.1)
        raise
    finally:node.destroy_node();rclpy.try_shutdown()
if __name__=='__main__':main()
