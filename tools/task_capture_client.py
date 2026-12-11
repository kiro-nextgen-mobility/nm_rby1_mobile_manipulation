"""Separate ROS client; never imports SDK or a command controller."""
import argparse,json,time,math
from pathlib import Path
import rclpy
from rclpy.node import Node
from rby1_interfaces.srv import CaptureScene,FreezeTargets
from rosidl_runtime_py.convert import message_to_ordereddict

def call(node,cls,name,request,timeout):
    client=node.create_client(cls,name)
    try:
        if not client.wait_for_service(timeout_sec=5.):raise RuntimeError(name+' unavailable')
        future=client.call_async(request);rclpy.spin_until_future_complete(node,future,timeout_sec=timeout)
        if not future.done():raise RuntimeError(name+' timed out')
        result=future.result()
        if not result.success:raise RuntimeError(result.error_code+': '+result.message)
        return result
    finally:node.destroy_client(client)

def main():
    p=argparse.ArgumentParser();p.add_argument('request',type=Path);p.add_argument('output',type=Path);a=p.parse_args()
    request=json.loads(a.request.read_text());pair=request.pop('freeze_pair',None)
    rclpy.init();node=Node('rby1_task_capture_client')
    try:
        response=call(node,CaptureScene,'/rby1/perception/capture_scene',CaptureScene.Request(**request),125.)
        result=message_to_ordereddict(response)
        if pair:
            frozen=call(node,FreezeTargets,'/rby1/perception/freeze_targets',FreezeTargets.Request(
              task_id=request['request_id'],pick_object_id=pair[0],place_object_id=pair[1],
              max_observation_age_s=request['max_observation_age_s']),3.)
            result['frozen_targets']=message_to_ordereddict(frozen.targets)
            result['frozen_candidate']=json.loads(frozen.targets.pick.geometry_json)['frozen_candidate']
        def json_value(v):
            if isinstance(v,dict):return {k:json_value(x) for k,x in v.items()}
            if isinstance(v,(list,tuple)):return [json_value(x) for x in v]
            if isinstance(v,float) and not math.isfinite(v):return None
            return v
        a.output.write_text(json.dumps(json_value(result),allow_nan=False)+'\n')
    finally:node.destroy_node();rclpy.try_shutdown()
if __name__=='__main__':main()
