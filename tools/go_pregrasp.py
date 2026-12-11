"""Send one frozen simulator pre-grasp pose to manual Stage 2; bounded wait."""
import argparse,json,subprocess,time
import numpy as np
from tools.context import SIMULATOR_CONTAINER,RUNTIME_DIR
from rby1_mobile_manipulation.core.pose_policy import rotation_quaternion

def main():
    parser=argparse.ArgumentParser();parser.add_argument("--timeout",type=float,default=30.);args=parser.parse_args()
    import rclpy
    from geometry_msgs.msg import PoseStamped
    data=json.loads(subprocess.check_output(['docker','exec',SIMULATOR_CONTAINER,'cat','/tmp/rby1_pregrasp_state.json'],text=True))
    if time.time()-data['wall_time_unix']>2:raise RuntimeError('Stale pre-grasp')
    target=np.array(data['pregrasp_pose_world']);report={'passed':False,'target_snapshot':data,'samples':[],'scope':'One frozen full TCP pre-grasp pose, fixed base, no contact or closing'}
    rclpy.init();node=rclpy.create_node('frozen_pregrasp_goal');pub=node.create_publisher(PoseStamped,'/rby1_controller/goal_pose',1)
    try:
        deadline=time.monotonic()+8
        while pub.get_subscription_count()==0:
            if time.monotonic()>deadline:raise RuntimeError('Controller subscriber unavailable')
            rclpy.spin_once(node,timeout_sec=.1)
        msg=PoseStamped();msg.header.frame_id='world';msg.pose.position.x,msg.pose.position.y,msg.pose.position.z=map(float,target[:3,3]);msg.pose.orientation.x,msg.pose.orientation.y,msg.pose.orientation.z,msg.pose.orientation.w=rotation_quaternion(target[:3,:3]);pub.publish(msg)
        deadline=time.monotonic()+args.timeout;stable=0
        while time.monotonic()<deadline:
            time.sleep(.1);s=json.loads((RUNTIME_DIR/'live_blend_status.json').read_text())
            if time.time()-s['wall_time_unix']>2:raise RuntimeError('Controller stale')
            if s['phase'] in ('STOPPED','STOP_FAILED','ERROR'):raise RuntimeError(s['phase'])
            if s.get('goal_world_m') is None or np.linalg.norm(np.array(s['goal_world_m'])-target[:3,3])>1e-6:continue
            report['samples'].append(s)
            if s.get('control_stage')!=2 or not s.get('fixed_base'):raise RuntimeError('Expected fixed-base Stage 2')
            good=s['phase']=='REACHED_WAITING' and s['position_error_m']<.005 and s['orientation_error_deg']<1.
            stable=stable+1 if good else 0
            if stable>=5:
                report.update(passed=True,final_position_error_m=s['position_error_m'],final_orientation_error_deg=s['orientation_error_deg']);break
        else:raise RuntimeError(f'{args.timeout:g} second pre-grasp deadline exceeded')
    except Exception as exc:
        report['error']=str(exc);(RUNTIME_DIR/'stop_live_blend').touch()
    finally:
        (RUNTIME_DIR/'fixed_pregrasp_result.json').write_text(json.dumps(report,indent=2)+'\n');node.destroy_node();rclpy.shutdown()
    print(json.dumps({k:v for k,v in report.items() if k!='samples'},indent=2),flush=True)
    if not report['passed']:raise SystemExit(1)

if __name__=='__main__':main()
