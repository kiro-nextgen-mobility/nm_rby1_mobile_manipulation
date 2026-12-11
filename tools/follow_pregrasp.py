"""Continuously follow small simulation pre-grasp translations with fixed orientation."""
import argparse,json,subprocess,time
import numpy as np
from tools.context import SIMULATOR_CONTAINER,RUNTIME_DIR
from rby1_mobile_manipulation.core.pose_policy import rotation_quaternion
from rby1_mobile_manipulation.core.geometry import rotation_log

def read_target():
    data=json.loads(subprocess.check_output(['docker','exec',SIMULATOR_CONTAINER,'cat','/tmp/rby1_pregrasp_state.json'],text=True,timeout=2))
    if time.time()-data['wall_time_unix']>2:raise RuntimeError('Pre-grasp telemetry stale')
    if data['frame_id']!='world' or data['tool_frame']!='right_grasp_tcp':raise RuntimeError('Pre-grasp frame mismatch')
    target=np.asarray(data['pregrasp_pose_world'],dtype=float)
    if target.shape!=(4,4) or not np.all(np.isfinite(target)):raise ValueError('Invalid pre-grasp pose')
    return target

def main():
    parser=argparse.ArgumentParser();parser.add_argument("--track-orientation",action="store_true");args=parser.parse_args()
    import rclpy
    from geometry_msgs.msg import PoseStamped
    rclpy.init();node=rclpy.create_node('continuous_pregrasp');pub=node.create_publisher(PoseStamped,'/rby1_controller/goal_pose',1)
    stop=RUNTIME_DIR/'stop_pregrasp_follow';stop.unlink(missing_ok=True)
    reference=read_target();last=reference[:3,3].copy();goal=last.copy();q=rotation_quaternion(reference[:3,:3]);changed=time.monotonic();arrived=True;last_publish=0.;counter=0;started=time.time();goal_rotation=reference[:3,:3].copy();last_rotation=goal_rotation.copy()
    def write(data):
        path=RUNTIME_DIR/'pregrasp_follow_status.json';temporary=path.with_suffix('.tmp');temporary.write_text(json.dumps(data,indent=2));temporary.replace(path)
    try:
        deadline=time.monotonic()+5
        while pub.get_subscription_count()==0:
            if time.monotonic()>deadline:raise RuntimeError('Pose subscriber unavailable')
            rclpy.spin_once(node,timeout_sec=.1)
        while not stop.exists():
            status=json.loads((RUNTIME_DIR/'live_blend_status.json').read_text())
            if time.time()-status['wall_time_unix']>2:raise RuntimeError('Controller stale')
            if status['phase'] in ('STOPPED','STOP_FAILED','ERROR'):raise RuntimeError('Controller stopped')
            if status.get('control_stage')!=2 or not status.get('fixed_base') or status.get('torso_z_enabled') or status.get('torso_yaw_enabled'):raise RuntimeError('Fixed-base, fixed-torso manual Stage 2 required')
            pose=read_target();candidate=pose[:3,3];within=np.linalg.norm(candidate-reference[:3,3])<=.08 and .86<=candidate[2]<=1.25
            angular_within=np.linalg.norm(rotation_log(pose[:3,:3]@reference[:3,:3].T))<=np.deg2rad(20)
            within=within and (angular_within or not args.track_orientation)
            if within:
                goal=candidate.copy()
                if args.track_orientation:goal_rotation=pose[:3,:3].copy();q=rotation_quaternion(goal_rotation)
            now=time.monotonic();delta=np.linalg.norm(goal-last);angular_change=np.linalg.norm(rotation_log(goal_rotation@last_rotation.T))
            if delta>.0005 or angular_change>np.deg2rad(.1):
                if arrived:changed=now
                last=goal.copy();last_rotation=goal_rotation.copy();arrived=False
            current=np.asarray(status['ee_world_m']);error=float(np.linalg.norm(current-goal))
            orientation_error=float(np.rad2deg(np.linalg.norm(rotation_log(goal_rotation@np.asarray(status['ee_rotation_world']).T))))
            if error<.005 and orientation_error<1.:arrived=True;changed=now
            if not arrived and now-changed>15:raise RuntimeError('15 second tracking deadline exceeded')
            if delta>.0005 or angular_change>np.deg2rad(.1) or now-last_publish>.5:
                msg=PoseStamped();msg.header.frame_id='world';msg.header.stamp=node.get_clock().now().to_msg();msg.pose.position.x,msg.pose.position.y,msg.pose.position.z=map(float,goal);msg.pose.orientation.x,msg.pose.orientation.y,msg.pose.orientation.z,msg.pose.orientation.w=q;pub.publish(msg);last_publish=now;counter+=1
            write({'enabled':True,'wall_time_unix':time.time(),'started_wall_time_unix':started,'target_world_m':goal.tolist(),'position_error_m':error,'orientation_error_deg':orientation_error,'target_rotation_world':goal_rotation.tolist(),'within_demo_bounds':bool(within),'translation_radius_m':.08,'orientation_fixed':not args.track_orientation,'rotation_limit_deg':20,'reference_pose_world':reference.tolist(),'published_goal_count':counter,'arrived':bool(arrived)})
            rclpy.spin_once(node,timeout_sec=.1)
    except Exception as exc:
        write({'enabled':False,'wall_time_unix':time.time(),'error':str(exc)});raise
    finally:
        (RUNTIME_DIR/'stop_live_blend').touch()
        path=RUNTIME_DIR/'pregrasp_follow_status.json'
        final=json.loads(path.read_text()) if path.exists() else {}
        final.update(enabled=False,wall_time_unix=time.time());write(final)
        node.destroy_node();rclpy.shutdown()

if __name__=='__main__':main()
