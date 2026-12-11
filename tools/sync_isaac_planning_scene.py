"""Publish measured Isaac box geometry to MoveIt; no SDK motion commands."""
import argparse,json,subprocess,time
import numpy as np
from tools.context import RUNTIME_DIR,SIMULATOR_CONTAINER
from tools.scene import snapshot
from rby1_mobile_manipulation.core.pose_policy import rotation_quaternion

def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--once',action='store_true');args=parser.parse_args()
    import rclpy
    from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy
    from moveit_msgs.msg import PlanningScene,CollisionObject
    from shape_msgs.msg import SolidPrimitive
    from geometry_msgs.msg import Pose
    rclpy.init();node=rclpy.create_node('isaac_planning_scene_bridge');pub=node.create_publisher(PlanningScene,'/planning_scene',QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE));stop=RUNTIME_DIR/'stop_scene_sync';stop.unlink(missing_ok=True);known_ids=set()
    try:
        while not stop.exists():
            state=json.loads(subprocess.check_output(['docker','exec',SIMULATOR_CONTAINER,'cat','/tmp/rby1_planning_scene_state.json'],text=True,timeout=2));robot=snapshot()
            if time.time()-state['wall_time_unix']>2 or time.time()-robot['wall_time_unix']>2:raise RuntimeError('Scene geometry or base pose stale')
            B=np.asarray(robot['world_transforms']['base']);message=PlanningScene();message.is_diff=True;message.robot_state.is_diff=True;message.robot_state.joint_state.name=robot['joint_names'];message.robot_state.joint_state.position=robot['joint_positions_rad'];items=[]
            for obj in state['obstacles']:
                if not obj['collision_enabled']:raise RuntimeError('Expected enabled Isaac collision geometry')
                T=np.linalg.inv(B)@np.array(obj['world_pose']);q=rotation_quaternion(T[:3,:3]);item={'id':obj['id'],'prim_path':obj['prim_path'],'frame_id':'base','pose_base':T.tolist(),'world_pose':obj['world_pose'],'size_m':obj['size_m'],'collision_enabled':True};items.append(item)
                collision=CollisionObject();collision.header.frame_id='base';collision.id=obj['id'];collision.operation=CollisionObject.ADD;primitive=SolidPrimitive();primitive.type=SolidPrimitive.BOX;primitive.dimensions=list(map(float,obj['size_m']));pose=Pose();pose.position.x,pose.position.y,pose.position.z=map(float,T[:3,3]);pose.orientation.x,pose.orientation.y,pose.orientation.z,pose.orientation.w=q;collision.primitives=[primitive];collision.primitive_poses=[pose];message.world.collision_objects.append(collision)
            current_ids={item['id'] for item in items}
            for removed_id in known_ids-current_ids:
                removed=CollisionObject();removed.id=removed_id;removed.operation=CollisionObject.REMOVE;message.world.collision_objects.append(removed)
            known_ids=current_ids
            pub.publish(message);result={'wall_time_unix':time.time(),'isaac_wall_time_unix':state['wall_time_unix'],'base_world':B.tolist(),'joint_positions':dict(zip(robot['joint_names'],robot['joint_positions_rad'])),'obstacles':items,'ros_topic':'/planning_scene','robot_commands_enabled':False};path=RUNTIME_DIR/'moveit_model/isaac_scene.json';path.with_suffix('.tmp').write_text(json.dumps(result,indent=2));path.with_suffix('.tmp').replace(path)
            if args.once:rclpy.spin_once(node,timeout_sec=.2);break
            rclpy.spin_once(node,timeout_sec=.2)
    finally:node.destroy_node();rclpy.shutdown()

if __name__=='__main__':main()
