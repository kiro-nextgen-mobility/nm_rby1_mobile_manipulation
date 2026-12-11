"""Publish one manual World active-tool pose; orientation offsets use its local axes."""
import argparse
import json
from pathlib import Path
import time
import numpy as np
from tools.context import RUNTIME_DIR, CONFIG_DIR
from rby1_mobile_manipulation.core.tool_frame import FixedToolFrame
from tools.scene import snapshot, place
from rby1_mobile_manipulation.core.pose_policy import rotation_exp, quaternion_rotation, grasp_to_ee, rotation_quaternion


def measured_ee(scene):
    pose = np.array(scene['world_transforms']['link_right_arm_6'])
    offset = np.eye(4); offset[2,3] = -.1261  # same SDK ee_right tool transform as frame validation
    return pose @ offset


def configured_tool():
    path = CONFIG_DIR / 'tool_frame.json'
    return FixedToolFrame(json.loads(path.read_text()) if path.exists() else None)


def measured_controlled_tool(scene):
    return configured_tool().pose(measured_ee(scene))


def main():
    parser = argparse.ArgumentParser(description='Publish a manual active TCP pose in world')
    parser.add_argument('--position', nargs=3, type=float, help='World x y z; default current controlled TCP')
    orientation = parser.add_mutually_exclusive_group()
    orientation.add_argument('--quaternion', nargs=4, type=float, help='Absolute World quaternion x y z w')
    orientation.add_argument('--relative-rpy-deg', nargs=3, type=float, help='Local active-tool roll pitch yaw offsets, applied Rz Ry Rx')
    parser.add_argument('--ee-to-grasp', type=Path, help='Optional JSON 4x4 T_ee_grasp; input pose then denotes grasp frame')
    parser.add_argument('--save', type=Path, help='Save the resulting World active-tool target')
    args = parser.parse_args()
    import rclpy
    from geometry_msgs.msg import PoseStamped
    from std_msgs.msg import String
    offset = np.array(json.loads(args.ee_to_grasp.read_text())) if args.ee_to_grasp else np.eye(4)
    tool = configured_tool()
    T = measured_ee(snapshot()) @ (offset if args.ee_to_grasp else tool.transform)
    if args.position is not None:T[:3,3] = args.position
    if args.quaternion is not None:T[:3,:3] = quaternion_rotation(args.quaternion)
    elif args.relative_rpy_deg is not None:
        r,p,y = np.deg2rad(args.relative_rpy_deg)
        T[:3,:3] = T[:3,:3] @ rotation_exp([0,0,y]) @ rotation_exp([0,p,0]) @ rotation_exp([r,0,0])
    if args.ee_to_grasp is not None:
        T = grasp_to_ee(T, offset) @ tool.transform
    q = rotation_quaternion(T[:3,:3])
    data = {'frame_id':'world','tool_frame':tool.frame_id,'position_m':T[:3,3].tolist(),'orientation_xyzw':q,
            'tool_convention':'explicit ee_to_grasp transform' if args.ee_to_grasp else 'configured model-derived TCP' if tool.enabled else 'legacy virtual ee_right'}
    rclpy.init();node = rclpy.create_node('manual_ee_pose_goal')
    status = {}
    def receive(msg):
        status.clear();status.update(json.loads(msg.data))
    subscription = node.create_subscription(String, '/rby1_controller/status', receive, 1)
    publisher = node.create_publisher(PoseStamped, '/rby1_controller/goal_pose', 1)
    try:
        deadline = time.monotonic()+5
        while publisher.get_subscription_count()==0 or not status:
            if time.monotonic()>deadline:raise RuntimeError('Pose controller subscriber unavailable')
            rclpy.spin_once(node, timeout_sec=.1)
        if status.get('orientation_policy') == 'adaptive_grasp':
            raise RuntimeError('Use the manual Stage 2 pose controller for quaternion goals; adaptive grasp consumes positions')
        if status.get('control_stage') != 2 or status.get('goal_source') != 'ros':
            raise RuntimeError('Start the Stage 2 ROS pose controller before sending an orientation goal')
        if status.get('target_tool_frame', tool.frame_id) != tool.frame_id:
            raise RuntimeError('Controller/tool configuration mismatch')
        msg = PoseStamped();msg.header.frame_id='world';msg.header.stamp=node.get_clock().now().to_msg()
        msg.pose.position.x,msg.pose.position.y,msg.pose.position.z=map(float,T[:3,3])
        msg.pose.orientation.x,msg.pose.orientation.y,msg.pose.orientation.z,msg.pose.orientation.w=q
        place(T[:3,3])
        publisher.publish(msg)
        rclpy.spin_once(node, timeout_sec=.3)
        if args.save:
            args.save.parent.mkdir(parents=True,exist_ok=True)
            args.save.write_text(json.dumps(data,indent=2)+'\n')
        print(json.dumps(data,indent=2))
    finally:
        node.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()
