"""Define a fixed, model-derived DG-3F-B grasp center from the open fingertip pads.

This writes project configuration; it does not command the robot. The reference
is the circumcenter of the three pad mesh AABB centers in their common plane.
"""
import json
import xml.etree.ElementTree as ET
import numpy as np
from tools.context import CONFIG_DIR
from tools.build_gripper_model import ASSET_DIR, origin, joint_motion, stl_points


def main():
    robot = ET.parse(ASSET_DIR/'source/urdf/dg3f_b.urdf').getroot()
    ready = json.loads((ASSET_DIR/'ready_pose.json').read_text())['joint_positions_deg']
    frames = {'l_dg_base': np.eye(4)}
    for joint in robot.findall('joint'):
        frames[joint.find('child').get('link')] = frames[joint.find('parent').get('link')] @ origin(joint.find('origin')) @ joint_motion(joint, ready)
    centers = []
    for finger in (1,2,3):
        link = robot.find(f"link[@name='l_dg_{finger}_tip']")
        visual = link.find('visual')
        mesh = visual.find('geometry/mesh').get('filename').split('package://dg3f_b_description/')[1]
        points = stl_points(ASSET_DIR/'source'/mesh)
        transform = frames[link.get('name')] @ origin(visual.find('origin'))
        points = points @ transform[:3,:3].T + transform[:3,3]
        centers.append((points.min(0)+points.max(0))/2)
    a,b,c = centers
    normal = np.cross(b-a,c-a); normal /= np.linalg.norm(normal)
    center = np.linalg.solve(np.array([2*(b-a),2*(c-a),normal]),
                             [b@b-a@a,c@c-a@a,normal@a])
    mount = json.loads((ASSET_DIR/'mount.json').read_text())
    wrist_gripper = origin(ET.Element('origin', {'xyz':' '.join(map(str,mount['wrist_to_gripper_xyz_m'])),
                                                 'rpy':' '.join(map(str,mount['right']['rpy_rad']))}))
    wrist_ee = np.eye(4); wrist_ee[2,3] = -.1261
    gripper_tcp = np.eye(4); gripper_tcp[:3,3] = center
    ee_tcp = np.linalg.inv(wrist_ee) @ wrist_gripper @ gripper_tcp
    result = {'enabled':True,'frame_id':'right_grasp_tcp','parent_frame':'ee_right',
              'definition':'Circumcenter of the three open fingertip-pad mesh AABB centers; fixed relative to the gripper, unchanged during open/close.',
              'calibration':'model-derived; not measured on hardware',
              'ee_to_tcp':ee_tcp.tolist(),'gripper_to_tcp':gripper_tcp.tolist(),
              'source_wrist_to_gripper':wrist_gripper.tolist(),
              'source_wrist_to_ee':wrist_ee.tolist(),
              'reference_fingertip_centers_m':[p.tolist() for p in centers]}
    (CONFIG_DIR/'tool_frame.json').write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps(result,indent=2))


if __name__ == '__main__':main()
