"""Model-derived axial pad motion during DG-3F-B closure (local simulation)."""
import json
import xml.etree.ElementTree as ET
import numpy as np
from tools.build_gripper_model import ASSET_DIR,origin,joint_motion,stl_points

class PadGeometry:
    def __init__(self):
        self.robot=ET.parse(ASSET_DIR/'source/urdf/dg3f_b.urdf').getroot()
        self.ready=json.loads((ASSET_DIR/'ready_pose.json').read_text())['joint_positions_deg']
        self.local=[]
        for finger in (1,2,3):
            link=self.robot.find(f"link[@name='l_dg_{finger}_tip']");visual=link.find('visual')
            mesh=visual.find('geometry/mesh').get('filename').split('package://dg3f_b_description/')[1]
            points=stl_points(ASSET_DIR/'source'/mesh);T=origin(visual.find('origin'))
            self.local.append((link.get('name'),points@T[:3,:3].T+T[:3,3]))
        self.open_z=self.pad_z(self.ready)
    def pad_z(self,positions):
        frames={'l_dg_base':np.eye(4)}
        for joint in self.robot.findall('joint'):
            frames[joint.find('child').get('link')]=frames[joint.find('parent').get('link')]@origin(joint.find('origin'))@joint_motion(joint,positions)
        centers=[]
        for name,points in self.local:
            T=frames[name];p=points@T[:3,:3].T+T[:3,3];centers.append((p.min(0)+p.max(0))/2)
        return float(np.mean(centers,axis=0)[2])
    def advance(self,positions):
        return float(np.clip(self.open_z-self.pad_z(positions),0.,.035))
