"""Model contact-center shift as the existing DG-3F-B fingers curl.
The fixed public TCP is unchanged; task goals compensate the contact-center shift.
"""
import json,xml.etree.ElementTree as ET
import numpy as np
from tools.context import PROJECT_ROOT,CONFIG_DIR
from tools.build_gripper_model import origin,joint_motion
class ContactGeometry:
 def __init__(self):
  root=PROJECT_ROOT/'assets/grippers/dg3f_b';self.joints=ET.parse(root/'source/urdf/dg3f_b.urdf').getroot().findall('joint');self.ready=json.loads((root/'ready_pose.json').read_text())['joint_positions_deg'];cfg=json.loads((CONFIG_DIR/'tool_frame.json').read_text());self.tcp=np.array(cfg['gripper_to_tcp']);neutral=self.frames(self.ready);self.local=[np.linalg.inv(neutral[f'l_dg_{i}_tip'])@np.r_[cfg['reference_fingertip_centers_m'][i-1],1] for i in range(1,4)]
 def frames(self,q):
  frames={'l_dg_base':np.eye(4)}
  for j in self.joints:frames[j.find('child').get('link')]=frames[j.find('parent').get('link')]@origin(j.find('origin'))@joint_motion(j,q)
  return frames
 def center_in_tcp(self,q):
  f=self.frames(q);p=np.array([(f[f'l_dg_{i}_tip']@self.local[i-1])[:3] for i in range(1,4)]);A=2*(p[1:,:2]-p[0,:2]);b=np.sum(p[1:,:2]**2,axis=1)-np.sum(p[0,:2]**2);c=np.r_[np.linalg.solve(A,b),p[:,2].mean()];return (np.linalg.inv(self.tcp)@np.r_[c,1])[:3]
