"""Build a read-only MoveIt model from SDK A1.2 and fixed-open DG-3F-B assets."""
import copy,hashlib,json,os
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation
from tools.context import PROJECT_ROOT,RUNTIME_DIR,CONFIG_DIR
from tools.build_gripper_model import origin,joint_motion

def main():
    source=Path(os.environ.get('RBY1_SDK_MODEL_URDF',Path.home()/'rby1-sdk/models/rby1a/urdf/model_v1.2.urdf')).expanduser();robot=ET.parse(source).getroot();out=RUNTIME_DIR/'moveit_model';out.mkdir(exist_ok=True)
    robot.set('name','rby1_a12_dg3fb_open')
    for elem in list(robot):
        if elem.tag not in ('link','joint','material'):robot.remove(elem)
        elif elem.tag=='joint' and elem.get('name','').startswith('gripper_finger_'):robot.remove(elem)
        elif elem.tag=='link' and elem.get('name','').startswith('ee_finger_'):robot.remove(elem)
    for name in ('ee_right','ee_left'):
        link=robot.find("link[@name='"+name+"']")
        for item in list(link):
            if item.tag in ('visual','collision'):link.remove(item)
    # The SDK wrist capsule also envelopes the stock end effector. Use the
    # wrist CAD itself when fitting an independently modeled DG-3F-B.
    wrist_mesh_links=[]
    for link_name in ('link_right_arm_5','link_left_arm_5','link_torso_2','link_torso_4','link_torso_5'):
        link=robot.find("link[@name='"+link_name+"']")
        for item in list(link.findall('collision')):link.remove(item)
        for visual in link.findall('visual'):
            collision=copy.deepcopy(visual);collision.tag='collision'
            material=collision.find('material')
            if material is not None:collision.remove(material)
            link.append(collision)
        wrist_mesh_links.append(link.get('name'))
    capsule_count=0
    for link in robot.findall('link'):
        for collision in list(link.findall('collision')):
            geometry=collision.find('geometry');capsule=geometry.find('capsule')
            if capsule is None:continue
            capsule_count+=1;radius=float(capsule.get('radius'));length=float(capsule.get('length'));T=origin(collision.find('origin'))
            geometry.remove(capsule);ET.SubElement(geometry,'cylinder',radius=str(radius),length=str(length))
            for sign in (-1,1):
                sphere=ET.SubElement(link,'collision');center=T[:3,3]+sign*length/2*T[:3,2];ET.SubElement(sphere,'origin',xyz=' '.join(map(str,center)),rpy='0 0 0');ET.SubElement(ET.SubElement(sphere,'geometry'),'sphere',radius=str(radius))
    for joint in robot.findall('joint'):
        limit=joint.find('limit')
        if limit is not None and limit.get('effort') is None:limit.set('effort','1000')
    for mesh in robot.iter('mesh'):mesh.set('filename',(source.parent/mesh.get('filename')).resolve().as_uri())
    synthesized=[]
    for link in robot.findall('link'):
        if link.find('collision') is None:
            for visual in link.findall('visual'):
                c=copy.deepcopy(visual);c.tag='collision';material=c.find('material')
                if material is not None:c.remove(material)
                link.append(c);synthesized.append(link.get('name'))
    asset=PROJECT_ROOT/'assets/grippers/dg3f_b';mount=json.loads((asset/'mount.json').read_text());ready=json.loads((asset/'ready_pose.json').read_text())['joint_positions_deg']
    def fixed(name,parent,child,T):
        j=ET.SubElement(robot,'joint',name=name,type='fixed');ET.SubElement(j,'parent',link=parent);ET.SubElement(j,'child',link=child);ET.SubElement(j,'origin',xyz=' '.join(map(str,T[:3,3])),rpy=' '.join(map(str,Rotation.from_matrix(T[:3,:3]).as_euler('xyz'))))
    for side in ('right','left'):
        hand=ET.parse(asset/'source/urdf/dg3f_b.urdf').getroot();prefix=side+'_dg_'
        for link in hand.findall('link'):
            link=copy.deepcopy(link);link.set('name',prefix+link.get('name'))
            for mesh in link.iter('mesh'):mesh.set('filename',(asset/'source'/mesh.get('filename').split('package://dg3f_b_description/')[1]).resolve().as_uri())
            robot.append(link)
        for joint in hand.findall('joint'):
            T=origin(joint.find('origin'))@joint_motion(joint,ready);fixed(prefix+joint.get('name'),prefix+joint.find('parent').get('link'),prefix+joint.find('child').get('link'),T)
        T=np.eye(4);T[:3,:3]=Rotation.from_euler('xyz',mount[side]['rpy_rad']).as_matrix();T[:3,3]=mount['wrist_to_gripper_xyz_m'];fixed(side+'_dg_mount',mount[side]['parent'],prefix+'l_dg_base',T)
        for material in hand.findall('material'):
            if robot.find("material[@name='"+material.get('name')+"']") is None:robot.append(copy.deepcopy(material))
    ET.SubElement(robot,'link',name='right_grasp_tcp');fixed('right_grasp_tcp_joint','ee_right','right_grasp_tcp',np.asarray(json.loads((CONFIG_DIR/'tool_frame.json').read_text())['ee_to_tcp']))
    ET.indent(robot);ET.ElementTree(robot).write(out/'robot.urdf',encoding='unicode',xml_declaration=True)
    srdf='<robot name="rby1_a12_dg3fb_open"><group name="right_arm"><chain base_link="link_torso_5" tip_link="right_grasp_tcp"/></group><end_effector name="right_hand" parent_link="right_grasp_tcp" group="right_hand"/><group name="right_hand">'+''.join('<link name="'+l.get('name')+'"/>' for l in robot.findall('link') if l.get('name').startswith('right_dg_'))+'</group></robot>'
    semantic=ET.fromstring(srdf)
    allowed=[]
    for joint in robot.findall('joint'):
        parent=joint.find('parent').get('link');child=joint.find('child').get('link')
        ET.SubElement(semantic,'disable_collisions',link1=parent,link2=child,reason='Adjacent')
        allowed.append({'link1':parent,'link2':child,'reason':'Adjacent'})
    ET.indent(semantic);ET.ElementTree(semantic).write(out/'robot.srdf',encoding='unicode',xml_declaration=True)
    missing=[m.get('filename') for m in robot.iter('mesh') if not Path(m.get('filename').removeprefix('file://')).exists()]
    if missing:raise RuntimeError('Missing mesh files: '+str(missing))
    (out/'manifest.json').write_text(json.dumps({'sdk_model_source':str(source),'sdk_model_sha256':hashlib.sha256(source.read_bytes()).hexdigest(),'gripper_mode':'fixed open from ready_pose.json','collision_fallback_links':synthesized,'capsules_converted':capsule_count,'wrist_mesh_links':wrist_mesh_links,'allowed_collision_pairs':allowed,'wheel_effort_placeholder_nm':1000,'mesh_paths':'local absolute file URIs; regenerate when moving checkout','robot_execution_enabled':False},indent=2)+'\n')
    print(out)

if __name__=='__main__':main()
