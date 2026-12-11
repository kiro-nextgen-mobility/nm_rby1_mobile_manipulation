"""Isaac-side visual mounting only. Runs after the robot USD is referenced."""
import json
from pathlib import Path
import math
import os
import time
import xml.etree.ElementTree as ET
import numpy as np

MOTION = {}
PHYSICAL = None
PREGRASP = None
PLANNING_SCENE = None
HEAD_CAMERA = None

from pxr import Gf, Sdf, UsdGeom


def mount(stage, robot_prim_path):
    global PHYSICAL
    directory = Path(__file__).parent / 'dg3f_b'
    physics = directory / 'physics.json'
    if physics.exists() and json.loads(physics.read_text()).get('enabled'):
        import runpy
        PHYSICAL = runpy.run_path(str(Path(__file__).parent / 'physical_tools.py'))
        return PHYSICAL['mount'](stage, robot_prim_path)
    config = json.loads((directory / 'mount.json').read_text())
    manifest = json.loads((directory / 'model_manifest.json').read_text())
    result = []
    root_ops = {}
    for side in ('left', 'right'):
        parent = robot_prim_path + '/' + config[side]['parent']
        if not stage.GetPrimAtPath(parent).IsValid():
            raise RuntimeError(f'DG-3F-B wrist missing: {parent}')
        path = parent + '/DG3FB'
        prim = stage.DefinePrim(path, 'Xform')
        prim.GetReferences().AddReference(str(directory / 'dg3f_b.usda'))
        # USD uses row-vector matrices. URDF RPY corresponds to Rz Ry Rx.
        r, p, y = config[side]['rpy_rad']
        rotation = (Gf.Rotation(Gf.Vec3d(1, 0, 0), math.degrees(r)) *
                    Gf.Rotation(Gf.Vec3d(0, 1, 0), math.degrees(p)) *
                    Gf.Rotation(Gf.Vec3d(0, 0, 1), math.degrees(y)))
        matrix = Gf.Matrix4d(1).SetRotate(rotation)
        translation = config['wrist_to_gripper_xyz_m']
        matrix.SetTranslateOnly(Gf.Vec3d(*translation))
        # Keep the hand under its wrist in the scene hierarchy. Fabric leaves
        # USD wrist poses stale, so author a world pose with a reset stack.
        xform = UsdGeom.Xformable(prim)
        root_ops[side] = xform.MakeMatrixXform()
        xform.SetResetXformStack(True)
        parent_world = UsdGeom.Xformable(stage.GetPrimAtPath(parent)).ComputeLocalToWorldTransform(0)
        root_ops[side].Set(matrix * parent_world)
        prim.CreateAttribute('research:mountStatus', Sdf.ValueTypeNames.String).Set(config['mount_status'])
        prim.CreateAttribute('research:mode', Sdf.ValueTypeNames.String).Set(config['mode'])
        mesh_count = sum(p.IsA(UsdGeom.Mesh) for p in stage.Traverse() if p.GetPath().HasPrefix(prim.GetPath()))
        if mesh_count != manifest['mesh_count']:
            raise RuntimeError(f'{side} gripper expected {manifest["mesh_count"]} meshes, got {mesh_count}')
        result.append({'side': side, 'prim_path': path, 'parent': parent,
                       'mount_matrix_row_major_usd': [list(row) for row in matrix],
                       'mesh_count': mesh_count, 'mode': config['mode'], 'tcp_calibrated': False,
                       'mount_status': config['mount_status'], 'physical_fixed_joint': False,
                       'wrist_child': True,
                       'posture_name': manifest['posture_name'],
                       'finger_joint_positions_deg': manifest['finger_joint_positions_deg']})
    print('[ResearchTools] Mounted visual DG-3F-B on both wrists; fingers fixed, no physics/TCP calibration')
    urdf = ET.parse(directory / 'source/urdf/dg3f_b.urdf').getroot()
    ready = json.loads((directory / 'ready_pose.json').read_text())['joint_positions_deg']
    tuning = json.loads((directory / 'open_close.json').read_text())
    ready_frames = finger_frames(urdf, ready)
    for tool in result:
        tool['command'] = 'open'
        tool['target_positions_deg'] = dict(ready)
        tool['finger_joint_positions_deg'] = dict(ready)
        tool['motion_mode'] = tuning['mode']
    MOTION.update(root_ops=root_ops, urdf=urdf, ready=ready, tuning=tuning, ready_frames=ready_frames,
                  mesh_ops={}, expected_tip={side:np.eye(4) for side in ('left','right')},
                  inverse_ready={k:np.linalg.inv(v) for k,v in ready_frames.items()},
                  last_wall=time.monotonic(), last_publish=0, last_request=None)
    for tool in result:
        for link in urdf.findall('link'):
            name=link.get('name')
            for n,_ in enumerate(link.findall('visual')):
                prim=stage.GetPrimAtPath(tool['prim_path']+'/'+name+'_'+str(n))
                MOTION['mesh_ops'][(tool['side'],name,n)] = UsdGeom.Xformable(prim).MakeMatrixXform()
                MOTION['mesh_ops'][(tool['side'],name,n)].Set(Gf.Matrix4d(1))
    return result


def reset(stage, robot, tools):
    if HEAD_CAMERA is not None:HEAD_CAMERA['reset']()
    # Scenario-owned start pose preserves the user-selected pantry base placement.
    selection=Path(__file__).parent.parent/'research_environment/selected_profile.json'
    scenario=selection.parent/'pantry/scenario1.json'
    if selection.exists() and json.loads(selection.read_text()).get('profile')=='pantry' and scenario.exists():
        data=json.loads(scenario.read_text())
        session=scenario.parent/'weekend_session.json'
        if session.exists():
            selected=json.loads(session.read_text())
            if selected.get('enabled') and selected.get('robot_start'):data=selected
        if data.get('enabled') and data.get('robot_start'):
            start=data['robot_start']
            if PHYSICAL is not None:
                from isaacsim.core.utils.rotations import quat_to_rot_matrix,rot_matrix_to_quat
                base_pos,base_quat=robot.base.get_world_pose();root_pos,root_quat=robot.get_world_pose()
                base=np.eye(4);base[:3,:3]=quat_to_rot_matrix(base_quat);base[:3,3]=base_pos
                root=np.eye(4);root[:3,:3]=quat_to_rot_matrix(root_quat);root[:3,3]=root_pos
                desired=np.eye(4);desired[:3,:3]=quat_to_rot_matrix(np.array(start['orientation_wxyz']));desired[:3,3]=start['position_m']
                root_goal=desired@np.linalg.inv(base)@root
                robot.set_world_pose(position=root_goal[:3,3],orientation=rot_matrix_to_quat(root_goal[:3,:3]))
                Path('/tmp/rby1_physical_reset_alignment.json').write_text(json.dumps({'base_before':base.tolist(),'root_before':root.tolist(),'desired_base':desired.tolist(),'root_goal':root_goal.tolist()}))
            else:robot.set_world_pose(position=np.array(start['position_m']),orientation=np.array(start['orientation_wxyz']))
    if PHYSICAL is not None:
        PHYSICAL['reset'](stage, robot, tools)


def mount_workcell(stage):
    import runpy
    selection=Path(__file__).parent.parent/'research_environment/selected_profile.json'
    profile=json.loads(selection.read_text())['profile'] if selection.exists() else 'tabletop'
    module=runpy.run_path(str(Path(__file__).parent/('pantry_scene.py' if profile=='pantry' else 'workcell_scene.py')))
    module['mount'](stage)
    if profile=='pantry':
        global HEAD_CAMERA
        HEAD_CAMERA=runpy.run_path(str(Path(__file__).parent/'head_camera.py'));HEAD_CAMERA['mount'](stage)
    return module


def sync(stage, robot, tools):
    """Follow PhysX wrist poses explicitly: Fabric does not update USD wrist transforms."""
    global PREGRASP,PLANNING_SCENE
    setup_request=Path('/dev/shm/rby1_episode_setup_request.json')
    if setup_request.exists() and setup_request.stat().st_mtime_ns!=MOTION.get('episode_request_seen'):
        import runpy
        MOTION['episode_request_seen']=setup_request.stat().st_mtime_ns
        runpy.run_path(str(Path(__file__).parent/'episode_setup.py'))['consume'](robot)
    if PREGRASP is None:
        import runpy
        PREGRASP=runpy.run_path(str(Path(__file__).parent/'pregrasp_marker.py'))
    PREGRASP['update'](stage)
    if PLANNING_SCENE is None:
        import runpy
        PLANNING_SCENE=runpy.run_path(str(Path(__file__).parent/'planning_scene_bridge.py'))
    try:
        PLANNING_SCENE['update'](stage)
    except Exception:
        import traceback,sys
        traceback.print_exc();sys.stderr.flush()
        raise
    if HEAD_CAMERA is not None:
        pantry=PLANNING_SCENE['update'].__globals__.get('WORKCELL')
        HEAD_CAMERA['update'](stage,allow_default_view=bool(pantry and pantry['update'].__globals__.get('SCENARIO_CAPTURED')))
    if PHYSICAL is not None:
        try:
            return PHYSICAL['sync'](stage, robot, tools)
        except Exception:
            import traceback
            traceback.print_exc()
            raise
    from isaacsim.core.utils.rotations import quat_to_rot_matrix
    import numpy as np
    update_fingers(stage, tools)
    for tool in tools:
        wrist = getattr(robot, 'link_' + tool['side'] + '_arm_6')
        position, quaternion = wrist.get_world_pose()
        world = np.eye(4)
        world[:3, :3] = quat_to_rot_matrix(quaternion)
        world[:3, 3] = position
        world = world @ np.array(tool['mount_matrix_row_major_usd']).T
        MOTION['root_ops'][tool['side']].Set(Gf.Matrix4d(world.T.tolist()))

    publish_state(stage, tools)


def origin_matrix(element):
    if element is None:return np.eye(4)
    r,p,y=map(float,element.get('rpy','0 0 0').split())
    rotation=(Gf.Rotation(Gf.Vec3d(1,0,0),math.degrees(r))*
              Gf.Rotation(Gf.Vec3d(0,1,0),math.degrees(p))*
              Gf.Rotation(Gf.Vec3d(0,0,1),math.degrees(y)))
    matrix=Gf.Matrix4d(1).SetRotate(rotation)
    matrix.SetTranslateOnly(Gf.Vec3d(*map(float,element.get('xyz','0 0 0').split())))
    return np.array(matrix).T


def finger_frames(urdf, positions):
    frames={'l_dg_base':np.eye(4)}
    for joint in urdf.findall('joint'):
        angle=math.radians(positions.get(joint.get('name'),0))
        rotation=np.eye(4)
        rotation[:2,:2]=[[math.cos(angle),-math.sin(angle)],[math.sin(angle),math.cos(angle)]]
        frames[joint.find('child').get('link')]=frames[joint.find('parent').get('link')]@origin_matrix(joint.find('origin'))@rotation
    return frames


def update_fingers(stage, tools):
    now=time.monotonic();dt=min(.05,max(0,now-MOTION['last_wall']));MOTION['last_wall']=now
    request=Path('/tmp/rby1_gripper_request.json')
    if request.exists():
        data=json.loads(request.read_text());request.unlink()
        try:
            action=data['action'];side=data.get('side','right')
            if action not in ('open','close') or side not in ('left','right','both'):
                raise ValueError('Only open/close and left/right/both are supported')
            for tool in tools:
                if side in (tool['side'],'both'):
                    target=dict(MOTION['ready'])
                    if action=='close':
                        for finger in (1,2,3):
                            for joint,angle in zip((3,4),MOTION['tuning']['closed_flexion_deg']):
                                target[f'j_dg_{finger}_{joint}']=angle
                    tool['command']=action;tool['target_positions_deg']=target
            MOTION['last_request']={'id':data['id'],'ok':True,'action':action}
        except Exception as exc:
            MOTION['last_request']={'id':data.get('id'),'ok':False,'error':str(exc)}
    for tool in tools:
        changed=False
        for name,target in tool['target_positions_deg'].items():
            current=tool['finger_joint_positions_deg'][name]
            step=float(np.clip(target-current,-MOTION['tuning']['speed_deg_s']*dt,MOTION['tuning']['speed_deg_s']*dt))
            if abs(step)>0:changed=True
            tool['finger_joint_positions_deg'][name]=current+step
        if changed:
            frames=finger_frames(MOTION['urdf'],tool['finger_joint_positions_deg'])
            for link in MOTION['urdf'].findall('link'):
                name=link.get('name');delta=frames[name]@MOTION['inverse_ready'][name]
                if name=='l_dg_1_tip':MOTION['expected_tip'][tool['side']]=delta
                for n,_ in enumerate(link.findall('visual')):
                    MOTION['mesh_ops'][(tool['side'],name,n)].Set(Gf.Matrix4d(delta.T.tolist()))


def publish_state(stage, tools):
    now=time.monotonic()
    if now-MOTION['last_publish']<.045:return
    MOTION['last_publish']=now
    hands=[]
    for tool in tools:
        positions=tool['finger_joint_positions_deg']
        error=max(abs(positions[k]-v) for k,v in tool['target_positions_deg'].items())
        # Read an actual mesh transform back, rather than reporting only the target.
        link='l_dg_1_tip';expected=MOTION['expected_tip'][tool['side']]
        actual=np.array(MOTION['mesh_ops'][(tool['side'],link,0)].Get()).T
        hands.append({'side':tool['side'],'command':tool['command'],
                      'positions_deg':dict(positions),'target_positions_deg':dict(tool['target_positions_deg']),
                      'moving':error>1e-5,'position_error_deg':error,
                      'visual_transform_error':float(np.max(np.abs(actual-expected)))})
    data={'wall_time_unix':time.time(),'mode':'visual_open_close','hands':hands,
          'last_request':MOTION['last_request'],'collision_enabled':False,'object_attachment':False}
    path='/tmp/rby1_gripper_state.json'
    with open(path+'.tmp','w') as stream:json.dump(data,stream)
    os.replace(path+'.tmp',path)


def robot_start_pose():
    """Author the container origin at the scenario start before PhysX starts."""
    selection=Path(__file__).parent.parent/'research_environment/selected_profile.json'
    session=selection.parent/'pantry/weekend_session.json'
    if session.exists():
        cfg=json.loads(session.read_text())
        if cfg.get('enabled') and cfg.get('robot_start'):
            start=cfg['robot_start'];position=np.array(start['position_m'],float);orientation=np.array(start['orientation_wxyz'],float)
            if position.shape!=(3,) or orientation.shape!=(4,) or not np.all(np.isfinite(np.r_[position,orientation])) or abs(np.linalg.norm(orientation)-1)>.001:raise ValueError('Invalid explicit mission startup pose')
            return position,orientation
    scenario=selection.parent/'pantry/scenario1.json'
    if selection.exists() and json.loads(selection.read_text()).get('profile')=='pantry' and scenario.exists():
        cfg=json.loads(scenario.read_text())
        if cfg.get('enabled') and cfg.get('robot_start'):
            start=cfg['robot_start'];return np.array(start['position_m']),np.array(start['orientation_wxyz'])
    return np.zeros(3),np.array([1.,0.,0.,0.])


def physics_step(robot):
    if PHYSICAL is not None:PHYSICAL['physics_step'](robot)
