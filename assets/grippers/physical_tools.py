"""Isaac-only DG-3F-B articulated contact model and bounded tabletop experiment IO."""
import json, math, os, time, xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema, UsdShade

STATE={}
DIRECTORY=Path(__file__).parent/'dg3f_b'


def atomic(path,data):
    payload=json.dumps(data)
    for dest in (Path(path),Path('/dev/shm')/Path(path).name):
        temporary=dest.with_name(dest.name+'.tmp');temporary.write_text(payload);os.replace(temporary,dest)


def matrix(origin):
    if origin is None:return np.eye(4)
    r,p,y=map(float,origin.get('rpy','0 0 0').split())
    cr,sr,cp,sp,cy,sy=math.cos(r),math.sin(r),math.cos(p),math.sin(p),math.cos(y),math.sin(y)
    m=np.eye(4);m[:3,:3]=[[cy*cp,cy*sp*sr-sy*cr,cy*sp*cr+sy*sr],[sy*cp,sy*sp*sr+cy*cr,sy*sp*cr-cy*sr],[-sp,cp*sr,cp*cr]]
    m[:3,3]=list(map(float,origin.get('xyz','0 0 0').split()));return m


def quat(rotation):
    q=Gf.Matrix3d(rotation.T.tolist()).ExtractRotation().GetQuat()
    return Gf.Quatf(float(q.GetReal()),Gf.Vec3f(*q.GetImaginary()))


KINEMATICS={}
def hand_kinematics(urdf):
    if urdf not in KINEMATICS:
        import runpy
        KINEMATICS[urdf]=runpy.run_path(str(Path(__file__).parent/'hand_kinematics.py'))['HandKinematics'](urdf)
    return KINEMATICS[urdf]


def frames(urdf,positions):
    return hand_kinematics(urdf).frames(positions)


def bind_material(prim,material):
    UsdShade.MaterialBindingAPI.Apply(prim).Bind(material,UsdShade.Tokens.weakerThanDescendants,'physics')


def collider(prim,material,config,mesh=False):
    UsdPhysics.CollisionAPI.Apply(prim)
    if mesh:UsdPhysics.MeshCollisionAPI.Apply(prim).CreateApproximationAttr('convexHull')
    api=PhysxSchema.PhysxCollisionAPI.Apply(prim)
    api.CreateContactOffsetAttr(config['contact_offset_m']);api.CreateRestOffsetAttr(config['rest_offset_m'])
    bind_material(prim,material)


def drive_parameters(config,name):
    finger=name.split('_')[2];override=config.get('finger_drive_overrides',{}).get(finger,{})
    return config['drive_stiffness_nm_rad']*override.get('stiffness_scale',1.),config['drive_max_effort_nm']*override.get('effort_scale',1.)


def mount(stage,robot_path):
    config=json.loads((DIRECTORY/'physics.json').read_text());urdf=ET.parse(DIRECTORY/'source/urdf/dg3f_b.urdf').getroot()
    mounts=json.loads((DIRECTORY/'mount.json').read_text());ready=json.loads((DIRECTORY/'ready_pose.json').read_text())['joint_positions_deg']
    neutral=frames(urdf,ready)
    material=UsdShade.Material.Define(stage,'/World/Physics_Materials/dg3f_contact')
    api=UsdPhysics.MaterialAPI.Apply(material.GetPrim());api.CreateStaticFrictionAttr(config['static_friction']);api.CreateDynamicFrictionAttr(config['dynamic_friction']);api.CreateRestitutionAttr(0.)
    tools=[];drives={};body_paths={};joint_names={};limits={}
    for side in ('left','right'):
        wrist=robot_path+'/'+mounts[side]['parent'];root=robot_path+'/DG3FB_'+side
        UsdGeom.Xform.Define(stage,root)
        mount_origin=ET.Element('origin',xyz=' '.join(map(str,mounts['wrist_to_gripper_xyz_m'])),rpy=' '.join(map(str,mounts[side]['rpy_rad'])))
        offset=matrix(mount_origin);parent=np.array(UsdGeom.Xformable(stage.GetPrimAtPath(wrist)).ComputeLocalToWorldTransform(0)).T
        initial=parent@offset
        robot_world=np.array(UsdGeom.Xformable(stage.GetPrimAtPath(robot_path)).ComputeLocalToWorldTransform(0)).T
        root_from_world=np.linalg.inv(robot_world)
        for link in urdf.findall('link'):
            name=link.get('name');path=root+'/'+name;body=UsdGeom.Xform.Define(stage,path)
            body.AddTransformOp().Set(Gf.Matrix4d((root_from_world@initial@neutral[name]).T.tolist()))
            UsdPhysics.RigidBodyAPI.Apply(body.GetPrim())
            inertia=link.find('inertial');mass=UsdPhysics.MassAPI.Apply(body.GetPrim())
            mass.CreateMassAttr(float(inertia.find('mass').get('value')))
            im=matrix(inertia.find('origin'));mass.CreateCenterOfMassAttr(Gf.Vec3f(*im[:3,3]));mass.CreatePrincipalAxesAttr(quat(im[:3,:3]))
            ii=inertia.find('inertia');mass.CreateDiagonalInertiaAttr(Gf.Vec3f(*[float(ii.get(k)) for k in ('ixx','iyy','izz')]))
            phys=PhysxSchema.PhysxRigidBodyAPI.Apply(body.GetPrim());phys.CreateSolverPositionIterationCountAttr(16);phys.CreateSolverVelocityIterationCountAttr(4)
            for n,_ in enumerate(link.findall('visual')):
                # Source mesh points were baked in the neutral hand frame.
                unbake=UsdGeom.Xform.Define(stage,path+'/visual_'+str(n));unbake.AddTransformOp().Set(Gf.Matrix4d(np.linalg.inv(neutral[name]).T.tolist()))
                mesh=stage.DefinePrim(str(unbake.GetPath())+'/mesh','Mesh')
                mesh.GetReferences().AddReference(str(DIRECTORY/'dg3f_b.usda'),Sdf.Path('/DG3FB/'+name+'_'+str(n)))
                collider(mesh,material,config,mesh=True)
            body_paths[(side,name)]=path
        for j in urdf.findall('joint'):
            source=j.get('name');name=side+'_'+source.removeprefix('j_');path=root+'/joints/'+name
            fixed=j.get('type')=='fixed';joint=(UsdPhysics.FixedJoint if fixed else UsdPhysics.RevoluteJoint).Define(stage,path)
            a=root+'/'+j.find('parent').get('link');b=root+'/'+j.find('child').get('link')
            joint.CreateBody0Rel().SetTargets([Sdf.Path(a)]);joint.CreateBody1Rel().SetTargets([Sdf.Path(b)])
            origin=matrix(j.find('origin'));joint.CreateLocalPos0Attr(Gf.Vec3f(*origin[:3,3]));joint.CreateLocalRot0Attr(quat(origin[:3,:3]))
            joint.CreateLocalPos1Attr(Gf.Vec3f(0));joint.CreateLocalRot1Attr(Gf.Quatf(1))
            if not fixed:
                joint.CreateAxisAttr('Z');limit=j.find('limit');lo,hi=[math.degrees(float(limit.get(k))) for k in ('lower','upper')]
                lo,hi=config['limit_overrides_deg'].get(source,[lo,hi]);limits[source]=(lo,hi)
                joint.CreateLowerLimitAttr(lo);joint.CreateUpperLimitAttr(hi)
                prim=joint.GetPrim();prim.CreateAttribute('research:fingerDrive',Sdf.ValueTypeNames.Bool).Set(True)
                drive=UsdPhysics.DriveAPI.Apply(prim,'angular');drive.CreateTypeAttr('force')
                stiffness,effort=drive_parameters(config,source)
                drive.CreateStiffnessAttr(stiffness);drive.CreateDampingAttr(config['drive_damping_nm_s_rad']);drive.CreateMaxForceAttr(effort);drive.CreateTargetPositionAttr(ready[source])
                jp=PhysxSchema.PhysxJointAPI.Apply(prim);jp.CreateArmatureAttr(.00001);jp.CreateJointFrictionAttr(0.);jp.CreateMaxJointVelocityAttr(config['speed_deg_s']*2)
                drives[(side,source)]=drive;joint_names[(side,source)]=name
        attach=UsdPhysics.FixedJoint.Define(stage,robot_path+'/joints/'+side+'_dg3fb_mount')
        attach.CreateBody0Rel().SetTargets([Sdf.Path(wrist)]);attach.CreateBody1Rel().SetTargets([Sdf.Path(root+'/l_dg_base')]);attach.CreateLocalPos0Attr(Gf.Vec3f(*offset[:3,3]));attach.CreateLocalRot0Attr(quat(offset[:3,:3]));attach.CreateLocalPos1Attr(Gf.Vec3f(0));attach.CreateLocalRot1Attr(Gf.Quatf(1))
        tools.append({'side':side,'prim_path':root,'parent':wrist,'mode':'physical_articulated','physical_fixed_joint':True,'wrist_child':False,'mesh_count':16,'tcp_calibrated':False,'mount_status':'simulated_fixed_joint_model_derived','mount_matrix_row_major_usd':offset.T.tolist(),'command':'open','target_positions_deg':dict(ready),'finger_joint_positions_deg':dict(ready),'world_transform':initial.tolist()})
    monitored_bodies=[]
    for prim in stage.Traverse():
        if str(prim.GetPath()).startswith(robot_path+'/') and prim.HasAPI(UsdPhysics.RigidBodyAPI):
            PhysxSchema.PhysxContactReportAPI.Apply(prim).CreateThresholdAttr(0.)
            monitored_bodies.append(str(prim.GetPath()))
    STATE.update(monitored_bodies=monitored_bodies,table_object_contact_reports=0,robot_path=robot_path,table_contacts={},table_contact_reports=0,config=config,urdf=urdf,ready=ready,drives=drives,body_paths=body_paths,joint_names=joint_names,limits=limits,initialized=False,last_request=None,last_publish=0,last_time=time.monotonic(),scene=None,contacts={},tools=tools)
    print('[ResearchTools] Physical DG-3F-B: 24 driven joints, 32 rigid links, convex-hull contact, fixed wrist mounts',flush=True)
    return tools


def initialize(robot,tools):
    from isaacsim.core.prims import SingleRigidPrim
    pairs=list(STATE['joint_names']);indices=np.array([robot.dof_names.index(STATE['joint_names'][k]) for k in pairs])
    robot._articulation_view.switch_control_mode('position',joint_indices=indices.tolist())
    robot.set_joint_positions(np.array([math.radians(STATE['ready'][k[1]]) for k in pairs]),joint_indices=indices)
    robot.set_joint_velocities(np.zeros(len(indices)),joint_indices=indices)
    robot._articulation_view.set_gains(kps=np.array([[drive_parameters(STATE['config'],name)[0] for side,name in pairs]]),kds=np.full((1,len(indices)),STATE['config']['drive_damping_nm_s_rad']),joint_indices=indices.tolist(),save_to_usd=False)
    efforts=np.array([[drive_parameters(STATE['config'],name)[1] for side,name in pairs]])
    robot._articulation_view.set_max_efforts(efforts,joint_indices=indices.tolist())
    STATE['controller_kp']=np.array([drive_parameters(STATE['config'],name)[0] for side,name in pairs]);STATE['controller_kd']=np.full(len(indices),STATE['config']['drive_damping_nm_s_rad']);STATE['controller_caps']=efforts[0].copy()
    if STATE['config'].get('actuation_mode')=='explicit_pd':robot._articulation_view.switch_control_mode('effort',joint_indices=indices.tolist())
    probes={}
    for key,path in STATE['body_paths'].items():
        if key[1]=='l_dg_base' or key[1].endswith('_tip'):
            probes[key]=SingleRigidPrim(path,name='probe_'+key[0]+key[1]);probes[key].initialize()
    STATE.update(indices=indices,pairs=pairs,probes=probes,initialized=True)
    if 'contact_subscription' not in STATE:
        from omni.physx import get_physx_simulation_interface
        STATE['contact_subscription']=get_physx_simulation_interface().subscribe_contact_report_events(contact_report)
    STATE.setdefault('pantry_contacts',{});STATE.setdefault('pantry_table_contacts',{})
    robot.set_solver_position_iteration_count(16);robot.set_solver_velocity_iteration_count(4)


def reset(stage,robot,tools):
    STATE['initialized']=False;STATE['contacts'].clear();STATE['last_time']=time.monotonic()
    for tool in tools:
        tool['command']='open';tool['target_positions_deg']=dict(STATE['ready']);tool['finger_joint_positions_deg']=dict(STATE['ready'])
    if STATE['scene'] is not None:STATE['scene']['probe']=None


def consume_request(tools):
    path=Path('/tmp/rby1_gripper_request.json')
    if not path.exists():return
    data=json.loads(path.read_text());path.unlink()
    try:
        action=data['action'];side=data.get('side','right');closure=float(data.get('closure',1.))
        if not np.isfinite(closure) or not 0.<=closure<=1.:raise ValueError('Closure must be between zero and one')
        if action not in ('open','close','grasp_force') or side not in ('left','right','both'):raise ValueError('Invalid simulated hand action/side')
        force_n=float(data.get('force_n',5.))
        if not np.isfinite(force_n) or not 0<=force_n<=10:raise ValueError('Simulator force command outside 0..10 N')
        for tool in tools:
            if side not in (tool['side'],'both'):continue
            tool['force_grasp_n']=force_n if action=='grasp_force' else 0.
            target=dict(STATE['ready'])
            if action=='close':
                for f in (1,2,3):
                    for n,v in zip((3,4),STATE['config']['closed_flexion_deg']):target[f'j_dg_{f}_{n}']=STATE['ready'][f'j_dg_{f}_{n}']+closure*(v-STATE['ready'][f'j_dg_{f}_{n}'])
            tool['command']=action;tool['target_positions_deg']=target
        STATE['last_request']={'id':data['id'],'ok':True,'action':action}
        if action == 'open':
            STATE['last_request']['physical_ack_wall_time_unix'] = time.time()
    except Exception as exc:STATE['last_request']={'id':data.get('id'),'ok':False,'error':str(exc)}



def consume_drive_request(robot):
    path=Path('/tmp/rby1_gripper_drive_request.json')
    if not path.exists():return
    data=json.loads(path.read_text());path.unlink()
    try:
        side=data.get('side','right');finger=int(data['finger'])
        kp=float(data['stiffness_nm_rad']);kd=float(data['damping_nm_s_rad']);cap=float(data['max_effort_nm'])
        if side not in ('left','right') or finger not in (1,2,3):raise ValueError('Invalid hand/finger')
        if not (1<=kp<=200 and .05<=kd<=5 and .05<=cap<=5):raise ValueError('Drive settings outside simulator test bounds')
        selected=[i for i,(hand,name) in enumerate(STATE['pairs']) if hand==side and name.startswith(f'j_dg_{finger}_')]
        indices=STATE['indices'][selected].tolist()
        if STATE['config'].get('actuation_mode')=='explicit_pd':
            STATE['controller_kp'][selected]=kp;STATE['controller_kd'][selected]=kd;STATE['controller_caps'][selected]=cap
        else:robot._articulation_view.set_gains(kps=np.full((1,len(indices)),kp),kds=np.full((1,len(indices)),kd),joint_indices=indices,save_to_usd=False)
        robot._articulation_view.set_max_efforts(np.full((1,len(indices)),cap),joint_indices=indices)
        STATE['drive_request_ack']={**data,'ok':True}
    except Exception as exc:STATE['drive_request_ack']={'id':data.get('id'),'ok':False,'error':str(exc)}


def sync(stage,robot,tools):
    from isaacsim.core.utils.rotations import quat_to_rot_matrix
    if not STATE['initialized']:initialize(robot,tools)
    consume_request(tools)
    consume_drive_request(robot)
    now=time.monotonic();dt=min(.05,max(0,now-STATE['last_time']));STATE['last_time']=now
    commands={}
    for tool in tools:
        want=tool.get('force_grasp_n',0.)>0
        if want!=tool.get('force_mode_active',False):
            selected=[i for i,(side,name) in enumerate(STATE['pairs']) if side==tool['side'] and name.endswith(('_3','_4'))];indices=STATE['indices'][selected].tolist()
            robot._articulation_view.switch_control_mode('effort' if want else 'position',joint_indices=indices)
            if not want:
                measured=robot.get_joint_positions(joint_indices=STATE['indices'][selected])
                for index,value in zip(selected,measured):tool['finger_joint_positions_deg'][STATE['pairs'][index][1]]=math.degrees(value)
                robot._articulation_view.set_gains(kps=STATE['controller_kp'][selected][None,:],kds=STATE['controller_kd'][selected][None,:],joint_indices=indices,save_to_usd=False)
                robot.set_joint_efforts(np.zeros(len(indices)),joint_indices=indices)
            tool['force_mode_active']=want
    for tool in tools:
        for name,target in tool['target_positions_deg'].items():
            old=tool['finger_joint_positions_deg'][name];step=np.clip(target-old,-STATE['config']['speed_deg_s']*dt,STATE['config']['speed_deg_s']*dt)
            tool['finger_joint_positions_deg'][name]=old+step;commands[(tool['side'],name)]=math.radians(old+step)
        pos,q=STATE['probes'][(tool['side'],'l_dg_base')].get_world_pose();world=np.eye(4);world[:3,:3]=quat_to_rot_matrix(q);world[:3,3]=pos;tool['world_transform']=world.tolist()
    from isaacsim.core.utils.types import ArticulationAction
    STATE['command_radians']=np.array([commands[k] for k in STATE['pairs']])
    if STATE['config'].get('actuation_mode')!='explicit_pd':
        selected=[i for i,(side,name) in enumerate(STATE['pairs']) if not (next(t for t in tools if t['side']==side).get('force_mode_active') and name.endswith(('_3','_4')))];robot.apply_action(ArticulationAction(joint_positions=STATE['command_radians'][selected],joint_indices=STATE['indices'][selected]))
    scene_io(stage)
    if now-STATE['last_publish']<.045:return
    STATE['last_publish']=now;actual=np.rad2deg(robot.get_joint_positions(joint_indices=STATE['indices']));hands=[]
    for tool in tools:
        measured={name:float(actual[n]) for n,(side,name) in enumerate(STATE['pairs']) if side==tool['side']}
        ramp_error=float(max(abs(tool['finger_joint_positions_deg'][k]-v) for k,v in tool['target_positions_deg'].items()))
        hands.append({'side':tool['side'],'command':tool['command'],'positions_deg':measured,'target_positions_deg':tool['target_positions_deg'],'command_positions_deg':tool['finger_joint_positions_deg'],'moving':ramp_error>.01,'position_error_deg':max(abs(measured[k]-v) for k,v in tool['target_positions_deg'].items()),'tip_world_m':{name:STATE['probes'][(tool['side'],name)].get_world_pose()[0].tolist() for name in ('l_dg_1_tip','l_dg_2_tip','l_dg_3_tip')}})
    kp,kd=robot._articulation_view.get_gains(joint_indices=STATE['indices'])
    atomic('/tmp/rby1_gripper_state.json',{'wall_time_unix':time.time(),'mode':'physical_articulated','hands':hands,'last_request':STATE['last_request'],'collision_enabled':True,'object_attachment':False,'drive_max_effort_nm':STATE['config']['drive_max_effort_nm'],'finger_drive_overrides':STATE['config'].get('finger_drive_overrides',{}),'self_collision_enabled':False,'pantry_object_contacts':{key:[v for v in values.values() if time.monotonic()-v['last_monotonic_s']<.2] for key,values in STATE.get('object_contacts',{}).items()},'pantry_contacts':[v for v in STATE.get('pantry_contacts',{}).values() if time.monotonic()-v['last_monotonic_s']<.2],'pantry_table_contacts':[v for v in STATE.get('pantry_table_contacts',{}).values() if time.monotonic()-v['last_monotonic_s']<.2],**furniture_contact_payload(STATE),'debug':{'pairs':STATE['pairs'],'targets_deg':np.rad2deg(robot._articulation_view._physics_view.get_dof_position_targets()[0,STATE['indices']]).tolist(),'kp':kp.tolist(),'kd':kd.tolist(),'max_efforts_nm':robot._articulation_view.get_max_efforts(joint_indices=STATE['indices']).tolist(),'joint_velocities_rad_s':robot.get_joint_velocities(joint_indices=STATE['indices']).tolist(),'drive_request_ack':STATE.get('drive_request_ack'),'force_control':STATE.get('force_control_debug'),'force_computation_hz':STATE.get('force_computation_hz',500.),'force_application_hz':500.,'actuation_mode':STATE['config'].get('actuation_mode','implicit_position'),'controller_kp':STATE['controller_kp'].tolist(),'controller_caps_nm':STATE['controller_caps'].tolist(),'requested_efforts_nm':STATE.get('requested_efforts',np.zeros(len(STATE['pairs']))).tolist(),'applied_external_efforts_nm':robot.get_applied_joint_efforts(joint_indices=STATE['indices']).tolist()}})


def camera_view(data,default_eye,default_target):
    from isaacsim.core.utils.viewports import set_camera_view
    eye=np.asarray(data.get('camera_eye_m',default_eye),dtype=float);target=np.asarray(data.get('camera_target_m',default_target),dtype=float)
    if eye.shape!=(3,) or target.shape!=(3,) or not np.all(np.isfinite([eye,target])) or np.max(np.abs([eye,target]))>15 or np.linalg.norm(eye-target)<.2:raise ValueError('Invalid bounded camera view')
    set_camera_view(eye=eye,target=target)


def scene_io(stage):
    """Spawn/reset/relocate a bounded fixture between trials; never attach an object."""
    request=Path('/tmp/rby1_tabletop_request.json')
    if request.exists():
        data=json.loads(request.read_text());request.unlink()
        try:
            if data['action'] not in ('spawn','reset','relocate','view'):raise ValueError('Only spawn/reset/relocate/view')
            if data['action']=='view':
                if STATE['scene'] is None:raise ValueError('Spawn a fixture first')
                camera_view(data,[3.,-3.,2.],[1.,0.,1.])
                STATE['scene_ack']={'id':data['id'],'ok':True}
                return
            if data['action'] in ('reset','relocate'):
                fixture=STATE['scene']
                if fixture is None or fixture['probe'] is None:raise ValueError('Spawn a fixture first')
                if any(t['command']!='open' for t in STATE['tools']):raise ValueError('Open hands before fixture placement')
                if any('DG3FB_' in body and time.monotonic()-contact['last_monotonic_s']<.2 for body,contact in STATE['contacts'].items()):raise ValueError('Hand/object contact must end before fixture placement')
                position=np.array(fixture['initial_position_m'],dtype=float)
                if data['action']=='relocate':
                    position=np.asarray(data['position_m'],dtype=float);reference=np.array(fixture['initial_position_m'])
                    if position.shape!=(3,) or not np.all(np.isfinite(position)) or np.max(np.abs(position[:2]-reference[:2]))>.12 or abs(position[2]-reference[2])>.001:raise ValueError('Relocation limited to +/-12cm XY on the same tabletop')
                fixture['probe'].set_world_pose(position,np.array([1.,0.,0.,0.]))
                fixture['probe'].set_linear_velocity(np.zeros(3));fixture['probe'].set_angular_velocity(np.zeros(3))
                fixture['placement_count']=fixture.get('placement_count',0)+1
                fixture['last_placement_position_m']=position.tolist()
                STATE['contacts'].clear()
                STATE['scene_ack']={'id':data['id'],'ok':True}
                return
            if STATE['scene'] is not None:raise ValueError('Fixture already exists; use reset')
            position=np.array(data['position_m'],dtype=float);radius=float(data.get('radius_m',.025));height=float(data.get('height_m',.12));mass=float(data.get('mass_kg',.06))
            if position.shape!=(3,) or not np.all(np.isfinite(position)) or np.max(np.abs(position[:2]))>10 or not .4<position[2]<1.5:raise ValueError('Invalid cylinder position')
            shape=data.get('shape','cylinder')
            if shape not in ('cylinder','sphere'):raise ValueError('Supported shapes: cylinder, sphere')
            if shape=='sphere':height=2*radius
            if not .015<=radius<=.06 or not .06<=height<=.2 or not .02<=mass<=.3:raise ValueError('Invalid cylinder dimensions/mass')
            table_top=position[2]-height/2;table=UsdGeom.Cube.Define(stage,'/World/Tabletop/table');table.CreateSizeAttr(1.)
            api=UsdGeom.XformCommonAPI(table);api.SetTranslate(Gf.Vec3d(position[0],position[1],table_top-.025));api.SetScale(Gf.Vec3f(.65,.65,.05));table.CreateDisplayColorAttr([Gf.Vec3f(.20,.29,.34)])
            mat=UsdShade.Material.Get(stage,'/World/Physics_Materials/dg3f_contact');collider(table.GetPrim(),mat,STATE['config'])
            # Retain the original actor path so existing contact consumers work.
            if shape=='sphere':
                obj=UsdGeom.Sphere.Define(stage,'/World/Tabletop/cylinder');obj.CreateRadiusAttr(radius)
                scar=UsdGeom.Sphere.Define(stage,'/World/Tabletop/cylinder/stem_scar');scar.CreateRadiusAttr(.003)
                UsdGeom.XformCommonAPI(scar).SetTranslate(Gf.Vec3d(0.,0.,radius-.0015));scar.CreateDisplayColorAttr([Gf.Vec3f(.22,.11,.025)])
            else:
                obj=UsdGeom.Cylinder.Define(stage,'/World/Tabletop/cylinder');obj.CreateRadiusAttr(radius);obj.CreateHeightAttr(height);obj.CreateAxisAttr('Z')
            obj.CreateDisplayColorAttr([Gf.Vec3f(.95,.30,.025) if shape=='sphere' else Gf.Vec3f(.95,.38,.08)])
            UsdGeom.XformCommonAPI(obj).SetTranslate(Gf.Vec3d(*position));UsdPhysics.RigidBodyAPI.Apply(obj.GetPrim());UsdPhysics.MassAPI.Apply(obj.GetPrim()).CreateMassAttr(mass)
            collider(obj.GetPrim(),mat,STATE['config']);PhysxSchema.PhysxRigidBodyAPI.Apply(obj.GetPrim()).CreateEnableCCDAttr(True)
            report=PhysxSchema.PhysxContactReportAPI.Apply(obj.GetPrim());report.CreateThresholdAttr(0.)
            from omni.physx import get_physx_simulation_interface
            STATE['contact_subscription']=get_physx_simulation_interface().subscribe_contact_report_events(contact_report)
            from isaacsim.core.prims import SingleRigidPrim
            STATE['scene']={'shape':shape,'object_label':'orange_proxy' if shape=='sphere' else 'cylinder','path':str(obj.GetPath()),'initial_position_m':position.tolist(),'radius_m':radius,'height_m':height,'mass_kg':mass,'table_top_z_m':table_top,'probe':None,'created_wall':time.monotonic(),'placement_count':0}
            STATE['scene_ack']={'id':data['id'],'ok':True}
            camera_view(data,[position[0]+1.1,position[1]-1.7,1.7],[position[0]-.20,position[1]+.08,1.04])
            import omni.ui as ui
            window=ui.Workspace.get_window('External Force/Torque Controller')
            if window:window.visible=False
        except Exception as exc:STATE['scene_ack']={'id':data.get('id'),'ok':False,'error':str(exc)}
    fixture=STATE['scene']
    if fixture and time.monotonic()-fixture['created_wall']>.3:
        from isaacsim.core.prims import SingleRigidPrim
        if fixture['probe'] is None:
            fixture['probe']=SingleRigidPrim(fixture['path'],name='tabletop_object_probe');fixture['probe'].initialize()
        pos,q=fixture['probe'].get_world_pose();velocity=fixture['probe'].get_linear_velocity()
        contacts=[v for v in STATE['contacts'].values() if time.monotonic()-v['last_monotonic_s']<.15]
        atomic('/tmp/rby1_tabletop_state.json',{'wall_time_unix':time.time(),'last_request':STATE.get('scene_ack'),'object':{k:v for k,v in fixture.items() if k not in ('probe','created_wall')},'position_m':pos.tolist(),'orientation_wxyz':q.tolist(),'linear_velocity_m_s':velocity.tolist(),'object_attachment':False,'contacts':contacts,'table_robot_contact_reports':STATE['table_contact_reports'],'table_object_contact_reports':STATE['table_object_contact_reports'],'table_contact_monitored_body_count':len(STATE['monitored_bodies']),'table_robot_contacts':[v for v in STATE['table_contacts'].values() if time.monotonic()-v['last_monotonic_s']<.15]})
    elif STATE.get('scene_ack'):atomic('/tmp/rby1_tabletop_state.json',{'wall_time_unix':time.time(),'last_request':STATE['scene_ack']})


def contact_report(headers,data):
    from pxr import PhysicsSchemaTools
    for header in headers:
        actors=[str(PhysicsSchemaTools.intToSdfPath(a)) for a in (header.actor0,header.actor1)]
        update_furniture_contacts(STATE,actors,header.num_contact_data)
        for object_path in actors:
            if object_path not in ('/World/PantryTwoTables/orange','/World/PantryTwoTables/red_can','/World/PantryTwoTables/blue_can','/World/PantryTwoTables/apple','/World/PantrySinkStation/Fruits/apple','/World/PantrySinkStation/Fruits/orange','/World/PantrySinkStation/Fruits/lime'):continue
            other=actors[1] if actors[0]==object_path else actors[0];cache=STATE.setdefault('object_contacts',{}).setdefault(object_path.rsplit('/',1)[-1],{})
            if header.num_contact_data:
                entries=[data[n] for n in range(header.contact_data_offset,header.contact_data_offset+header.num_contact_data)]
                cache[other]={'body':other,'object_path':object_path,'points':int(header.num_contact_data),'impulse_norm_sum_ns':sum(float(np.linalg.norm(np.asarray(c.impulse))) for c in entries),'last_monotonic_s':time.monotonic()}
            else:cache.pop(other,None)
        if '/World/PantryTwoTables/red_can' in actors:
            other=actors[1] if actors[0]=='/World/PantryTwoTables/red_can' else actors[0]
            if header.num_contact_data:
                impulses=[float(np.linalg.norm(np.array(data[n].impulse))) for n in range(header.contact_data_offset,header.contact_data_offset+header.num_contact_data)]
                STATE.setdefault('pantry_contacts',{})[other]={'body':other,'points':int(header.num_contact_data),'impulse_norm_sum_ns':sum(impulses),'positions_world_m':[list(data[n].position) for n in range(header.contact_data_offset,header.contact_data_offset+header.num_contact_data)],'normals_world':[list(data[n].normal) for n in range(header.contact_data_offset,header.contact_data_offset+header.num_contact_data)],'last_monotonic_s':time.monotonic()}
            else:STATE.setdefault('pantry_contacts',{}).pop(other,None)
        hand=next((a for a in actors if '/DG3FB_right/' in a or '/DG3FB_left/' in a),None)
        other=next((a for a in actors if a.startswith(('/World/Pantry/','/World/PantryTwoTables/Collisions/','/World/PantrySinkStation/Basket/','/World/PantrySinkStation/SinkContact/','/World/PantrySinkStation/ShelfD455/','/World/PantryCartStation/WallD455/'))),None)
        if hand and other:
            if header.num_contact_data:STATE.setdefault('pantry_table_contacts',{})[hand]={'hand_body':hand,'environment_body':other,'points':int(header.num_contact_data),'last_monotonic_s':time.monotonic()}
            else:STATE.setdefault('pantry_table_contacts',{}).pop(hand,None)
        if '/World/Tabletop/table' in actors:
            other=actors[1] if actors[0]=='/World/Tabletop/table' else actors[0]
            if other=='/World/Tabletop/cylinder' and header.num_contact_data:STATE['table_object_contact_reports']+=1
            if other.startswith(STATE['robot_path']+'/'):
                if header.num_contact_data:
                    STATE['table_contact_reports']+=1
                    STATE['table_contacts'][other]={'body':other,'points':int(header.num_contact_data),'last_monotonic_s':time.monotonic()}
                else:STATE['table_contacts'].pop(other,None)
        if '/World/Tabletop/cylinder' not in actors:continue
        other=actors[1] if actors[0]=='/World/Tabletop/cylinder' else actors[0]
        if header.num_contact_data==0:
            STATE['contacts'].pop(other,None);continue
        impulses=[float(np.linalg.norm(np.array(data[n].impulse))) for n in range(header.contact_data_offset,header.contact_data_offset+header.num_contact_data)]
        STATE['contacts'][other]={'body':other,'points':int(header.num_contact_data),'impulse_norm_sum_ns':sum(impulses),'positions_world_m':[list(data[n].position) for n in range(header.contact_data_offset,header.contact_data_offset+header.num_contact_data)],'normals_world':[list(data[n].normal) for n in range(header.contact_data_offset,header.contact_data_offset+header.num_contact_data)],'last_monotonic_s':time.monotonic()}


import runpy
FURNITURE_HELPERS=runpy.run_path(str(Path(__file__).parent/'furniture_contacts.py'))
update_furniture_contacts=FURNITURE_HELPERS['update_furniture_contacts'];furniture_contact_payload=FURNITURE_HELPERS['furniture_contact_payload']
FORCE_HELPERS=runpy.run_path(str(Path(__file__).parent/'force_sampling.py'));force_update_due=FORCE_HELPERS['force_update_due'];force_debug_payload=FORCE_HELPERS['force_debug_payload']


def physics_step(robot):
    """Physics-rate bounded fingertip force, with independent position-held spread joints."""
    if not STATE.get('initialized'):return
    if STATE['config'].get('actuation_mode')!='explicit_pd' and not any(tool.get('force_mode_active') for tool in STATE['tools']):return
    from isaacsim.core.utils.types import ArticulationAction
    force_only=STATE['config'].get('actuation_mode')!='explicit_pd'
    key=(tuple((t['side'],t.get('force_grasp_n',0.)) for t in STATE['tools'] if t.get('force_mode_active')),(STATE.get('last_request') or {}).get('id'))
    hz=STATE.setdefault('force_computation_hz',float(os.environ.get('RBY1_GRIP_FORCE_HZ','500')))
    if force_only and not force_update_due(STATE,hz,key):
        for indices,torques in STATE.get('force_cached_actions',[]):robot.set_joint_efforts(torques,joint_indices=indices)
        return
    actions=[]
    q=robot.get_joint_positions(joint_indices=STATE['indices']);dq=robot.get_joint_velocities(joint_indices=STATE['indices'])
    if STATE['config'].get('actuation_mode')=='explicit_pd':
        goal=STATE.get('command_radians',np.array([math.radians(STATE['ready'][name]) for side,name in STATE['pairs']]))
        torque=np.clip(STATE['controller_kp']*(goal-q)-STATE['controller_kd']*dq,-STATE['controller_caps'],STATE['controller_caps'])
        robot.set_joint_efforts(torque,joint_indices=STATE['indices']);STATE['requested_efforts']=torque
        return
    for tool in STATE['tools']:
        if not tool.get('force_mode_active'):continue
        side=tool['side'];measured={name:math.degrees(q[i]) for i,(hand,name) in enumerate(STATE['pairs']) if hand==side};fk=frames(STATE['urdf'],measured)
        cfg=json.loads((DIRECTORY.parent/'tool_frame.json').read_text()) if 'force_pad_local' not in STATE else None
        if cfg:
            neutral=frames(STATE['urdf'],STATE['ready']);STATE['force_pad_local']=[np.linalg.inv(neutral[f'l_dg_{f}_tip'])@np.r_[cfg['reference_fingertip_centers_m'][f-1],1.] for f in (1,2,3)]
        lookup=STATE.setdefault('force_hand_indices',{})
        if side not in lookup:lookup[side]=[STATE['pairs'].index((side,f'j_dg_{f}_{n}')) for f in (1,2,3) for n in (3,4)]
        selected=lookup[side];indices=[int(STATE['indices'][i]) for i in selected]
        torques=hand_kinematics(STATE['urdf']).fingertip_force_torques(fk,STATE['force_pad_local'],measured,tool['force_grasp_n'],dq[selected],STATE['controller_caps'][selected])
        forces=[[-tool['force_grasp_n'],0.,0.],[tool['force_grasp_n']*.5,0.,0.],[tool['force_grasp_n']*.5,0.,0.]]
        robot.set_joint_efforts(torques,joint_indices=indices);actions.append((indices,torques))
        STATE['force_control_debug']=force_debug_payload(side,forces,indices,torques)
    STATE['force_cached_actions']=actions;STATE['force_cache_key']=key
