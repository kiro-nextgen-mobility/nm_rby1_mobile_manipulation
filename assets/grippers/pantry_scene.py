"""Separate pantry scene runtime. No robot goals or SDK commands."""
import json,time,os
from pathlib import Path
import numpy as np
from pxr import UsdGeom,Sdf,UsdPhysics
ASSETS=Path(__file__).parent.parent/'research_environment/pantry'
STATE_PATH='/tmp/rby1_pantry_state.json'
FIXTURE=None
FIXTURE_COMMAND=None
REPORT=None
START=0.
CAPTURED=False
PHOTO_INDEX=0
PHOTO_TIME=0.
PHOTO_SHOT=False
PHOTO_DONE=False
SCENARIO_BODY=None
SCENARIO_BLUE_BODY=None
SCENARIO_CAPTURED=False
TWO_TABLE_BODIES={}
TABLE_CAMERA=None
OCCUPANCY=None
FROZEN_MARKER=None
DEMO_VIEW=None
SINK_STATION=None
CART_STATION=None

def mount_sink_station(stage):
    if not (ASSETS/'sink_station/config.json').exists():return
    import runpy
    runpy.run_path(str(Path(__file__).parent/'sink_station.py'))['mount'](stage)

def mount_cart_station(stage):
    if not (ASSETS/'cart_station/config.json').exists():return
    import runpy
    runpy.run_path(str(Path(__file__).parent/'cart_station.py'))['mount'](stage)

def mount(stage):
    two=ASSETS/'two_table_objects.json'
    if two.exists() and json.loads(two.read_text()).get('enabled'):
        obj=stage.DefinePrim('/World/PantryTwoTables','Xform');obj.GetReferences().AddReference(str(ASSETS/json.loads(two.read_text()).get('asset_file','two_table_objects.usd')));stage.Load('/World/PantryTwoTables')
        root=stage.DefinePrim('/World/Pantry','Xform');root.GetReferences().AddReference(str(ASSETS/'scene.usd'),Sdf.Path('/World/Pantry'));stage.Load('/World/Pantry');mount_sink_station(stage);mount_cart_station(stage);return
    scenario=ASSETS/'scenario1.json'
    if scenario.exists() and json.loads(scenario.read_text()).get('enabled'):
        obj=stage.DefinePrim('/World/PantryScenario1','Xform');obj.GetReferences().AddReference(str(ASSETS/'scenario1.usd'),Sdf.Path('/World/PantryScenario1'));stage.Load('/World/PantryScenario1')
    root=stage.DefinePrim('/World/Pantry','Xform');root.GetReferences().AddReference(str(ASSETS/'scene.usd'),Sdf.Path('/World/Pantry'));stage.Load('/World/Pantry')
    mount_sink_station(stage)
    mount_cart_station(stage)
    for path in ('/World/Targets','/World/PickPlace','/World/PreGraspDemo','/World/PlanningObstacles'):
        if stage.GetPrimAtPath(path):stage.RemovePrim(path)
    floor=stage.GetPrimAtPath('/World/defaultGroundPlane')
    if floor:UsdGeom.Imageable(floor).MakeInvisible()

def initialize_fixture(stage):
    """Activate live PhysX drives once, without issuing a door-angle command."""
    global FIXTURE
    if FIXTURE is not None:return
    path='/World/Pantry/Furnishings/lightwheel_Refrigerator031'
    if not stage.GetPrimAtPath(path):return
    from isaacsim.core.prims import SingleArticulation
    fixture=SingleArticulation(path,name='pantry_fridge_control')
    fixture.initialize()
    names=fixture.dof_names
    fixture.get_articulation_controller().set_gains(
        kps=np.array([200. if 'door_joint' in n else 1000. for n in names]),
        kds=np.array([30. if 'door_joint' in n else 100. for n in names]))
    FIXTURE=fixture
    REPORT['fixture_initialization']={'ready':True,'joint_names':list(names),
        'door_stiffness':200.,'door_damping':30.,
        'drawer_stiffness':1000.,'drawer_damping':100.,
        'angle_command_sent':False}


SETTLING_LAST=-1.
LIVE_PREGRASP=None

STATIC_POLL_LAST=0.

def update(stage):
    global SINK_STATION,CART_STATION
    global STATIC_POLL_LAST
    global REPORT,START,CAPTURED,FIXTURE,FIXTURE_COMMAND,TABLE_CAMERA,OCCUPANCY,FROZEN_MARKER,DEMO_VIEW
    global LIVE_PREGRASP
    # During a frozen-target task, scene/camera metadata needs 25 wall Hz.
    # Physics, finger force, native contact events and robot pose feedback run
    # in their existing independent hooks; none is gated here.
    now=time.monotonic();interval=0.
    try:
        policy=json.loads(Path('/dev/shm/rby1_rgbd_render_policy.json').read_text())
        requested=policy.get('scene_poll_interval_wall_s',0.)
        if policy.get('active_camera_ids')==[] and policy.get('expires_wall_time_unix',0.)>time.time() and isinstance(requested,(int,float)) and 0.<requested<=.04:interval=float(requested)
    except (OSError,ValueError,TypeError):pass
    if interval and now-update.__dict__.get('last_poll',-1e9)<interval:return
    update.__dict__['last_poll']=now
    if LIVE_PREGRASP is None:
        import runpy
        LIVE_PREGRASP=runpy.run_path(str(Path(__file__).parent/'live_pregrasp_marker.py'))
    LIVE_PREGRASP['update'](stage)
    if FROZEN_MARKER is None:
        import runpy
        FROZEN_MARKER=runpy.run_path(str(Path(__file__).parent/'frozen_topdown_marker.py'))
    FROZEN_MARKER['update'](stage)
    if OCCUPANCY is None:
        import runpy
        OCCUPANCY=runpy.run_path(str(Path(__file__).parent/'pantry_occupancy.py'))
    OCCUPANCY['update'](stage)
    if TABLE_CAMERA is None:
        import runpy
        TABLE_CAMERA=[runpy.run_path(str(Path(__file__).parent/'table_camera.py'),init_globals={'CAMERA_CONFIG':{'table_id':1,'center_xy_m':[5.3,2.05],'yaw_deg':0}}),
                      runpy.run_path(str(Path(__file__).parent/'table_camera.py'),init_globals={'CAMERA_CONFIG':{'table_id':2,'center_xy_m':[1.3,1.6],'yaw_deg':90}})]
    for camera in TABLE_CAMERA:camera['update'](stage)
    if (ASSETS/'sink_station/config.json').exists():
        if SINK_STATION is None:
            import runpy
            SINK_STATION=runpy.run_path(str(Path(__file__).parent/'sink_station.py'))
        SINK_STATION['update'](stage)
    if (ASSETS/'cart_station/config.json').exists():
        if CART_STATION is None:
            import runpy
            CART_STATION=runpy.run_path(str(Path(__file__).parent/'cart_station.py'))
        CART_STATION['update'](stage)
    if REPORT is None:REPORT=json.loads((ASSETS/'manifest.json').read_text());START=time.monotonic()
    if SINK_STATION is not None and 'sink_station' not in REPORT:
        manifest=json.loads((ASSETS/'sink_station/manifest.json').read_text())
        replaced=SINK_STATION['REPLACED_COLLIDERS']
        REPORT['obstacles']=[o for o in REPORT['obstacles'] if o['prim_path'] not in replaced]
        REPORT['obstacles'].extend(manifest['obstacles'])
        REPORT['sink_station']={'root':manifest['config']['root'],'grasp_verified':False}
    initialize_fixture(stage)
    if FIXTURE is not None:
        REPORT['fixture_joint_positions']=dict(zip(FIXTURE.dof_names,map(float,FIXTURE.get_joint_positions())))
    request=Path('/tmp/rby1_fixture_request.json')
    if request.exists():
        data=json.loads(request.read_text());joint=data['joint'];target=float(data['target_deg'])
        if joint not in ('fridge_door_joint','freezer_door_joint') or not 0<=target<=90:raise ValueError('Invalid fixture command')
        from isaacsim.core.utils.types import ArticulationAction
        from pxr import UsdPhysics
        names=FIXTURE.dof_names;index=names.index(joint)
        link='Refrigerator031_fridge_door' if joint=='fridge_door_joint' else 'Refrigerator031_freezer_door'
        prim=stage.GetPrimAtPath('/World/Pantry/Furnishings/lightwheel_Refrigerator031/'+link+'/'+joint)
        UsdPhysics.DriveAPI.Get(prim,'angular').GetTargetPositionAttr().Set(target)
        q=FIXTURE.get_joint_positions().copy();q[index]=np.deg2rad(target);FIXTURE.apply_action(ArticulationAction(joint_positions=q))
        FIXTURE_COMMAND={'id':data['id'],'joint':joint,'target_deg':target,'index':index,'captured':False}
        request.unlink()
    if FIXTURE_COMMAND is not None:
        q=FIXTURE.get_joint_positions();command=dict(FIXTURE_COMMAND);command['measured_deg']=float(np.rad2deg(q[command['index']]))
        command['error_deg']=abs(command['target_deg']-command['measured_deg'])
        base,orientation=FIXTURE.get_world_pose();command['base_position_m']=np.asarray(base).tolist();command['base_orientation_wxyz']=np.asarray(orientation).tolist();REPORT['fixture_command']=command
        if command['error_deg']<1. and not FIXTURE_COMMAND['captured']:
            from omni.kit.viewport.utility import get_active_viewport,capture_viewport_to_file
            capture_viewport_to_file(get_active_viewport(),'/tmp/rby1_fridge_live.png');FIXTURE_COMMAND['captured']=True
    goal=stage.GetPrimAtPath('/World/Targets')
    if goal:UsdGeom.Imageable(goal).MakeInvisible()
    # Static furniture metadata need not query every USD transform at 100 Hz.
    # Cameras, dynamic objects and hand/contact telemetry retain their own cadence.
    if time.monotonic()-STATIC_POLL_LAST>=.1:
        STATIC_POLL_LAST=time.monotonic()
        for o in REPORT['obstacles']:
            p=stage.GetPrimAtPath(o['prim_path']);t=np.array(UsdGeom.Xformable(p).ComputeLocalToWorldTransform(0)).T;s=np.linalg.norm(t[:3,:3],axis=0);t[:3,:3]/=s;o.update(world_pose=t.tolist(),size_m=s.tolist())
    if 'lighting' not in REPORT:
        from omni.kit.viewport.menubar.lighting.actions import _set_lighting_mode
        ok,mode,_=_set_lighting_mode(-1)
        if ok:REPORT['lighting']=mode
    # Measure dynamic objects in this update before stamping/publishing them.
    # Publishing first labels the preceding update's poses with a new time.
    update_scenario(stage)
    from isaacsim.core.api import World
    REPORT['simulation_time_s']=float(World.instance().current_time)
    REPORT['wall_time_unix']=time.time();p=Path(STATE_PATH);payload=json.dumps(REPORT);p.with_suffix('.tmp').write_text(payload);os.replace(p.with_suffix('.tmp'),p)
    shared=Path('/dev/shm')/p.name;shared.with_suffix('.tmp').write_text(payload);os.replace(shared.with_suffix('.tmp'),shared)
    if not CAPTURED:
        from isaacsim.core.utils.viewports import set_camera_view
        set_photo_architecture(stage,False)
        c=REPORT['layout']['camera'];set_camera_view(eye=np.array(c['eye_m']),target=np.array(c['target_m']),camera_prim_path='/OmniverseKit_Persp')
        if time.monotonic()-START>12:
            from omni.kit.viewport.utility import get_active_viewport,capture_viewport_to_file
            capture_viewport_to_file(get_active_viewport(),'/tmp/rby1_pantry.png');CAPTURED=True
    capture_photo_views(stage)
    # Optional render-only view requests run after the existing startup tour.
    if CAPTURED and PHOTO_DONE:
        if DEMO_VIEW is None:
            import runpy
            DEMO_VIEW=runpy.run_path(str(Path(__file__).parent/'demo_view.py'))
        DEMO_VIEW['update'](stage)


def capture_photo_views(stage):
    global PHOTO_INDEX,PHOTO_TIME,PHOTO_SHOT,PHOTO_DONE
    views=list(REPORT['layout'].get('camera_views',{}).items())
    if not CAPTURED or not views or PHOTO_DONE:return
    from isaacsim.core.utils.viewports import set_camera_view
    from omni.kit.viewport.utility import get_active_viewport,capture_viewport_to_file
    now=time.monotonic()
    if PHOTO_INDEX>=len(views):
        set_photo_architecture(stage,False)
        c=REPORT['layout']['camera'];set_camera_view(eye=np.array(c['eye_m']),target=np.array(c['target_m']),camera_prim_path='/OmniverseKit_Persp');UsdGeom.Camera(stage.GetPrimAtPath('/OmniverseKit_Persp')).GetFocalLengthAttr().Set(24.);PHOTO_DONE=True;return
    name,c=views[PHOTO_INDEX]
    if PHOTO_TIME==0.:
        set_photo_architecture(stage,True)
        set_camera_view(eye=np.array(c['eye_m']),target=np.array(c['target_m']),camera_prim_path='/OmniverseKit_Persp');UsdGeom.Camera(stage.GetPrimAtPath('/OmniverseKit_Persp')).GetFocalLengthAttr().Set(18.);PHOTO_TIME=now
    elif now-PHOTO_TIME>2. and not PHOTO_SHOT:
        capture_viewport_to_file(get_active_viewport(),'/tmp/rby1_pantry_'+name+'.png');PHOTO_SHOT=True
    elif now-PHOTO_TIME>3.:
        PHOTO_INDEX+=1;PHOTO_TIME=0.;PHOTO_SHOT=False


def set_photo_architecture(stage,interior):
    if REPORT['layout'].get('layout_style')!='real_pantry_photos':return
    from omni.kit.viewport.menubar.lighting.actions import _set_lighting_mode
    _set_lighting_mode(-1)
    for prim in stage.Traverse():
        path=str(prim.GetPath())
        if path=='/World/Pantry/Walls/Kitchen' or path.startswith('/World/Pantry/Walls/WoodJoint'):
            UsdGeom.Imageable(prim).MakeVisible()
        if path.startswith('/World/Pantry/Lights/CeilingFill'):
            UsdGeom.Imageable(prim).MakeVisible()
        if path=='/World/Pantry/Ceiling':
            image=UsdGeom.Imageable(prim)
            if interior:image.MakeVisible()
            else:image.MakeInvisible()


def update_scenario(stage):
    global SCENARIO_BODY,SCENARIO_CAPTURED,SCENARIO_BLUE_BODY,PHOTO_DONE,SETTLING_LAST
    two=ASSETS/'two_table_objects.json'
    if two.exists() and json.loads(two.read_text()).get('enabled'):
        manifest=json.loads((ASSETS/'two_table_manifest.json').read_text())
        if 'two_tables' not in REPORT:
            REPORT['obstacles'].extend(manifest['obstacles']);REPORT['two_tables']={'objects':manifest['objects'],'pick_place_verified':False}
        dynamics_request=Path('/tmp/rby1_can_dynamics_request.json')
        if dynamics_request.exists() and 'red_can' in TWO_TABLE_BODIES:
            request=json.loads(dynamics_request.read_text());body=TWO_TABLE_BODIES['red_can'];dynamic=bool(request['dynamic'])
            UsdPhysics.RigidBodyAPI(stage.GetPrimAtPath('/World/PantryTwoTables/red_can')).CreateKinematicEnabledAttr(not dynamic)
            body.set_linear_velocity(np.zeros(3));body.set_angular_velocity(np.zeros(3));REPORT['can_dynamics']={'id':request.get('id'),'dynamic':dynamic,'wall_time_unix':time.time()};dynamics_request.unlink()
        for o in REPORT['two_tables']['objects']:
            if o['dynamic']:
                if o['id'] not in TWO_TABLE_BODIES:
                    from isaacsim.core.prims import SingleRigidPrim
                    body=SingleRigidPrim(o['prim_path'],name='two_tables_'+o['id']);body.initialize();TWO_TABLE_BODIES[o['id']]=body
                pos,quat=TWO_TABLE_BODIES[o['id']].get_world_pose();o['position_world_m']=np.asarray(pos).tolist();o['orientation_wxyz']=np.asarray(quat).tolist();o['linear_velocity_m_s']=np.asarray(TWO_TABLE_BODIES[o['id']].get_linear_velocity()).tolist();o['kinematic_enabled']=bool(UsdPhysics.RigidBodyAPI(stage.GetPrimAtPath(o['prim_path'])).GetKinematicEnabledAttr().Get())
        import omni.timeline
        simulation_time=float(omni.timeline.get_timeline_interface().get_current_time())
        if simulation_time<30. and simulation_time-SETTLING_LAST>=.05:
            SETTLING_LAST=simulation_time
            can=next(o for o in REPORT['two_tables']['objects'] if o['id']=='red_can')
            sample={'simulation_time_s':simulation_time,'wall_time_unix':time.time(),'position_world_m':can['position_world_m'],'orientation_wxyz':can['orientation_wxyz'],'linear_velocity_m_s':can['linear_velocity_m_s'],'kinematic_enabled':can['kinematic_enabled']}
            with Path('/tmp/rby1_can_initial_contact.jsonl').open('a') as trace:trace.write(json.dumps(sample)+'\n')
        view=Path('/tmp/rby1_two_table_view')
        if view.exists():
            view.unlink()
            PHOTO_DONE=True;set_photo_architecture(stage,False)
            from isaacsim.core.utils.viewports import set_camera_view
            from omni.kit.viewport.utility import get_active_viewport
            set_camera_view(eye=np.array([6.5,-4.,4.]),target=np.array([3.25,1.4,.7]),camera_prim_path='/OmniverseKit_Persp')
            UsdGeom.Camera(stage.GetPrimAtPath('/OmniverseKit_Persp')).GetFocalLengthAttr().Set(24.)
            get_active_viewport().camera_path='/OmniverseKit_Persp';REPORT['two_tables']['capture_at']=time.monotonic()+2.
        if REPORT['two_tables'].get('capture_at') and time.monotonic()>REPORT['two_tables']['capture_at']:
            from omni.kit.viewport.utility import get_active_viewport,capture_viewport_to_file
            capture_viewport_to_file(get_active_viewport(),'/tmp/rby1_two_tables.png');REPORT['two_tables']['capture_at']=None
        return
    config=ASSETS/'scenario1.json'
    if not config.exists() or not json.loads(config.read_text()).get('enabled'):return
    if SCENARIO_BODY is None:
        from isaacsim.core.prims import SingleRigidPrim
        SCENARIO_BODY=SingleRigidPrim('/World/PantryScenario1/CanBody',name='scenario1_can');SCENARIO_BODY.initialize()
        manifest=json.loads((ASSETS/'scenario1_manifest.json').read_text())
        REPORT['obstacles'].extend(manifest['obstacles'])
        REPORT['scenario1']={'can_dynamic':True,'object_attachment':False,'pick_place_verified':False}
    if stage.GetPrimAtPath('/World/PantryScenario1/BlueCanBody'):
        if SCENARIO_BLUE_BODY is None:
            from isaacsim.core.prims import SingleRigidPrim
            SCENARIO_BLUE_BODY=SingleRigidPrim('/World/PantryScenario1/BlueCanBody',name='scenario1_blue_can');SCENARIO_BLUE_BODY.initialize()
        blue_position,blue_orientation=SCENARIO_BLUE_BODY.get_world_pose()
        REPORT['scenario1']['blue_can_position_m']=np.asarray(blue_position).tolist()
    position,orientation=SCENARIO_BODY.get_world_pose()
    request=Path('/tmp/rby1_pantry_can_request.json')
    if request.exists():
        data=json.loads(request.read_text());target=np.asarray(data['position_m'],dtype=float)
        if target.shape!=(3,) or not np.all(np.isfinite(target)) or not (4.8<=target[0]<=5.3 and 1.30<=target[1]<=1.65 and .79<=target[2]<=.85):
            REPORT['scenario1']['can_test_request']={'id':data.get('id'),'ok':False,'reason':'Outside bounded table1 can test region'}
        else:
            SCENARIO_BODY.set_world_pose(position=target,orientation=orientation)
            SCENARIO_BODY.set_linear_velocity(np.zeros(3));SCENARIO_BODY.set_angular_velocity(np.zeros(3))
            position,orientation=SCENARIO_BODY.get_world_pose()
            REPORT['scenario1']['can_test_request']={'id':data.get('id'),'ok':True,'position_m':target.tolist()}
        request.unlink()
    REPORT['scenario1'].update(can_position_m=np.asarray(position).tolist(),can_orientation_wxyz=np.asarray(orientation).tolist(),can_linear_velocity_m_s=np.asarray(SCENARIO_BODY.get_linear_velocity()).tolist())
    if PHOTO_DONE and not SCENARIO_CAPTURED:
        from isaacsim.core.utils.viewports import set_camera_view
        set_camera_view(eye=np.array([7.,-2.8,3.2]),target=np.array([4.85,.65,.8]),camera_prim_path='/OmniverseKit_Persp')
        UsdGeom.Camera(stage.GetPrimAtPath('/OmniverseKit_Persp')).GetFocalLengthAttr().Set(24.)
        SCENARIO_CAPTURED=True
    if SCENARIO_CAPTURED and time.monotonic()-START>35 and not REPORT['scenario1'].get('screenshot'):
        from omni.kit.viewport.utility import get_active_viewport,capture_viewport_to_file
        capture_viewport_to_file(get_active_viewport(),'/tmp/rby1_pantry_scenario1.png');REPORT['scenario1']['screenshot']='/tmp/rby1_pantry_scenario1.png'
