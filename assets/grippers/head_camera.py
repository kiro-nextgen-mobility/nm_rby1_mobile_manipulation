"""Head-mounted ideal RGB-D sensor; PhysX pose following with Fabric enabled."""
import json,math,time,os
from pathlib import Path
import numpy as np
from pxr import Gf,Usd,UsdGeom,UsdPhysics
import runpy
STREAM=None
CONFIG=Path(__file__).parent/'head_rgbd.json'
STATE={}

def mount(stage,robot_path='/World/RBY1'):
    if not CONFIG.exists():return
    cfg=json.loads(CONFIG.read_text())
    if not cfg.get('enabled'):return
    link=robot_path+'/'+cfg['parent_link']
    if not stage.GetPrimAtPath(link):raise RuntimeError('Head camera parent link missing: '+link)
    # The real D455 asset inherits the head link transform, including head joints.
    visual=link+'/RealSenseD455';v=UsdGeom.Xform.Define(stage,visual)
    v.GetPrim().GetReferences().AddReference(str(Path(__file__).parent/cfg['visual_asset']))
    # The vendor sensor is a free rigid body. As a passive head attachment it
    # must inherit the head, not simulate/fall independently inside its parent.
    for child in Usd.PrimRange(v.GetPrim()):
        if child.HasAPI(UsdPhysics.RigidBodyAPI):child.RemoveAPI(UsdPhysics.RigidBodyAPI)
        if child.HasAPI(UsdPhysics.MassAPI):child.RemoveAPI(UsdPhysics.MassAPI)
        if child.HasAPI(UsdPhysics.CollisionAPI):UsdPhysics.CollisionAPI(child).CreateCollisionEnabledAttr(False)
    angle=math.radians(cfg['downward_pitch_deg']);c,s=math.cos(angle),math.sin(angle)
    mount=np.eye(4);mount[:3,:3]=[[c,0,s],[0,1,0],[-s,0,c]];mount[:3,3]=cfg['offset_m']
    v.MakeMatrixXform().Set(Gf.Matrix4d(mount.T.tolist()))
    # A small passive mount fills the gap between the head and housing.
    bracket=UsdGeom.Cube.Define(stage,link+'/D455Bracket');bracket.CreateSizeAttr(1.);bracket.CreateDisplayColorAttr([Gf.Vec3f(.12,.12,.13)])
    api=UsdGeom.XformCommonAPI(bracket);api.SetTranslate(Gf.Vec3d(.035,0,.022));api.SetScale(Gf.Vec3f(.012,.025,.025))
    native=stage.GetPrimAtPath(visual+'/'+cfg['native_camera'])
    if not native:raise RuntimeError('Native D455 color camera missing')
    relative,_=UsdGeom.XformCache(0).ComputeRelativeTransform(native,stage.GetPrimAtPath(visual))
    rotation=np.array(relative).T
    # Fabric can leave USD rigid-body parents stale for render products. A render
    # proxy mirrors the native camera from measured head poses; no independent rig.
    root='/World/ResearchSensors/HeadRGBD';xf=UsdGeom.Xform.Define(stage,root);xf.SetResetXformStack(True);op=xf.MakeMatrixXform()
    cam=UsdGeom.Camera.Define(stage,root+'/Camera');source=UsdGeom.Camera(native)
    for getter,creator in [('GetHorizontalApertureAttr','CreateHorizontalApertureAttr'),('GetVerticalApertureAttr','CreateVerticalApertureAttr'),('GetFocalLengthAttr','CreateFocalLengthAttr')]:
        getattr(cam,creator)().Set(getattr(source,getter)().Get())
    cam.CreateClippingRangeAttr(Gf.Vec2f(*cfg['clipping_range_m']))
    UsdGeom.Xformable(cam).MakeMatrixXform().Set(Gf.Matrix4d(rotation.T.tolist()))
    STATE.update(config=cfg,link=link,root=root,camera_path=str(cam.GetPath()),native_camera_path=str(native.GetPath()),visual_path=visual,mount_local=mount,op=op,rotation=rotation,sensor=None,probe=None,last_publish=0.,view_selected=False)

def reset():
    STATE['probe']=None

def update(stage,allow_default_view=False):
    global STREAM
    if not STATE or not STATE['config'].get('stream_enabled',True):return
    from isaacsim.core.utils.rotations import quat_to_rot_matrix
    if STATE['probe'] is None:
        from isaacsim.core.prims import SingleRigidPrim
        STATE['probe']=SingleRigidPrim(STATE['link'],name='head_camera_pose');STATE['probe'].initialize()
    pos,quat=STATE['probe'].get_world_pose();head=np.eye(4);head[:3,:3]=quat_to_rot_matrix(quat);head[:3,3]=pos
    mount=STATE['mount_local'];world=head@mount
    STATE['op'].Set(Gf.Matrix4d(world.T.tolist()))
    if STATE['sensor'] is None:
        from isaacsim.core.utils.extensions import enable_extension
        enable_extension('isaacsim.sensors.experimental.rtx')
        from isaacsim.sensors.experimental.rtx import RtxCamera,CameraSensor
        camera=RtxCamera(STATE['camera_path'],tick_rate=STATE['config']['tick_rate_hz'],reset_xform_op_properties=False)
        w,h=STATE['config']['resolution_wh']
        STATE['sensor']=CameraSensor(camera,resolution=(h,w),annotators=['rgb','distance_to_image_plane'])
        STREAM=runpy.run_path(str(Path(__file__).parent/'head_camera_stream.py'));STREAM['initialize'](STATE['sensor'])
        # Authoring wrappers may update transforms; restore our explicit optical axes.
        UsdGeom.Xformable(stage.GetPrimAtPath(STATE['camera_path'])).MakeMatrixXform().Set(Gf.Matrix4d(STATE['rotation'].T.tolist()))
    request=Path('/tmp/rby1_head_camera_view.json')
    view=None
    if request.exists():
        view=json.loads(request.read_text())['view'];request.unlink()
        STATE['requested_view']=view;STATE['view_capture_at']=time.monotonic()+2.
        if view not in ('robot','overview','mount'):raise ValueError('Unknown camera view')
    if view or (allow_default_view and not STATE['view_selected'] and STATE['config']['default_robot_view']):
        from omni.kit.viewport.utility import get_active_viewport
        get_active_viewport().camera_path=STATE['camera_path'] if view not in ('overview','mount') else '/OmniverseKit_Persp'
        if view=='mount':
            from isaacsim.core.utils.viewports import set_camera_view
            eye=(head@np.array([.45,-.4,.20,1.]))[:3];target=(head@np.array([.04,0,.02,1.]))[:3]
            set_camera_view(eye=eye,target=target,camera_prim_path='/OmniverseKit_Persp')
        STATE['view_selected']=True
    now=time.monotonic()
    if STATE.get('view_capture_at') and now>STATE['view_capture_at']:
        from omni.kit.viewport.utility import get_active_viewport,capture_viewport_to_file
        capture_viewport_to_file(get_active_viewport(),'/tmp/rby1_d455_mount.png');STATE['view_capture_at']=None
    from isaacsim.core.simulation_manager import SimulationManager
    camera_world=np.array(UsdGeom.Xformable(stage.GetPrimAtPath(STATE['camera_path'])).ComputeLocalToWorldTransform(0)).T
    cam=UsdGeom.Camera(stage.GetPrimAtPath(STATE['camera_path']));w,h=STATE['config']['resolution_wh']
    fx=w*cam.GetFocalLengthAttr().Get()/cam.GetHorizontalApertureAttr().Get();fy=h*cam.GetFocalLengthAttr().Get()/cam.GetVerticalApertureAttr().Get()
    frame=STREAM['process'](STATE['sensor'],STATE['config'],{'pose_sim_time_s':SimulationManager.get_simulation_time(),'world_from_camera_usd':camera_world.tolist(),'intrinsics':[[fx,0,w/2],[0,fy,h/2],[0,0,1]]})
    if frame is None:return
    rgb,depth,frame_meta=frame
    if now-STATE['last_publish']<.5:return
    STATE['last_publish']=now
    valid=np.isfinite(depth)&(depth>0)&(depth<STATE['config']['clipping_range_m'][1])
    out=Path('/tmp/rby1_head_rgbd');out.mkdir(exist_ok=True)
    camera_world=np.array(UsdGeom.Xformable(stage.GetPrimAtPath(STATE['camera_path'])).ComputeLocalToWorldTransform(0)).T;cam=UsdGeom.Camera(stage.GetPrimAtPath(STATE['camera_path']));w,h=STATE['config']['resolution_wh'];fx=w*cam.GetFocalLengthAttr().Get()/cam.GetHorizontalApertureAttr().Get();fy=h*cam.GetFocalLengthAttr().Get()/cam.GetVerticalApertureAttr().Get()
    report={'wall_time_unix':time.time(),'frame':frame_meta,'shm_path':'/dev/shm/rby1_head_rgbd_v1','camera_path':STATE['camera_path'],'parent_link':STATE['link'],'native_camera_path':STATE['native_camera_path'],'visual_path':STATE['visual_path'],'head_to_native_camera':(mount@STATE['rotation']).tolist(),'mount_local':mount.tolist(),'resolution_wh':[w,h],'tick_rate_hz':STATE['config']['tick_rate_hz'],'rgb_shape':list(rgb.shape),'depth_shape':list(depth.shape),'valid_depth_fraction':float(valid.mean()),'depth_range_m':[float(depth[valid].min()),float(depth[valid].max())] if valid.any() else None,'world_from_camera_usd':camera_world.tolist(),'intrinsics':[[fx,0,w/2],[0,fy,h/2],[0,0,1]],'camera_axes':'USD: +X right, +Y up, -Z forward; depth is distance to image plane in metres','pose_source':'PhysX head pose sampled at publication; not yet hardware timestamp synchronized','head_world':head.tolist(),'mount_world':world.tolist(),'native_sensor_body_has_rigidbody':stage.GetPrimAtPath(STATE['visual_path']+'/RSD455').HasAPI(UsdPhysics.RigidBodyAPI),'robot_selection_root_world':np.array(UsdGeom.Xformable(stage.GetPrimAtPath('/World/RBY1')).ComputeLocalToWorldTransform(0)).T.tolist(),'ideal_simulation':True}
    p=out/'state.json';p.with_suffix('.tmp').write_text(json.dumps(report));os.replace(p.with_suffix('.tmp'),p)
