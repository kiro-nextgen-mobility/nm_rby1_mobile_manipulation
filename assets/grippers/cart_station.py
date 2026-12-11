"""Open native cart collisions and its wall-fixed camera. No robot commands."""
import json,os,runpy,time
from pathlib import Path
import numpy as np
from pxr import Gf,UsdGeom,UsdPhysics,UsdShade
ASSETS=Path(__file__).parent.parent/'research_environment/pantry/cart_station'
STATE={}

def mount(stage):
    if not (ASSETS/'config.json').exists():return
    cfg=json.loads((ASSETS/'config.json').read_text())
    if not cfg.get('enabled'):return
    root=stage.DefinePrim(cfg['root'],'Xform');root.GetReferences().AddReference(str(ASSETS/'station.usd'));stage.Load(cfg['root'])
    UsdPhysics.CollisionAPI(stage.GetPrimAtPath(cfg['disabled_envelope'])).CreateCollisionEnabledAttr(False)
    native=stage.GetPrimAtPath(cfg['native_mesh'])
    UsdPhysics.CollisionAPI.Apply(native).CreateCollisionEnabledAttr(True)
    UsdPhysics.MeshCollisionAPI.Apply(native).CreateApproximationAttr('none')
    mat=UsdShade.Material.Define(stage,cfg['root']+'/ContactMaterial')
    physics=UsdPhysics.MaterialAPI.Apply(mat.GetPrim());physics.CreateStaticFrictionAttr(.9);physics.CreateDynamicFrictionAttr(.7);physics.CreateRestitutionAttr(.02)
    UsdShade.MaterialBindingAPI.Apply(native).Bind(mat,UsdShade.Tokens.strongerThanDescendants,'physics')

def update(stage):
    if not STATE:
        if not (ASSETS/'config.json').exists():return
        cfg=json.loads((ASSETS/'config.json').read_text())
        if not cfg.get('enabled'):return
        from isaacsim.sensors.experimental.rtx import RtxCamera,CameraSensor
        cam=RtxCamera(cfg['camera']['path'],tick_rate=cfg['camera']['requested_rate_hz'],reset_xform_op_properties=False)
        w,h=cfg['camera']['resolution_wh'];sensor=CameraSensor(cam,resolution=(h,w),annotators=['rgb','distance_to_image_plane'])
        pose=np.eye(4);pose[:3,3]=cfg['camera']['position_world_m']
        UsdGeom.Xformable(stage.GetPrimAtPath(cfg['camera']['path'])).MakeMatrixXform().Set(Gf.Matrix4d(pose.T.tolist()))
        stream=runpy.run_path(str(Path(__file__).parent/'table_camera_stream.py'));stream['initialize'](sensor,4,stream_path=cfg['camera']['transport_path'])
        STATE.update(config=cfg,sensor=sensor,pose=pose.tolist(),stream=stream,count=0,last_report=0.)
    cfg=STATE['config'];w,h=cfg['camera']['resolution_wh'];c=UsdGeom.Camera(stage.GetPrimAtPath(cfg['camera']['path']))
    fx=w*c.GetFocalLengthAttr().Get()/c.GetHorizontalApertureAttr().Get();fy=h*c.GetFocalLengthAttr().Get()/c.GetVerticalApertureAttr().Get()
    meta=dict(camera_id='cart',camera_path=cfg['camera']['path'],world_from_camera_usd=STATE['pose'],resolution_wh=[w,h],intrinsics=[[fx,0,w/2],[0,fy,h/2],[0,0,1]],requested_rate_hz=cfg['camera']['requested_rate_hz'],depth_model='Ideal RGB-aligned simulation depth')
    frame=STATE['stream']['process'](STATE['sensor'],meta)
    if frame is not None:STATE['count']+=1
    if time.monotonic()-STATE['last_report']<1:return
    STATE['last_report']=time.monotonic()
    report=dict(wall_time_unix=time.time(),camera=meta,published_frames=STATE['count'],native_collision='static_triangle_mesh',conservative_envelope_enabled=False,robot_commands_enabled=False)
    p=Path('/dev/shm/rby1_cart_station_state.json');tmp=p.with_suffix('.tmp');tmp.write_text(json.dumps(report));os.replace(tmp,p)
