"""Configurable fixed clamp-arm D455; independent per-table RGB-D output."""
import time,json
from pathlib import Path
import numpy as np
from pxr import Usd,UsdGeom,UsdPhysics,Gf
STATE={}
STREAM=None
import runpy
import os
from concurrent.futures import ThreadPoolExecutor
WRITER=ThreadPoolExecutor(max_workers=1,thread_name_prefix='table-rgbd-writer')
PENDING=None

def write_frame(out,rgb,depth,metadata,trial):
    from PIL import Image
    t0=time.perf_counter();out.mkdir(exist_ok=True)
    Image.fromarray(rgb).save(out/'rgb.tmp.png')
    with (out/'depth.tmp.npy').open('wb') as f:np.save(f,depth)
    os.replace(out/'rgb.tmp.png',out/'rgb.png');os.replace(out/'depth.tmp.npy',out/'depth_m.npy')
    (out/'state.tmp.json').write_text(json.dumps(metadata));os.replace(out/'state.tmp.json',out/'state.json')
    if trial:
        import shutil
        dest=Path('/tmp/rby1_table_camera_trials')/trial['id'];dest.mkdir(parents=True,exist_ok=True)
        for name in ('rgb.png','depth_m.npy','state.json'):shutil.copy2(out/name,dest/name)
    return time.perf_counter()-t0

CONFIG=globals().get('CAMERA_CONFIG',{})
TABLE_ID=int(CONFIG.get('table_id',1))
ROOT=f'/World/ResearchSensors/Table{TABLE_ID}D455'
ANGLE=np.deg2rad(CONFIG.get('yaw_deg',0.))
ROT=np.array([[np.cos(ANGLE),-np.sin(ANGLE),0],[np.sin(ANGLE),np.cos(ANGLE),0],[0,0,1]])
CENTER=np.array(CONFIG.get('center_xy_m',[5.3,1.65]))
def point(p):
    p=np.asarray(p,dtype=float).copy();p[:2]-=[5.3,1.65];p=ROT@p;p[:2]+=CENTER;return p
def camera_pose(height):
    pose=np.eye(4);pose[:3,:3]=ROT;pose[:3,3]=point([5.3,1.65,.75+height]);return pose
HEIGHT=1.1  # metres above the 0.75m tabletop; selected by coverage/pixel sweep
def mount(stage):
    def bar(name,a,b,width):
        a=point(a);b=point(b);d=b-a
        g=UsdGeom.Cylinder.Define(stage,ROOT+'/'+name);g.CreateRadiusAttr(width);g.CreateHeightAttr(float(np.linalg.norm(d)));g.CreateDisplayColorAttr([Gf.Vec3f(.035,.04,.045)])
        api=UsdGeom.XformCommonAPI(g);api.SetTranslate(Gf.Vec3d(*((a+b)/2)))
        q=Gf.Rotation(Gf.Vec3d(0,0,1),Gf.Vec3d(*d).GetNormalized()).GetQuat();UsdGeom.Xformable(g).AddOrientOp().Set(Gf.Quatf(q))
        UsdPhysics.CollisionAPI.Apply(g.GetPrim())
    UsdGeom.Xform.Define(stage,ROOT)
    clamp=UsdGeom.Cube.Define(stage,ROOT+'/Clamp');clamp.CreateSizeAttr(1);clamp.CreateDisplayColorAttr([Gf.Vec3f(.06,.06,.065)])
    api=UsdGeom.XformCommonAPI(clamp);api.SetTranslate(Gf.Vec3d(*point([5.3,2.065,.74])));api.SetScale(Gf.Vec3f(.15,.13,.12));UsdPhysics.CollisionAPI.Apply(clamp.GetPrim())
    points=[(5.3,2.10,.80),(5.3,2.27,1.30),(5.3,1.65,.75+HEIGHT+.06)]
    for i in range(2):
        bar('Arm'+str(i),points[i],points[i+1],.018)
        # Parallel links echo the articulated desktop camera stand.
        bar('Parallel'+str(i),np.array(points[i])+[.065,0,0],np.array(points[i+1])+[.065,0,0],.009)
    for i,p in enumerate(points):
        g=UsdGeom.Sphere.Define(stage,ROOT+'/Joint'+str(i));g.CreateRadiusAttr(.045);g.CreateDisplayColorAttr([Gf.Vec3f(.06,.065,.07)]);UsdGeom.XformCommonAPI(g).SetTranslate(Gf.Vec3d(*point(p)))
    visual=UsdGeom.Xform.Define(stage,ROOT+'/D455');visual.GetPrim().GetReferences().AddReference(str(Path(__file__).parent/'realsense_d455/rsd455.usd'))
    native=stage.GetPrimAtPath(str(visual.GetPath())+'/RSD455/Camera_OmniVision_OV9782_Color')
    relative,_=UsdGeom.XformCache(0).ComputeRelativeTransform(native,visual.GetPrim());relative=np.array(relative).T
    desired=camera_pose(HEIGHT)
    visual.MakeMatrixXform().Set(Gf.Matrix4d((desired@np.linalg.inv(relative)).T.tolist()))
    for p in Usd.PrimRange(visual.GetPrim()):
        for schema in (UsdPhysics.RigidBodyAPI,UsdPhysics.MassAPI):
            if p.HasAPI(schema):p.RemoveAPI(schema)
        if p.HasAPI(UsdPhysics.CollisionAPI):UsdPhysics.CollisionAPI(p).CreateCollisionEnabledAttr(False)
    cam=UsdGeom.Camera.Define(stage,ROOT+'/Camera');source=UsdGeom.Camera(native)
    for name in ('HorizontalAperture','VerticalAperture','FocalLength'):getattr(cam,'Create'+name+'Attr')().Set(getattr(source,'Get'+name+'Attr')().Get())
    cam.CreateClippingRangeAttr(Gf.Vec2f(.03,20));cam.MakeMatrixXform().Set(Gf.Matrix4d(desired.T.tolist()))
    STATE.update(path=str(cam.GetPath()),sensor=None,last=0.,pose=desired.tolist(),relative=relative,trial=None)
def update(stage):
    global PENDING,STREAM
    if not STATE:mount(stage)
    if STATE['sensor'] is None:
        from isaacsim.sensors.experimental.rtx import RtxCamera,CameraSensor
        camera=RtxCamera(STATE['path'],tick_rate=15,reset_xform_op_properties=False)
        STATE['sensor']=CameraSensor(camera,resolution=(720,960),annotators=['rgb','distance_to_image_plane'])
        STREAM=runpy.run_path(str(Path(__file__).parent/'table_camera_stream.py'));STREAM['initialize'](STATE['sensor'],TABLE_ID)
        UsdGeom.Xformable(stage.GetPrimAtPath(STATE['path'])).MakeMatrixXform().Set(Gf.Matrix4d(np.array(STATE['pose']).T.tolist()))
    request=Path('/tmp/rby1_table_camera_trial.json' if TABLE_ID==1 else '/tmp/rby1_table2_camera_trial.json')
    if request.exists():
        trial=json.loads(request.read_text());request.unlink()
        height=float(trial['height_above_table_m'])
        if not .5<=height<=2.:raise ValueError('Camera height outside test bounds')
        pose=camera_pose(height);STATE['pose']=pose.tolist()
        UsdGeom.Xformable(stage.GetPrimAtPath(STATE['path'])).MakeMatrixXform().Set(Gf.Matrix4d(pose.T.tolist()))
        UsdGeom.Xformable(stage.GetPrimAtPath(ROOT+'/D455')).MakeMatrixXform().Set(Gf.Matrix4d((pose@np.linalg.inv(STATE['relative'])).T.tolist()))
        STATE['trial']={'id':trial['id'],'height_above_table_m':height,'ready_at':time.monotonic()+4.}
    cam=UsdGeom.Camera(stage.GetPrimAtPath(STATE['path']));fx=960*cam.GetFocalLengthAttr().Get()/cam.GetHorizontalApertureAttr().Get();fy=720*cam.GetFocalLengthAttr().Get()/cam.GetVerticalApertureAttr().Get()
    metadata={'camera_path':STATE['path'],'world_from_camera_usd':STATE['pose'],'resolution_wh':[960,720],'intrinsics':[[fx,0,480],[0,fy,360],[0,0,1]],'requested_rate_hz':15,'depth_model':'Ideal RGB-aligned simulation depth'}
    frame=STREAM['process'](STATE['sensor'],metadata)
    # Disk snapshots are explicit calibration requests only, never detection IO.
    trial=STATE.get('trial')
    if frame is not None and trial and time.monotonic()>trial['ready_at']:
        if PENDING is not None and PENDING.done():PENDING.result()
        rgb,depth,meta=frame
        dest=Path('/tmp/rby1_table_camera_trials')/trial['id'];dest.mkdir(parents=True,exist_ok=True)
        PENDING=WRITER.submit(write_frame,dest,rgb.copy(),depth.copy(),meta,None);STATE['trial']=None
