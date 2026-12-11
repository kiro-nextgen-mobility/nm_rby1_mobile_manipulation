"""Author a fixed wall-boom camera above the cleaning cart; no robot commands."""
import json
from pathlib import Path
import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade
from tools.context import PROJECT_ROOT
from tools.build_sink_station import preview


def build():
    cfg = json.loads((PROJECT_ROOT/'assets/scenes/pantry/scenarios/04_cart_disposal_station.json').read_text())
    stage = Usd.Stage.CreateInMemory(); root = cfg['root']
    stage.SetDefaultPrim(UsdGeom.Xform.Define(stage, root).GetPrim())
    UsdGeom.SetStageUpAxis(stage, 'Z'); UsdGeom.SetStageMetersPerUnit(stage, 1.)
    dark = preview(stage, root+'/Materials/Black', (.035, .04, .045))
    def box(name, center, size):
        g=UsdGeom.Cube.Define(stage, root+'/'+name);g.CreateSizeAttr(1.)
        a=UsdGeom.XformCommonAPI(g);a.SetTranslate(Gf.Vec3d(*center));a.SetScale(Gf.Vec3f(*size))
        UsdShade.MaterialBindingAPI.Apply(g.GetPrim()).Bind(dark)
        UsdPhysics.CollisionAPI.Apply(g.GetPrim())
    def bar(name, a, b, radius):
        a,b=np.array(a),np.array(b);d=b-a;g=UsdGeom.Cylinder.Define(stage,root+'/'+name)
        g.CreateRadiusAttr(radius);g.CreateHeightAttr(float(np.linalg.norm(d)))
        UsdGeom.XformCommonAPI(g).SetTranslate(Gf.Vec3d(*((a+b)/2)))
        q=Gf.Rotation(Gf.Vec3d(0,0,1),Gf.Vec3d(*d).GetNormalized()).GetQuat()
        UsdGeom.Xformable(g).AddOrientOp().Set(Gf.Quatf(q))
        UsdShade.MaterialBindingAPI.Apply(g.GetPrim()).Bind(dark)
        UsdPhysics.CollisionAPI.Apply(g.GetPrim())
    anchor=np.array(cfg['camera']['wall_anchor_world_m']);camera=np.array(cfg['camera']['position_world_m'])
    box('WallD455/WallPlate',anchor.tolist(),[.035,.16,.32])
    start=anchor+[.02,.05,0];end=np.array([camera[0],camera[1],anchor[2]])
    box('WallD455/Boom',((start+end)/2).tolist(),[float(end[0]-start[0]),.045,.045])
    bar('WallD455/Brace',anchor+[.02,.05,-.13],start+[.42,0,0],.018)
    bar('WallD455/Drop',end,camera+[0,0,.020],.012)
    visual=UsdGeom.Xform.Define(stage,root+'/WallD455/D455')
    visual.GetPrim().GetReferences().AddReference(str(PROJECT_ROOT/'assets/sensors/realsense_d455/rsd455.usd'))
    native=stage.GetPrimAtPath(str(visual.GetPath())+'/RSD455/Camera_OmniVision_OV9782_Color')
    relative,_=UsdGeom.XformCache(0).ComputeRelativeTransform(native,visual.GetPrim())
    pose=np.eye(4);pose[:3,3]=camera
    visual.MakeMatrixXform().Set(Gf.Matrix4d((pose@np.linalg.inv(np.array(relative).T)).T.tolist()))
    for prim in Usd.PrimRange(visual.GetPrim()):
        for schema in (UsdPhysics.RigidBodyAPI,UsdPhysics.MassAPI):
            if prim.HasAPI(schema):prim.RemoveAPI(schema)
        if prim.HasAPI(UsdPhysics.CollisionAPI):UsdPhysics.CollisionAPI(prim).CreateCollisionEnabledAttr(False)
    sensor=UsdGeom.Camera.Define(stage,cfg['camera']['path']);source=UsdGeom.Camera(native)
    for name in ('HorizontalAperture','VerticalAperture','FocalLength'):
        getattr(sensor,'Create'+name+'Attr')().Set(getattr(source,'Get'+name+'Attr')().Get())
    sensor.CreateClippingRangeAttr(Gf.Vec2f(.03,10.));sensor.MakeMatrixXform().Set(Gf.Matrix4d(pose.T.tolist()))
    dest=PROJECT_ROOT/'vendor/rby1-sim-isaac/assets/research_environment/pantry/cart_station';dest.mkdir(exist_ok=True)
    stage.Flatten().Export(str(dest/'station.usd'))
    (dest/'config.json').write_text(json.dumps(cfg,indent=2)+'\n')
    print('Built fixed wall-boom cart RGB-D camera; native static triangle collision is enabled at mount.')


if __name__=='__main__':build()
