"""Mount native articulated fixtures without passing through the static asset loader."""
import numpy as np
import math
from pxr import UsdGeom,UsdPhysics,Gf
ROOT='/World/Pantry'

def mount_fridge(stage,assets,config,cube,objects):
    center=config['center_xyz_m'];path=ROOT+'/Furnishings/lightwheel_Refrigerator031'
    prim=stage.DefinePrim(path,'Xform')
    prim.GetReferences().AddReference(str(assets/'Lightwheel/Refrigerator031/Refrigerator031.usd'))
    UsdGeom.XformCommonAPI(prim).SetTranslate(Gf.Vec3d(*center))
    yaw=float(config.get('yaw_deg',0));angle=math.radians(yaw)
    transform=Gf.Matrix4d(1.);transform.SetRotate(Gf.Rotation(Gf.Vec3d(0,0,1),yaw));transform.SetTranslateOnly(Gf.Vec3d(*center))
    xform=UsdGeom.Xformable(prim);xform.ClearXformOpOrder();xform.AddTransformOp(opSuffix='pantry_mount').Set(transform)
    # Native asset is fixed to world; relocate the world-side anchor as well.
    joint=UsdPhysics.FixedJoint(stage.GetPrimAtPath(path+'/Refrigerator031/FixedJoint'))
    joint.GetLocalPos0Attr().Set(Gf.Vec3f(*center))
    joint.GetLocalRot0Attr().Set(Gf.Quatf(math.cos(angle/2),Gf.Vec3f(0,0,math.sin(angle/2))))
    for child in stage.Traverse():
        if not str(child.GetPath()).startswith(path+'/'):continue
        if child.IsA(UsdPhysics.RevoluteJoint):
            d=UsdPhysics.DriveAPI.Apply(child,'angular');d.CreateTypeAttr('force');d.CreateStiffnessAttr(200.);d.CreateDampingAttr(30.);d.CreateMaxForceAttr(100.);d.CreateTargetPositionAttr(0.)
        elif child.IsA(UsdPhysics.PrismaticJoint):
            d=UsdPhysics.DriveAPI.Apply(child,'linear');d.CreateTypeAttr('force');d.CreateStiffnessAttr(1000.);d.CreateDampingAttr(100.);d.CreateMaxForceAttr(100.);d.CreateTargetPositionAttr(0.)
    # Planner-only conservative envelope. Physical contact uses original link colliders.
    # Keep doors held closed until moving-link planning geometry is integrated.
    b=UsdGeom.BBoxCache(0,['default','render']).ComputeWorldBound(prim).ComputeAlignedRange()
    lo=np.array(b.GetMin());hi=np.array(b.GetMax());c=(lo+hi)/2;size=hi-lo
    # Full conservative door-sweep volume, including 90-degree opening toward -Y.
    front=np.array([math.sin(angle),-math.cos(angle),0.])
    c+=.5*front;size+=np.abs(front);size[0]+=.10
    proxy='Collisions/lightwheel_Refrigerator031_sweep_envelope'
    cube(proxy,c.tolist(),size.tolist(),(.2,.2,.2),False,False)
    pose=np.eye(4);pose[:3,3]=c
    objects.append({'id':proxy.replace('/','_'),'prim_path':ROOT+'/'+proxy,'size_m':size.tolist(),'world_pose':pose.tolist(),'collision_enabled':True,'rigid_body_enabled':False,'planning_only':True,'scope':'Conservative full door sweep envelope; no interior access planning'})
    return {'name':'lightwheel_Refrigerator031','prim_path':path,'center_xyz_m':center,'physical_articulation':True,'door_mode':'hold_closed','moving_link_planning_ready':False}
