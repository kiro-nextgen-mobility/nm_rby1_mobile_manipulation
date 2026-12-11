"""Simulation-only object and continuously derived pre-grasp display; no robot commands."""
import json,os,time
from pathlib import Path
import numpy as np
from pxr import Gf,UsdGeom,Vt
LAST=0.
ROOT='/World/PreGraspDemo'

def update(stage):
    global LAST
    now=time.monotonic()
    if now-LAST<.05:return
    LAST=now
    config=Path('/tmp/rby1_pregrasp_enable.json')
    if not config.exists():return
    data=json.loads(config.read_text());distance=float(data.get('approach_distance_m',.15))
    if not .05<=distance<=.4:raise ValueError('Pregrasp distance must be 5–40cm')
    object_path=ROOT+'/Object';prim=stage.GetPrimAtPath(object_path)
    if not prim.IsValid():
        obj=UsdGeom.Sphere.Define(stage,object_path);obj.CreateRadiusAttr(.045);obj.CreateDisplayColorAttr([Gf.Vec3f(1.,.30,.025)])
        UsdGeom.XformCommonAPI(obj).SetTranslate(Gf.Vec3d(*data.get('position_m',[.75,-.3,1.1])))
        marker=UsdGeom.Sphere.Define(stage,ROOT+'/PreGrasp');marker.CreateRadiusAttr(.018);marker.CreateDisplayColorAttr([Gf.Vec3f(0.,.9,1.)])
        for name,color in [('X',(1.,.1,.1)),('Y',(.1,1.,.1)),('Z',(.1,.4,1.)),('Approach',(.1,.9,1.))]:
            c=UsdGeom.BasisCurves.Define(stage,ROOT+'/'+name);c.CreateTypeAttr('linear');c.CreateCurveVertexCountsAttr([2]);c.CreateWidthsAttr([.004]);c.CreateDisplayColorAttr([Gf.Vec3f(*color)])
    request=Path('/tmp/rby1_pregrasp_move.json')
    if request.exists():
        move=json.loads(request.read_text());position=np.asarray(move['position_m'],dtype=float)
        if position.shape!=(3,) or not np.all(np.isfinite(position)):raise ValueError('Finite XYZ required')
        pose=np.eye(4);pose[:3,3]=position;pose[:3,:3]=np.asarray(move.get('rotation_world',np.eye(3)),dtype=float)
        UsdGeom.Xformable(stage.GetPrimAtPath(object_path)).MakeMatrixXform().Set(Gf.Matrix4d(pose.T.tolist()))
        request.unlink()
    matrix=UsdGeom.Xformable(stage.GetPrimAtPath(object_path)).ComputeLocalToWorldTransform(0)
    grasp=np.array(matrix).T;rotation=grasp[:3,:3]@np.asarray(data['grasp_rotation_object'],dtype=float) if 'grasp_rotation_object' in data else np.asarray(data['grasp_rotation_world'],dtype=float) if 'grasp_rotation_world' in data else grasp[:3,:3]@np.diag([1.,-1.,-1.]);position=grasp[:3,3];pre=position-distance*rotation[:,2]
    UsdGeom.Xformable(stage.GetPrimAtPath(ROOT+'/PreGrasp')).MakeMatrixXform().Set(Gf.Matrix4d(1).SetTranslate(Gf.Vec3d(*pre)))
    for i,name in enumerate(('X','Y','Z')):
        UsdGeom.BasisCurves(stage.GetPrimAtPath(ROOT+'/'+name)).GetPointsAttr().Set(Vt.Vec3fArray([Gf.Vec3f(*pre),Gf.Vec3f(*(pre+.08*rotation[:,i]))]))
    UsdGeom.BasisCurves(stage.GetPrimAtPath(ROOT+'/Approach')).GetPointsAttr().Set(Vt.Vec3fArray([Gf.Vec3f(*pre),Gf.Vec3f(*position)]))
    target=np.eye(4);target[:3,:3]=rotation;target[:3,3]=position;prepare=target.copy();prepare[:3,3]=pre
    result={'wall_time_unix':time.time(),'frame_id':'world','tool_frame':'right_grasp_tcp','provider':'simulator_fixed_offset','object_prim':object_path,'object_world':grasp.tolist(),'grasp_pose_world':target.tolist(),'pregrasp_pose_world':prepare.tolist(),'approach_distance_m':distance,'robot_command_enabled':False,'scope':'Kinematic visual object; no collision or grasp contact'}
    path='/tmp/rby1_pregrasp_state.json';Path(path+'.tmp').write_text(json.dumps(result));os.replace(path+'.tmp',path)
