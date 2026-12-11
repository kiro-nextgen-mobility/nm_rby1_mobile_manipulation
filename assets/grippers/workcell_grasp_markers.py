"""Visual-only object-relative candidate poses; no IK, planner, or SDK commands."""
import json,os,time
from pathlib import Path
import numpy as np
from pxr import Gf,UsdGeom,Vt
ROOT='/World/PickPlace/GraspPreview'
LAST=0.
CURVE_POINTS={}

def curve(stage,path,points,color,width=.004):
    array=np.asarray(points)
    if path in CURVE_POINTS and np.allclose(CURVE_POINTS[path],array,atol=1e-7):return
    CURVE_POINTS[path]=array.copy()
    for i,(a,b) in enumerate(zip(points,points[1:])):
        a=np.asarray(a);b=np.asarray(b);delta=b-a;length=np.linalg.norm(delta)
        if length<1e-8:continue
        rod=UsdGeom.Cylinder.Define(stage,path+'/Segment'+str(i));rod.CreateRadiusAttr(width/2);rod.CreateHeightAttr(float(length));rod.CreateAxisAttr('Z');rod.CreateDisplayColorAttr([Gf.Vec3f(*color)])
        matrix=Gf.Matrix4d(1).SetRotate(Gf.Rotation(Gf.Vec3d(0,0,1),Gf.Vec3d(*(delta/length))));matrix.SetTranslateOnly(Gf.Vec3d(*((a+b)/2)));rod.MakeMatrixXform().Set(matrix)

def update(stage,report):
    global LAST
    if time.monotonic()-LAST<.1:return
    LAST=time.monotonic()
    object_path=report['assets']['target']['prim_path'];prim=stage.GetPrimAtPath(object_path)
    if not prim:return
    bound=UsdGeom.BBoxCache(0,['default','render','proxy']).ComputeWorldBound(prim).ComputeAlignedRange();center=(np.array(bound.GetMin())+np.array(bound.GetMax()))/2
    world=np.array(UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(0)).T
    # Root scale is nonuniform because asset units are normalized. Extract orientation only.
    u,_,vt=np.linalg.svd(world[:3,:3]);object_rotation=u@vt
    if np.linalg.det(object_rotation)<0:raise RuntimeError('Mirrored target frame unsupported')
    theta=np.deg2rad(30.);local=np.array([[np.cos(theta),0,np.sin(theta)],[0,-1,0],[np.sin(theta),0,-np.cos(theta)]])
    config_path=Path(__file__).parent.parent/'research_environment/grasp_preview_config.json'
    config=json.loads(config_path.read_text()) if config_path.exists() else {}
    local=np.array(config.get('grasp_rotation_object',local),float)
    if local.shape!=(3,3) or not np.allclose(local.T@local,np.eye(3),atol=1e-6) or np.linalg.det(local)<.99:raise RuntimeError('Invalid grasp rotation')
    rotation=object_rotation@local;grasp=np.eye(4);grasp[:3,:3]=rotation;grasp[:3,3]=center;pre=grasp.copy();pre[:3,3]-=.15*rotation[:,2]
    for name,T,color in [('Grasp',grasp,(.2,1.,.15)),('PreGrasp',pre,(0.,.9,1.))]:
        frame=UsdGeom.Xform.Define(stage,ROOT+'/'+name);frame.MakeMatrixXform().Set(Gf.Matrix4d(T.T.tolist()))
        sphere=UsdGeom.Sphere.Define(stage,str(frame.GetPath())+'/Center');sphere.CreateRadiusAttr(.014);sphere.CreateDisplayColorAttr([Gf.Vec3f(*color)])
        for i,(axis,c) in enumerate([('X',(1.,.1,.1)),('Y',(.1,1.,.1)),('Z',(.1,.4,1.))]):
            end=np.zeros(3);end[i]=.10;curve(stage,str(frame.GetPath())+'/'+axis,[np.zeros(3),end],c)
    # A ring stays visible around the opaque can even though the grasp origin is inside it.
    points=[center+object_rotation@np.array([.048*np.cos(a),.048*np.sin(a),0]) for a in np.linspace(0,2*np.pi,49)]
    curve(stage,ROOT+'/GraspRing',points,(.2,1.,.15))
    curve(stage,ROOT+'/Approach',[pre[:3,3],center],(0.,.9,1.))
    # Arrowhead at the grasp end indicates +TCP Z, the forward approach direction.
    tip=center-.055*rotation[:,2]
    curve(stage,ROOT+'/Arrow',[tip-.015*rotation[:,0]-.025*rotation[:,2],tip,tip+.015*rotation[:,0]-.025*rotation[:,2]],(0.,.9,1.))
    from scipy.spatial.transform import Rotation
    data={'wall_time_unix':time.time(),'frame_id':'world','tool_frame':'right_grasp_tcp','provider':'object_relative_manual_candidate','object_prim':object_path,'grasp_pose_world':grasp.tolist(),'pregrasp_pose_world':pre.tolist(),'grasp_quaternion_xyzw':Rotation.from_matrix(rotation).as_quat().tolist(),'approach_direction_world':rotation[:,2].tolist(),'approach_distance_m':.15,'tilt_from_downward_deg':config.get('tilt_from_downward_deg',30.),'roll_about_approach_deg':config.get('roll_about_approach_deg',0.),'robot_commands_enabled':False,'reachability_checked':False,'collision_checked':False,'scope':'Pose display only; not a validated grasp'}
    p=Path('/tmp/rby1_workcell_grasp_state.json');p.with_suffix('.tmp').write_text(json.dumps(data));os.replace(p.with_suffix('.tmp'),p)
