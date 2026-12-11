"""Static Isaac collision boxes and their measured USD poses for MoveIt."""
import json,os,time
from pathlib import Path
import numpy as np
from pxr import Gf,UsdGeom,UsdPhysics
OBSTACLES={}
LAST=0.
ACK=None
WORKCELL=None

def update(stage):
    global LAST,ACK,WORKCELL
    if (Path(__file__).parent.parent/"research_environment/enabled.json").exists() and WORKCELL is None:
        import runpy
        selection=Path(__file__).parent.parent/"research_environment/selected_profile.json"
        profile=json.loads(selection.read_text())["profile"] if selection.exists() else "tabletop"
        WORKCELL=runpy.run_path(str(Path(__file__).parent/("pantry_scene.py" if profile=="pantry" else "workcell_scene.py")))
    if WORKCELL is not None:WORKCELL["update"](stage)
    now=time.monotonic()
    if now-LAST<.1:return
    LAST=now;request=Path('/tmp/rby1_planning_scene_request.json')
    if request.exists():
        data=json.loads(request.read_text())
        for item in data['obstacles']:
            name=item['id']
            if not name.replace('_','').isalnum():raise ValueError('Invalid obstacle id')
            size=np.asarray(item['size_m'],float);pose=np.asarray(item['world_pose'],float)
            if size.shape!=(3,) or np.min(size)<.01 or np.max(size)>1 or pose.shape!=(4,4) or not np.all(np.isfinite(pose)):raise ValueError('Invalid box')
            path='/World/PlanningObstacles/'+name;box=UsdGeom.Cube.Define(stage,path);box.CreateSizeAttr(1.);box.CreateDisplayColorAttr([Gf.Vec3f(.85,.12,.18)]);transform=pose.copy();transform[:3,:3]=pose[:3,:3]@np.diag(size);UsdGeom.Xformable(box).MakeMatrixXform().Set(Gf.Matrix4d(transform.T.tolist()));UsdPhysics.CollisionAPI.Apply(box.GetPrim()).CreateCollisionEnabledAttr(True);OBSTACLES[name]=path
        ACK=data['id'];request.unlink()
    if not OBSTACLES and WORKCELL is None:return
    if not OBSTACLES and not Path(WORKCELL.get("STATE_PATH","/tmp/rby1_workcell_state.json")).exists():return
    if not OBSTACLES:
        data=json.loads(Path(WORKCELL.get("STATE_PATH","/tmp/rby1_workcell_state.json")).read_text())
        path=Path("/tmp/rby1_planning_scene_state.json");path.with_suffix(".tmp").write_text(json.dumps({"wall_time_unix":time.time(),"last_request_id":ACK,"obstacles":data["obstacles"]}));os.replace(path.with_suffix(".tmp"),path)
        return
    items=[]
    for name,path in OBSTACLES.items():
        prim=stage.GetPrimAtPath(path)
        if not prim.IsValid():continue
        matrix=np.asarray(UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(0)).T;scale=np.linalg.norm(matrix[:3,:3],axis=0);pose=matrix.copy();pose[:3,:3]=matrix[:3,:3]/scale;items.append({'id':name,'prim_path':path,'size_m':(scale*UsdGeom.Cube(prim).GetSizeAttr().Get()).tolist(),'world_pose':pose.tolist(),'collision_enabled':UsdPhysics.CollisionAPI(prim).GetCollisionEnabledAttr().Get(),'rigid_body_enabled':prim.HasAPI(UsdPhysics.RigidBodyAPI)})
    path=Path('/tmp/rby1_planning_scene_state.json');path.with_suffix('.tmp').write_text(json.dumps({'wall_time_unix':time.time(),'last_request_id':ACK,'obstacles':items}));os.replace(path.with_suffix('.tmp'),path)
