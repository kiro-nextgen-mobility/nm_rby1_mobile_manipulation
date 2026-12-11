"""Load a locally baked NVIDIA-asset workcell before physics initialization."""
import json,time,os
from pathlib import Path
import numpy as np
from pxr import UsdGeom,Sdf
ASSETS=Path(__file__).parent.parent/'research_environment'
REPORT=None
START=0.
CAPTURED=False
GRASP_MARKERS=None

def mount(stage):
    global REPORT,START
    if not (ASSETS/'enabled.json').exists():return
    root=stage.DefinePrim('/World/PickPlace','Xform')
    root.GetReferences().AddReference(str(ASSETS/'workcell.usd'),Sdf.Path('/World/PickPlace'))
    stage.Load('/World/PickPlace')
    REPORT=json.loads((ASSETS/'workcell_manifest.json').read_text());START=time.monotonic()
    for path in ('/World/PlanningObstacles','/World/Targets','/World/PreGraspDemo'):
        if stage.GetPrimAtPath(path):stage.RemovePrim(path)

def REPORT_INIT(stage):
    global REPORT,START
    REPORT=json.loads((ASSETS/"workcell_manifest.json").read_text());START=time.monotonic()

def update(stage):
    global CAPTURED,GRASP_MARKERS
    if REPORT is None:
        if not (ASSETS/'enabled.json').exists():return
        REPORT_INIT(stage)
    if REPORT is None:return
    for hidden in ('/World/Targets','/World/PreGraspDemo'):
        prim=stage.GetPrimAtPath(hidden)
        if prim:UsdGeom.Imageable(prim).MakeInvisible()
    # Keep the target collision proxy aligned with GUI edits to the visible can.
    target=stage.GetPrimAtPath(REPORT['assets']['target']['prim_path'])
    bound=UsdGeom.BBoxCache(0,['default','render','proxy']).ComputeWorldBound(target).ComputeAlignedRange()
    lo,hi=np.array(bound.GetMin()),np.array(bound.GetMax())
    proxy=UsdGeom.Xformable(stage.GetPrimAtPath('/World/PickPlace/Collisions/target_can'))
    matrix=np.eye(4);matrix[:3,:3]=np.diag(hi-lo);matrix[:3,3]=(hi+lo)/2
    from pxr import Gf
    proxy.MakeMatrixXform().Set(Gf.Matrix4d(matrix.T.tolist()))
    move=Path('/tmp/rby1_workcell_target_request.json')
    if move.exists():
        data=json.loads(move.read_text());move.unlink()
        delta=np.asarray(data['translation_delta_m'],float)
        if delta.shape!=(3,) or not np.all(np.isfinite(delta)) or np.linalg.norm(delta)>.1:raise ValueError('Target edit limited to 10 cm')
        xf=UsdGeom.Xformable(target);t=np.array(xf.ComputeLocalToWorldTransform(0)).T;t[:3,3]+=delta;xf.MakeMatrixXform().Set(Gf.Matrix4d(t.T.tolist()))
    basket=stage.GetPrimAtPath(REPORT['assets']['basket']['prim_path'])
    cache=UsdGeom.BBoxCache(0,['default','render','proxy'])
    local=cache.ComputeUntransformedBound(basket).ComputeAlignedRange()
    bm=np.array(UsdGeom.Xformable(basket).ComputeLocalToWorldTransform(0)).T
    lc=(np.array(local.GetMin())+np.array(local.GetMax()))/2
    center=(bm@np.r_[lc,1.])[:3];scale=np.linalg.norm(bm[:3,:3],axis=0);rotation=bm[:3,:3]/scale
    sx,sy,sz=(np.array(local.GetMax())-np.array(local.GetMin()))*scale
    wall=.012*min(sx/.28,sy/.36);bottom=.016*sz/.16
    parts={'basket_bottom':([0,0,-sz/2+bottom/2],[sx,sy,bottom]),
           'basket_left':([-sx/2+wall/2,0,0],[wall,sy,sz]),
           'basket_right':([sx/2-wall/2,0,0],[wall,sy,sz]),
           'basket_front':([0,-sy/2+wall/2,0],[sx,wall,sz]),
           'basket_back':([0,sy/2-wall/2,0],[sx,wall,sz])}
    for name,(offset,size) in parts.items():
        t=np.eye(4);t[:3,:3]=rotation@np.diag(size);t[:3,3]=center+rotation@np.array(offset)
        UsdGeom.Xformable(stage.GetPrimAtPath('/World/PickPlace/Collisions/'+name)).MakeMatrixXform().Set(Gf.Matrix4d(t.T.tolist()))
    place=center+rotation@np.array([0,0,-.0125*sz]);REPORT['place_position_m']=place.tolist()
    UsdGeom.Xformable(stage.GetPrimAtPath('/World/PickPlace/PlaceGoal')).MakeMatrixXform().Set(Gf.Matrix4d(1).SetTranslate(Gf.Vec3d(*place)))
    for obj in REPORT['obstacles']:
        prim=stage.GetPrimAtPath(obj['prim_path']);matrix=np.array(UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(0)).T
        scale=np.linalg.norm(matrix[:3,:3],axis=0);matrix[:3,:3]/=scale
        obj['world_pose']=matrix.tolist();obj['size_m']=scale.tolist()
    for data in REPORT['assets'].values():
        prim=stage.GetPrimAtPath(data['prim_path']);bound=UsdGeom.BBoxCache(0,['default','render','proxy']).ComputeWorldBound(prim).ComputeAlignedRange();data['min_m']=list(bound.GetMin());data['max_m']=list(bound.GetMax())
    if GRASP_MARKERS is None:
        import runpy
        GRASP_MARKERS=runpy.run_path(str(Path(__file__).parent/'workcell_grasp_markers.py'))
    GRASP_MARKERS['update'](stage,REPORT)
    if 'viewport_lighting' not in REPORT:
        from omni.kit.viewport.menubar.lighting.actions import _set_lighting_mode
        success,mode,previous=_set_lighting_mode(-1)
        if success:REPORT['viewport_lighting']={'preset':mode,'default_rig':True}
    REPORT['wall_time_unix']=time.time()
    path=Path('/tmp/rby1_workcell_state.json');path.with_suffix('.tmp').write_text(json.dumps(REPORT));os.replace(path.with_suffix('.tmp'),path)
    if not CAPTURED and time.monotonic()-START>12:
        from isaacsim.core.utils.viewports import set_camera_view
        set_camera_view(eye=np.array([2.2,-1.8,1.8]),target=np.array([.60,0,.75]),camera_prim_path='/OmniverseKit_Persp')
    if CAPTURED is False and time.monotonic()-START>14:
        from omni.kit.viewport.utility import get_active_viewport,capture_viewport_to_file
        capture_viewport_to_file(get_active_viewport(),'/tmp/rby1_workcell.png');CAPTURED=True
