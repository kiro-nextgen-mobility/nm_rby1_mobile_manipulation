"""Asset-backed tabletop workcell. Scene setup only; never commands robot joints."""
import json,time,os
from pathlib import Path
import numpy as np
from pxr import Sdf,Usd,UsdGeom,UsdPhysics,Gf,UsdShade
ROOT='/World/PickPlace'
ASSETS=Path(__file__).parent.parent/'research_environment'
DONE=False
CAPTURED=False
START=0.
REPORT={}

def bounds(prim):
    box=UsdGeom.BBoxCache(Usd.TimeCode.Default(),[UsdGeom.Tokens.default_,UsdGeom.Tokens.render,UsdGeom.Tokens.proxy]).ComputeWorldBound(prim).ComputeAlignedRange()
    return np.array(box.GetMin()),np.array(box.GetMax())

def asset(stage,name,source,size_xy_z,xy,bottom):
    parent=UsdGeom.Xform.Define(stage,ROOT+'/'+name)
    prim=stage.DefinePrim(str(parent.GetPath())+'/Asset');prim.GetReferences().AddReference(str(ASSETS/source))
    # Normalize authored units, centering and dimensions after resolving reference.
    source_stage=Usd.Stage.Open(str(ASSETS/source))
    lo,hi=bounds(source_stage.GetDefaultPrim());extent=hi-lo
    if not np.all(np.isfinite(extent)) or min(extent)<=0:return None  # Kit resolves USD references asynchronously.
    if name=='TargetCan':
        pivot=UsdGeom.Xformable(prim).MakeMatrixXform();rotation=np.eye(4);rotation[1:3,1:3]=[[0,-1],[1,0]];pivot.Set(Gf.Matrix4d(rotation.T.tolist()))
        # Swap source bounds for a 90-degree X rotation.
        lo,hi=np.array([lo[0],-hi[2],lo[1]]),np.array([hi[0],-lo[2],hi[1]]);extent=hi-lo
    scale=np.array(size_xy_z)/extent
    matrix=np.eye(4);matrix[:3,:3]=np.diag(scale);matrix[:3,3]=[xy[0]-(lo[0]+hi[0])*.5*scale[0],xy[1]-(lo[1]+hi[1])*.5*scale[1],bottom-lo[2]*scale[2]]
    parent.MakeMatrixXform().Set(Gf.Matrix4d(matrix.T.tolist()))
    if name=='Table':
        # Keep the NVIDIA table geometry; use a local preview material without MDL dependencies.
        for child in list(Usd.PrimRange(prim)):
            if child.GetName()=='Looks':stage.RemovePrim(child.GetPath())
        mat=UsdShade.Material.Define(stage,ROOT+'/Materials/Table')
        shader=UsdShade.Shader.Define(stage,ROOT+'/Materials/Table/Preview');shader.CreateIdAttr('UsdPreviewSurface');shader.CreateInput('diffuseColor',Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(.42,.24,.11));shader.CreateInput('roughness',Sdf.ValueTypeNames.Float).Set(.65);mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(),'surface')
        UsdShade.MaterialBindingAPI.Apply(prim).Bind(mat,UsdShade.Tokens.strongerThanDescendants)
    meshes=0
    for child in Usd.PrimRange(prim):
        if child.HasAPI(UsdPhysics.RigidBodyAPI):UsdPhysics.RigidBodyAPI(child).CreateRigidBodyEnabledAttr(False)
        if child.IsA(UsdGeom.Mesh):
            UsdPhysics.CollisionAPI.Apply(child).CreateCollisionEnabledAttr(False);meshes+=1
    if not meshes:return None
    lo,hi=bounds(parent.GetPrim());return {'asset':str(source),'prim_path':str(parent.GetPath()),'mesh_count':meshes,'min_m':lo.tolist(),'max_m':hi.tolist(),'mode':'static_asset_with_explicit_collision_proxies'}

def box(stage,name,center,size,visible=False):
    shape=UsdGeom.Cube.Define(stage,ROOT+'/Collisions/'+name);shape.CreateSizeAttr(1.);api=UsdGeom.XformCommonAPI(shape);api.SetTranslate(Gf.Vec3d(*center));api.SetScale(Gf.Vec3f(*size));UsdPhysics.CollisionAPI.Apply(shape.GetPrim()).CreateCollisionEnabledAttr(True)
    if not visible:shape.CreateVisibilityAttr(UsdGeom.Tokens.invisible)
    t=np.eye(4);t[:3,3]=center
    return {'id':name,'prim_path':str(shape.GetPath()),'size_m':size,'world_pose':t.tolist(),'collision_enabled':True,'rigid_body_enabled':False}

def update(stage):
    global DONE,REPORT,START,CAPTURED
    if not DONE:
        for path in ('/World/PlanningObstacles','/World/PreGraspDemo','/World/TabletopDemo','/World/Targets'):
            if stage.GetPrimAtPath(path):stage.RemovePrim(path)
        layout_path=Path(__file__).resolve().parents[1]/'ros2_ws/src/rby1_mobile_manipulation/config/workcell_layout.json'
        layout=json.loads(layout_path.read_text()) if layout_path.exists() else {}
        table=asset(stage,'Table',Path('Office/SM_TableC.usd'),[.8,1.2,.78],[1.03,0],0)
        if table is None:return
        target=asset(stage,'TargetCan',Path('YCB/005_tomato_soup_can.usd'),[.066,.066,.10],layout.get('target',{}).get('xy_m',[.76,-.22]),layout.get('target',{}).get('bottom_m',.782))
        if target is None:return
        basket=asset(stage,'PlaceBasket',Path('KLT_Bin/small_KLT_visual.usd'),[.28,.36,.16],layout.get('basket',{}).get('xy_m',[1.02,.24]),layout.get('basket',{}).get('bottom_m',.782))
        if basket is None:return
        objects=[box(stage,'table_top',[1.03,0,.75],[.8,1.2,.06])]
        for x in (.69,1.37):
            for y in (-.53,.53):objects.append(box(stage,'leg_'+str(len(objects)),[x,y,.36],[.055,.055,.72]))
        objects.append(box(stage,'basket_bottom',[1.02,.24,.790],[.28,.36,.016]))
        for name,c,s in [('basket_left',[.886,.24,.87],[.012,.36,.16]),('basket_right',[1.154,.24,.87],[.012,.36,.16]),('basket_front',[1.02,.066,.87],[.28,.012,.16]),('basket_back',[1.02,.414,.87],[.28,.012,.16])]:objects.append(box(stage,name,c,s))
        # Conservative target collision proxy; later grasp planning must manage target contact separately.
        objects.append(box(stage,'target_can',[.76,-.22,.832],[.066,.066,.10]))
        for name,point,color in [('PlaceGoal',[1.02,.24,.86],(0.,.9,.8))]:
            marker=UsdGeom.Sphere.Define(stage,ROOT+'/'+name);marker.CreateRadiusAttr(.012);marker.CreateDisplayColorAttr([Gf.Vec3f(*color)]);UsdGeom.XformCommonAPI(marker).SetTranslate(Gf.Vec3d(*point))
        REPORT={'assets':{'table':table,'target':target,'basket':basket},'obstacles':objects,'place_position_m':[1.02,.24,.86],'robot_commands_enabled':False,'object_dynamic':False,'note':'Static setup only; no grasp/contact success claimed'}
        DONE=True;START=time.monotonic()
    REPORT['wall_time_unix']=time.time()
    path=Path('/tmp/rby1_workcell_state.json');path.with_suffix('.tmp').write_text(json.dumps(REPORT));os.replace(path.with_suffix('.tmp'),path)

if __name__=='__main__':
    from tools.context import PROJECT_ROOT
    ASSETS=PROJECT_ROOT/'vendor/rby1-sim-isaac/assets/research_environment'
    stage=Usd.Stage.CreateInMemory();update(stage)
    text=stage.Flatten().ExportToString().replace(str(ASSETS),'/opt/rby1-sim-isaac/assets/research_environment')
    output=Usd.Stage.CreateInMemory();output.GetRootLayer().ImportFromString(text);output.GetRootLayer().Export(str(ASSETS/'workcell.usd'))
    (ASSETS/'workcell_manifest.json').write_text(json.dumps(REPORT,indent=2))
