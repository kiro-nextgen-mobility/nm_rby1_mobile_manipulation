"""Bake scenario 1 separately from the pantry architecture and tabletop baseline."""
import json
from pathlib import Path
import numpy as np
from pxr import Usd,UsdGeom,UsdPhysics,UsdShade,Gf,Sdf
from tools import build_workcell_assets as a
from tools.context import PROJECT_ROOT

def main():
    assets=PROJECT_ROOT/'vendor/rby1-sim-isaac/assets/research_environment'
    cfg=json.loads((assets/'pantry/scenario1.json').read_text())
    a.ASSETS=assets;a.ROOT='/World/PantryScenario1'
    stage=Usd.Stage.CreateInMemory();stage.SetDefaultPrim(UsdGeom.Xform.Define(stage,a.ROOT).GetPrim())
    UsdGeom.SetStageUpAxis(stage,UsdGeom.Tokens.z);UsdGeom.SetStageMetersPerUnit(stage,1.)
    can=cfg['can'];center=can['center_m'];size=can['size_m']
    visual=a.asset(stage,'TargetCan',Path('YCB/005_tomato_soup_can.usd'),size,center[:2],center[2]-size[2]/2)
    if visual is None:raise RuntimeError('Can asset missing')
    # Keep the rigid body in metric coordinates; visual reference owns its scale.
    body=UsdGeom.Xform.Define(stage,a.ROOT+'/CanBody');UsdGeom.XformCommonAPI(body).SetTranslate(Gf.Vec3d(*center))
    layer=stage.GetRootLayer();Sdf.CopySpec(layer,Sdf.Path(a.ROOT+'/TargetCan'),layer,Sdf.Path(a.ROOT+'/CanBody/Visual'))
    prim=stage.GetPrimAtPath(a.ROOT+'/CanBody/Visual');xf=UsdGeom.Xformable(prim);m=xf.GetLocalTransformation();m.SetTranslateOnly(m.ExtractTranslation()-Gf.Vec3d(*center));xf.MakeMatrixXform().Set(m)
    stage.RemovePrim(a.ROOT+'/TargetCan')
    UsdPhysics.RigidBodyAPI.Apply(body.GetPrim());UsdPhysics.MassAPI.Apply(body.GetPrim()).CreateMassAttr(can['mass_kg'])
    col=UsdGeom.Cylinder.Define(stage,a.ROOT+'/CanBody/Collision');col.CreateRadiusAttr(size[0]/2);col.CreateHeightAttr(size[2]);col.CreateAxisAttr('Z');col.CreateVisibilityAttr('invisible');UsdPhysics.CollisionAPI.Apply(col.GetPrim())
    test=cfg.get('color_discrimination_test',{})
    if test.get('enabled'):
        blue_path=a.ROOT+'/BlueCanBody'
        Sdf.CopySpec(layer,body.GetPath(),layer,Sdf.Path(blue_path))
        UsdGeom.Xformable(stage.GetPrimAtPath(blue_path)).MakeMatrixXform().Set(Gf.Matrix4d(1.).SetTranslate(Gf.Vec3d(*test['blue_center_m'])))
        for path,color in [(str(body.GetPath()),(.75,.025,.02)),(blue_path,(.02,.10,.80))]:
            points=[];faces=[];segments=64
            for i in range(segments):
                angle=2*np.pi*i/segments
                for z0 in (-.041,.041):points.append(Gf.Vec3f(.0332*np.cos(angle),.0332*np.sin(angle),z0))
            for i in range(segments):
                j=(i+1)%segments;faces.extend([2*i,2*j,2*j+1,2*i+1])
            mesh=UsdGeom.Mesh.Define(stage,path+'/ColorSleeve');mesh.CreatePointsAttr(points);mesh.CreateFaceVertexCountsAttr([4]*segments);mesh.CreateFaceVertexIndicesAttr(faces);mesh.CreateSubdivisionSchemeAttr('none');mesh.CreateDoubleSidedAttr(True)
            mat=UsdShade.Material.Define(stage,path+'/SleeveMaterial');shader=UsdShade.Shader.Define(stage,path+'/SleeveMaterial/Preview');shader.CreateIdAttr('UsdPreviewSurface');shader.CreateInput('diffuseColor',Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color));shader.CreateInput('roughness',Sdf.ValueTypeNames.Float).Set(.4);mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(),'surface');UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(mat,UsdShade.Tokens.strongerThanDescendants)
    box=cfg['box'];sx,sy,sz=box['size_m'];x,y=box['center_xy_m'];bottom=box['bottom_m'];z=bottom+sz/2;w=.012;b=.016
    basket=a.asset(stage,'PlaceBox',Path('KLT_Bin/small_KLT_visual.usd'),[sx,sy,sz],[x,y],bottom)
    if basket is None:raise RuntimeError('Box asset missing')
    obstacles=[]
    for name,c,s in [('box_bottom',[x,y,bottom+b/2],[sx,sy,b]),('box_left',[x-sx/2+w/2,y,z],[w,sy,sz]),('box_right',[x+sx/2-w/2,y,z],[w,sy,sz]),('box_front',[x,y-sy/2+w/2,z],[sx,w,sz]),('box_back',[x,y+sy/2-w/2,z],[sx,w,sz])]:
        obstacles.append(a.box(stage,name,c,s))
    text=stage.Flatten().ExportToString().replace(str(assets),'/opt/rby1-sim-isaac/assets/research_environment')
    out=Usd.Stage.CreateInMemory();out.GetRootLayer().ImportFromString(text);out.GetRootLayer().Export(str(assets/'pantry/scenario1.usd'))
    report={'scenario':cfg,'can_body_path':a.ROOT+'/CanBody','box':basket,'obstacles':obstacles,'color_discrimination_test':test,'can_dynamic':True,'attachment':False,'pick_place_verified':False}
    (assets/'pantry/scenario1_manifest.json').write_text(json.dumps(report,indent=2))
    print('Scenario baked: dynamic YCB can and open KLT box, five wall/bottom colliders.')
if __name__=='__main__':main()
