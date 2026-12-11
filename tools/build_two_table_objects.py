"""Recreate the original GitHub table membership with local NVIDIA assets."""
import json,shutil
from pathlib import Path
import numpy as np
from pxr import Usd,UsdGeom,UsdPhysics,UsdShade,Sdf,Gf
from tools.context import PROJECT_ROOT
from tools import build_workcell_assets as a

def copy_requested_fruit_assets(cfg,source,folder):
    if not any(o.get('kind')=='fruit' for o in cfg['objects']):return False
    fruit=Path(source)/'object_assets/Fruit'
    if not fruit.is_dir():raise FileNotFoundError('Fruit requested: install the licensed local Isaac Fruit assets under '+str(fruit))
    shutil.copytree(fruit,Path(folder)/'Fruit',dirs_exist_ok=True);return True

def material(stage,path,color):
    m=UsdShade.Material.Define(stage,path);s=UsdShade.Shader.Define(stage,path+'/Shader');s.CreateIdAttr('UsdPreviewSurface');s.CreateInput('diffuseColor',Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color));s.CreateInput('roughness',Sdf.ValueTypeNames.Float).Set(.45);m.CreateSurfaceOutput().ConnectToSource(s.ConnectableAPI(),'surface');return m

def main():
    folder=PROJECT_ROOT/'vendor/rby1-sim-isaac/assets/research_environment';source=PROJECT_ROOT/'assets/scenes/pantry'
    cfg=json.loads((source/'scenarios/02_two_table_objects.json').read_text());copy_requested_fruit_assets(cfg,source,folder)
    shutil.copy2(source/'scenarios/02_two_table_objects.json',folder/'pantry/two_table_objects.json')
    a.ASSETS=folder;a.ROOT=cfg['root'];stage=Usd.Stage.CreateInMemory();stage.SetDefaultPrim(UsdGeom.Xform.Define(stage,a.ROOT).GetPrim());UsdGeom.SetStageUpAxis(stage,'Z');UsdGeom.SetStageMetersPerUnit(stage,1.);obstacles=[];items=[]
    for o in cfg['objects']:
        name=o['id'];size=o['size_m'];x,y=o['xy_m'];bottom=o['bottom_m'];kind=o['kind'];path=a.ROOT+'/'+name
        if kind=='box':
            report=a.asset(stage,name,Path('KLT_Bin/small_KLT_visual.usd'),size,[x,y],bottom)
            UsdShade.MaterialBindingAPI.Apply(stage.GetPrimAtPath(path)).Bind(material(stage,path+'/Color',o['color']),UsdShade.Tokens.strongerThanDescendants)
            sx,sy,sz=size;w=.012;b=.016;z=bottom+sz/2
            for part,c,s in [('bottom',[x,y,bottom+b/2],[sx,sy,b]),('left',[x-sx/2+w/2,y,z],[w,sy,sz]),('right',[x+sx/2-w/2,y,z],[w,sy,sz]),('front',[x,y-sy/2+w/2,z],[sx,w,sz]),('back',[x,y+sy/2-w/2,z],[sx,w,sz])]:obstacles.append(a.box(stage,name+'_'+part,c,s))
        else:
            source=Path('YCB/005_tomato_soup_can.usd') if kind=='can' else Path('Fruit/Apple/Apple.usd' if name=='apple' else 'Fruit/Orange_01/Orange_01.usd')
            temporary='TargetCan' if kind=='can' else 'TemporaryFruit';report=a.asset(stage,temporary,source,size,[x,y],bottom)
            if report is None:raise RuntimeError('Missing asset: '+str(source))
            center=np.array([x,y,bottom+size[2]/2]);body=UsdGeom.Xform.Define(stage,path);UsdGeom.XformCommonAPI(body).SetTranslate(Gf.Vec3d(*center));layer=stage.GetRootLayer();Sdf.CopySpec(layer,Sdf.Path(a.ROOT+'/'+temporary),layer,Sdf.Path(path+'/Visual'));visual=UsdGeom.Xformable(stage.GetPrimAtPath(path+'/Visual'));m=visual.GetLocalTransformation();m.SetTranslateOnly(m.ExtractTranslation()-Gf.Vec3d(*center));visual.MakeMatrixXform().Set(m);stage.RemovePrim(a.ROOT+'/'+temporary);UsdPhysics.RigidBodyAPI.Apply(body.GetPrim());UsdPhysics.MassAPI.Apply(body.GetPrim()).CreateMassAttr(.1 if kind=='can' else .15)
            if kind=='can':
                col=UsdGeom.Cylinder.Define(stage,path+'/Collision');col.CreateRadiusAttr(size[0]/2);col.CreateHeightAttr(size[2]);col.CreateAxisAttr('Z')
                # Open side sleeve preserves the native can's silver top and bottom.
                points=[];indices=[];n=64
                for i in range(n):
                    angle=2*np.pi*i/n
                    for z in [-.041,.041]:points.append(Gf.Vec3f(.0332*np.cos(angle),.0332*np.sin(angle),z))
                for i in range(n):j=(i+1)%n;indices.extend([2*i,2*j,2*j+1,2*i+1])
                mesh=UsdGeom.Mesh.Define(stage,path+'/ColorSleeve');mesh.CreatePointsAttr(points);mesh.CreateFaceVertexCountsAttr([4]*n);mesh.CreateFaceVertexIndicesAttr(indices);mesh.CreateSubdivisionSchemeAttr('none');mesh.CreateDoubleSidedAttr(True);UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(material(stage,path+'/Color',o['color']))
            else:col=UsdGeom.Sphere.Define(stage,path+'/Collision');col.CreateRadiusAttr(min(size)/2)
            UsdPhysics.CollisionAPI.Apply(col.GetPrim());col.CreateVisibilityAttr('invisible')
            if kind=='fruit':
                mat=material(stage,path+'/FruitPreview',o['color']);shader=UsdShade.Shader(stage.GetPrimAtPath(path+'/FruitPreview/Shader'))
                uv=UsdShade.Shader.Define(stage,path+'/FruitPreview/UV');uv.CreateIdAttr('UsdPrimvarReader_float2');uv.CreateInput('varname',Sdf.ValueTypeNames.Token).Set('st')
                tex=UsdShade.Shader.Define(stage,path+'/FruitPreview/Albedo');tex.CreateIdAttr('UsdUVTexture')
                texture='Fruit/Apple/Textures/apple_albedo.png' if name=='apple' else 'Fruit/Orange_01/Textures/orange_fruit_basecolor.png'
                tex.CreateInput('file',Sdf.ValueTypeNames.Asset).Set(Sdf.AssetPath(str(folder/texture)));tex.CreateInput('sourceColorSpace',Sdf.ValueTypeNames.Token).Set('sRGB');tex.CreateInput('st',Sdf.ValueTypeNames.Float2).ConnectToSource(uv.ConnectableAPI(),'result');shader.GetInput('diffuseColor').ConnectToSource(tex.ConnectableAPI(),'rgb')
                UsdShade.MaterialBindingAPI.Apply(stage.GetPrimAtPath(path+'/Visual')).Bind(mat,UsdShade.Tokens.strongerThanDescendants)
                if name=='orange':
                    shader.GetInput('diffuseColor').DisconnectSource();shader.GetInput('diffuseColor').Set(Gf.Vec3f(*o['color']))
                    # Preserve fruit mesh, use only its declared spherical collision proxy.
                    for prim in Usd.PrimRange(stage.GetPrimAtPath(path+'/Visual')):
                        if prim.HasAPI(UsdPhysics.CollisionAPI):UsdPhysics.CollisionAPI(prim).CreateCollisionEnabledAttr(False)
        if kind=='can' and o.get('lying_on_side'):
            pose=UsdGeom.XformCommonAPI(body);pose.SetTranslate(Gf.Vec3d(x,y,bottom+size[0]/2));pose.SetRotate(Gf.Vec3f(0,90,float(o.get('lying_yaw_deg',0.))))
        if kind=='can' and o.get('fixed_for_perception'):
            UsdPhysics.RigidBodyAPI(body).CreateKinematicEnabledAttr(True)
        if kind=='can' and o.get('collision_model')=='native_mesh_convex_hull':
            # Reuse the original asset geometry for collision, not an ideal cylinder.
            UsdPhysics.CollisionAPI(col.GetPrim()).CreateCollisionEnabledAttr(False)
            collision_meshes=[]
            for prim in Usd.PrimRange(stage.GetPrimAtPath(path+'/Visual')):
                if prim.IsA(UsdGeom.Mesh):
                    UsdPhysics.CollisionAPI.Apply(prim).CreateCollisionEnabledAttr(True)
                    UsdPhysics.MeshCollisionAPI.Apply(prim).CreateApproximationAttr('convexHull')
                    collision_meshes.append(prim)
            if not collision_meshes:raise RuntimeError('No native can collision mesh')
            minimum=min(float(UsdGeom.BBoxCache(0,['default','render']).ComputeWorldBound(prim).ComputeAlignedRange().GetMin()[2]) for prim in collision_meshes)
            support=float(o['support_height_m']);gap=float(o.get('initial_contact_gap_m',0.))
            transform=UsdGeom.Xformable(body);m=transform.GetLocalTransformation();translation=m.ExtractTranslation();translation[2]+=support+gap-minimum;m.SetTranslateOnly(translation);transform.MakeMatrixXform().Set(m)
            if not o.get('fixed_for_perception'):UsdPhysics.RigidBodyAPI(body).CreateKinematicEnabledAttr(False)
        items.append(dict(o,prim_path=path,dynamic=kind!='box'))
    text=stage.Flatten().ExportToString().replace(str(folder),'/opt/rby1-sim-isaac/assets/research_environment');out=Usd.Stage.CreateInMemory();out.GetRootLayer().ImportFromString(text);out.GetRootLayer().Export(str(folder/'pantry'/cfg.get('asset_file','two_table_objects.usd')));(folder/'pantry/two_table_manifest.json').write_text(json.dumps({'objects':items,'obstacles':obstacles,'pick_place_verified':False},indent=2));print(f'Baked {len(items)} objects on two tables')

if __name__=='__main__':main()
