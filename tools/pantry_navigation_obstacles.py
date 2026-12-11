"""Static asset-backed transit obstacles, included in native pantry occupancy."""
import json,shutil,math,os
from pathlib import Path
import numpy as np
from pxr import Usd,UsdGeom,UsdShade,UsdPhysics,Sdf,Gf
from tools.context import PROJECT_ROOT
CONFIG=PROJECT_ROOT/'assets/scenes/pantry/navigation_obstacles.json'

def isaac_props_root():
 return Path(os.environ.get('RBY1_ISAAC_ASSET_ROOT',str(Path.home()/'isaacsim_assets/Assets/Isaac/4.5/Isaac/Props'))).expanduser()

def copy_source_assets(assets,props_root=None):
 src=(Path(props_root) if props_root is not None else isaac_props_root()).parent/'Environments/Hospital';dest=Path(assets)/'Hospital';(dest/'Props').mkdir(parents=True,exist_ok=True);(dest/'Materials/Textures').mkdir(parents=True,exist_ok=True)
 shutil.copy2(src/'Props/SM_SupplyCart_03a.usd',dest/'Props/SM_SupplyCart_03a.usd')
 for f in ['TX_SupplyCart_03a_ALB.png','TX_SupplyCart_03a_NRM.png','TX_SupplyCart_03a_RMA.png']:shutil.copy2(src/'Materials/Textures'/f,dest/'Materials/Textures'/f)
 shutil.copy2(src/'Materials/MI_Door_01a.mdl',dest/'Materials/MI_Door_01a.mdl')

def add(stage,assets):
 if not CONFIG.exists():return []
 cfg=json.loads(CONFIG.read_text());reports=[]
 for item in cfg['obstacles']:
  name=item['id'];base='/World/Pantry/NavigationObstacles/'+name
  if stage.GetPrimAtPath(base):stage.RemovePrim(base)
  root=UsdGeom.Xform.Define(stage,base);src=assets/'Hospital/Props'/item['asset'];p=stage.DefinePrim(base+'/Asset','Xform');p.GetReferences().AddReference(str(src));source=Usd.Stage.Open(str(src));bounds=UsdGeom.BBoxCache(0,['default','render']).ComputeWorldBound(source.GetDefaultPrim()).ComputeAlignedRange();lo=np.array(bounds.GetMin());hi=np.array(bounds.GetMax());yaw=math.radians(item['yaw_deg']);R=np.array([[math.cos(yaw),-math.sin(yaw),0],[math.sin(yaw),math.cos(yaw),0],[0,0,1]]);m=np.eye(4);m[:3,:3]=R;m[:3,3]=np.r_[item['xy_m'],0]-R@np.array([(lo[0]+hi[0])/2,(lo[1]+hi[1])/2,lo[2]]);root.MakeMatrixXform().Set(Gf.Matrix4d(m.T.tolist()))
  mat=UsdShade.Material.Define(stage,base+'/Preview');sh=UsdShade.Shader.Define(stage,base+'/Preview/Shader');sh.CreateIdAttr('UsdPreviewSurface');sh.CreateInput('roughness',Sdf.ValueTypeNames.Float).Set(.65);uv=UsdShade.Shader.Define(stage,base+'/Preview/UV');uv.CreateIdAttr('UsdPrimvarReader_float2');uv.CreateInput('varname',Sdf.ValueTypeNames.Token).Set('st');tex=UsdShade.Shader.Define(stage,base+'/Preview/Albedo');tex.CreateIdAttr('UsdUVTexture');tex.CreateInput('file',Sdf.ValueTypeNames.Asset).Set(str(assets/'Hospital/Materials/Textures/TX_SupplyCart_03a_ALB.png'));tex.CreateInput('sourceColorSpace',Sdf.ValueTypeNames.Token).Set('sRGB');tex.CreateInput('st',Sdf.ValueTypeNames.Float2).ConnectToSource(uv.ConnectableAPI(),'result');sh.CreateInput('diffuseColor',Sdf.ValueTypeNames.Color3f).ConnectToSource(tex.ConnectableAPI(),'rgb');mat.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(),'surface');UsdShade.MaterialBindingAPI.Apply(p).Bind(mat,UsdShade.Tokens.strongerThanDescendants)
  for child in list(Usd.PrimRange(p)):
   if child.HasAPI(UsdPhysics.CollisionAPI):UsdPhysics.CollisionAPI(child).CreateCollisionEnabledAttr(False)
  size=hi-lo;col=UsdGeom.Cube.Define(stage,base+'/ConservativeCollision');col.CreateSizeAttr(1.);api=UsdGeom.XformCommonAPI(col);api.SetTranslate(Gf.Vec3d(*map(float,(lo+hi)/2)));api.SetScale(Gf.Vec3f(*map(float,size)));col.MakeInvisible();UsdPhysics.CollisionAPI.Apply(col.GetPrim()).CreateCollisionEnabledAttr(True)
  reports.append(dict(item,prim_path=base,source_size_m=size.tolist(),collision='static conservative full-cart bounds'))
 return reports

def main():
 assets=PROJECT_ROOT/'vendor/rby1-sim-isaac/assets/research_environment';copy_source_assets(assets)
 stage=Usd.Stage.Open(str(assets/'pantry/scene.usd'));report=add(stage,assets);text=stage.Flatten().ExportToString().replace(str(assets),'/opt/rby1-sim-isaac/assets/research_environment');stage=Usd.Stage.CreateInMemory();stage.GetRootLayer().ImportFromString(text);stage.GetRootLayer().Export(str(assets/'pantry/scene.usd'));(assets/'pantry/navigation_obstacles.json').write_text(json.dumps(report,indent=2));print(json.dumps(report,indent=2))
if __name__=='__main__':main()
