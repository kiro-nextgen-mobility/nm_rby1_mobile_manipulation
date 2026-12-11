"""Visible warm bulbs and physical lights for pantry fixtures (metres, Z up)."""
from pxr import UsdGeom, UsdLux, UsdShade, Sdf, Gf

def add_fixture_lighting(stage):
    root='/World/Pantry/Lights'
    mat=UsdShade.Material.Define(stage,root+'/WarmBulbMaterial')
    shader=UsdShade.Shader.Define(stage,str(mat.GetPath())+'/Surface')
    shader.CreateIdAttr('UsdPreviewSurface')
    shader.CreateInput('diffuseColor',Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(1.,.78,.43))
    shader.CreateInput('emissiveColor',Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(5.,3.3,1.5))
    mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(),'surface')
    for i,x in enumerate((1.3,4.2,6.9)):
        bulb=UsdGeom.Cylinder.Define(stage,root+'/PendantBulb'+str(i))
        bulb.CreateRadiusAttr(.16);bulb.CreateHeightAttr(.008)
        UsdGeom.XformCommonAPI(bulb).SetTranslate(Gf.Vec3d(x,1.35,1.948))
        UsdShade.MaterialBindingAPI.Apply(bulb.GetPrim()).Bind(mat)
        light=UsdLux.DiskLight.Define(stage,root+'/PendantLight'+str(i))
        light.CreateRadiusAttr(.15);light.CreateIntensityAttr(800.)
        light.CreateEnableColorTemperatureAttr(True);light.CreateColorTemperatureAttr(3000.)
        UsdGeom.XformCommonAPI(light).SetTranslate(Gf.Vec3d(x,1.35,1.935))
    bulb=UsdGeom.Sphere.Define(stage,root+'/FloorLampBulb');bulb.CreateRadiusAttr(.025)
    UsdGeom.XformCommonAPI(bulb).SetTranslate(Gf.Vec3d(.32,-1.23,1.40))
    UsdShade.MaterialBindingAPI.Apply(bulb.GetPrim()).Bind(mat)
    light=UsdLux.SphereLight.Define(stage,root+'/FloorLampLight');light.CreateRadiusAttr(.03);light.CreateIntensityAttr(500.)
    light.CreateEnableColorTemperatureAttr(True);light.CreateColorTemperatureAttr(3000.)
    UsdGeom.XformCommonAPI(light).SetTranslate(Gf.Vec3d(.32,-1.23,1.38))
