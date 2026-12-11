"""Build the shelf-camera/three-fruit sink station, without commanding a robot."""
import json
import os
import shutil
from pathlib import Path

import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade

from tools.context import PROJECT_ROOT

CONFIG = PROJECT_ROOT/'assets/scenes/pantry/scenarios/03_sink_fruit_station.json'
ASSETS = PROJECT_ROOT/'vendor/rby1-sim-isaac/assets/research_environment'


def preview(stage, path, color, texture=None):
    mat = UsdShade.Material.Define(stage, path)
    shader = UsdShade.Shader.Define(stage, path+'/Shader')
    shader.CreateIdAttr('UsdPreviewSurface')
    shader.CreateInput('diffuseColor', Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color))
    shader.CreateInput('roughness', Sdf.ValueTypeNames.Float).Set(.47)
    if texture:
        uv = UsdShade.Shader.Define(stage, path+'/UV')
        uv.CreateIdAttr('UsdPrimvarReader_float2')
        uv.CreateInput('varname', Sdf.ValueTypeNames.Token).Set('st')
        tex = UsdShade.Shader.Define(stage, path+'/Albedo')
        tex.CreateIdAttr('UsdUVTexture')
        tex.CreateInput('file', Sdf.ValueTypeNames.Asset).Set(Sdf.AssetPath(str(texture)))
        tex.CreateInput('sourceColorSpace', Sdf.ValueTypeNames.Token).Set('sRGB')
        tex.CreateInput('st', Sdf.ValueTypeNames.Float2).ConnectToSource(uv.ConnectableAPI(), 'result')
        shader.GetInput('diffuseColor').ConnectToSource(tex.ConnectableAPI(), 'rgb')
    mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), 'surface')
    return mat


def bounds(prim):
    b = UsdGeom.BBoxCache(0, ['default', 'render']).ComputeWorldBound(prim).ComputeAlignedRange()
    return np.array(b.GetMin()), np.array(b.GetMax())


def build(config_path=CONFIG):
    cfg = json.loads(Path(config_path).read_text())
    from tools.check_sink_basket_layout import audit
    layout_audit = audit(cfg)
    if not layout_audit['passed']:
        raise ValueError('Basket must fit inside the native basin near its floor: ' + json.dumps(layout_audit))
    source = PROJECT_ROOT/'assets/scenes/pantry/object_assets/Fruit'
    isaac = Path(os.environ.get('RBY1_ISAAC_ASSET_ROOT', str(Path.home()/'isaacsim_assets/Assets/Isaac/4.5/Isaac/Props')))
    native = isaac.parents[1]/'NVIDIA/Assets/ArchVis/Residential/Food/Fruit'
    lime = source/'Lime01'; (lime/'Textures').mkdir(parents=True, exist_ok=True)
    shutil.copy2(native/'Lime01.usd', lime/'Lime01.usd')
    for name in ('Lime01_A.png', 'Lime01_N.png', 'Lime01_R.png'):
        shutil.copy2(native/'Textures'/name, lime/'Textures'/name)
    for fruit in cfg['fruits']:
        name = fruit['asset'].split('/')[0]
        shutil.copytree(source/name, ASSETS/'Fruit'/name, dirs_exist_ok=True)
        # Licensed asset-pack files can be owner-only; the simulator runs as a
        # different container UID and needs read access to USD and textures.
        for path in [ASSETS/'Fruit'/name, *(ASSETS/'Fruit'/name).rglob('*')]:
            path.chmod(path.stat().st_mode | (0o555 if path.is_dir() else 0o444))
    stage = Usd.Stage.CreateInMemory()
    root = cfg['root']; stage.SetDefaultPrim(UsdGeom.Xform.Define(stage, root).GetPrim())
    UsdGeom.SetStageUpAxis(stage, 'Z'); UsdGeom.SetStageMetersPerUnit(stage, 1.)
    dark = preview(stage, root+'/Materials/Black', (.035, .04, .045))
    ivory = preview(stage, root+'/Materials/Basket', (.79, .80, .73))
    steel = preview(stage, root+'/Materials/Steel', (.36, .38, .39))
    cabinet = preview(stage, root+'/Materials/Cabinet', (.39, .40, .35))
    collisions = []

    def box(name, center, size, material=dark, collision=False, visible=True):
        shape = UsdGeom.Cube.Define(stage, root+'/'+name); shape.CreateSizeAttr(1.)
        api = UsdGeom.XformCommonAPI(shape); api.SetTranslate(Gf.Vec3d(*map(float, center)))
        api.SetScale(Gf.Vec3f(*map(float, size)))
        UsdShade.MaterialBindingAPI.Apply(shape.GetPrim()).Bind(material)
        if not visible: shape.MakeInvisible()
        if collision:
            UsdPhysics.CollisionAPI.Apply(shape.GetPrim())
            t = np.eye(4); t[:3, 3] = center
            collisions.append(dict(id='sink_'+name.replace('/', '_'), prim_path=str(shape.GetPath()),
                                   size_m=list(map(float, size)), world_pose=t.tolist(),
                                   collision_enabled=True, rigid_body_enabled=False))
        return shape

    def bar(name, a, b, radius, material=dark):
        a, b = np.array(a), np.array(b); delta = b-a
        shape = UsdGeom.Cylinder.Define(stage, root+'/'+name)
        shape.CreateRadiusAttr(radius); shape.CreateHeightAttr(float(np.linalg.norm(delta)))
        UsdGeom.XformCommonAPI(shape).SetTranslate(Gf.Vec3d(*((a+b)/2)))
        rotation = Gf.Rotation(Gf.Vec3d(0, 0, 1), Gf.Vec3d(*delta).GetNormalized())
        UsdGeom.Xformable(shape).AddOrientOp().Set(Gf.Quatf(rotation.GetQuat()))
        UsdShade.MaterialBindingAPI.Apply(shape.GetPrim()).Bind(material)

    # A true C-shaped shelf clamp: the shelf lies between the two jaws.
    x, y, z = cfg['camera']['shelf_clamp_world_m']
    box('ShelfD455/Clamp/UpperJaw', [x, y-.025, z+.029], [.095, .10, .023], collision=True)
    box('ShelfD455/Clamp/LowerJaw', [x, y-.025, z-.028], [.095, .10, .021], collision=True)
    box('ShelfD455/Clamp/Bridge', [x, y+.035, z], [.095, .025, .085], collision=True)
    bar('ShelfD455/Clamp/Screw', [x, y-.025, z+.035], [x, y-.025, z+.085], .009, steel)
    box('ShelfD455/Clamp/Knob', [x, y-.025, z+.09], [.055, .035, .018])
    camera_pos = np.array(cfg['camera']['position_world_m'])
    points = [[x, y+.05, z-.035], [x, y+.14, z-.07], (camera_pos+[0, 0, .045]).tolist()]
    for i, (a, b) in enumerate(zip(points, points[1:])):
        bar('ShelfD455/Arm'+str(i), a, b, .017)
        joint = UsdGeom.Sphere.Define(stage, root+'/ShelfD455/Joint'+str(i)); joint.CreateRadiusAttr(.026)
        UsdGeom.XformCommonAPI(joint).SetTranslate(Gf.Vec3d(*a))
        UsdShade.MaterialBindingAPI.Apply(joint.GetPrim()).Bind(dark)
    bar('ShelfD455/CameraAdapter', camera_pos+[0, 0, .020], camera_pos+[0, 0, .050], .009)
    visual = UsdGeom.Xform.Define(stage, root+'/ShelfD455/D455')
    visual.GetPrim().GetReferences().AddReference(str(PROJECT_ROOT/'assets/sensors/realsense_d455/rsd455.usd'))
    native_cam = stage.GetPrimAtPath(str(visual.GetPath())+'/RSD455/Camera_OmniVision_OV9782_Color')
    relative, _ = UsdGeom.XformCache(0).ComputeRelativeTransform(native_cam, visual.GetPrim())
    pose = np.eye(4); pose[:3, 3] = camera_pos
    visual.MakeMatrixXform().Set(Gf.Matrix4d((pose@np.linalg.inv(np.array(relative).T)).T.tolist()))
    for prim in Usd.PrimRange(visual.GetPrim()):
        for schema in (UsdPhysics.RigidBodyAPI, UsdPhysics.MassAPI):
            if prim.HasAPI(schema): prim.RemoveAPI(schema)
        if prim.HasAPI(UsdPhysics.CollisionAPI): UsdPhysics.CollisionAPI(prim).CreateCollisionEnabledAttr(False)
    camera = UsdGeom.Camera.Define(stage, cfg['camera']['path']); source_cam = UsdGeom.Camera(native_cam)
    for name in ('HorizontalAperture', 'VerticalAperture', 'FocalLength'):
        getattr(camera, 'Create'+name+'Attr')().Set(getattr(source_cam, 'Get'+name+'Attr')().Get())
    camera.CreateClippingRangeAttr(Gf.Vec2f(.03, 10.))
    camera.MakeMatrixXform().Set(Gf.Matrix4d(pose.T.tolist()))

    # Perforated wash basket, with a separately open five-part contact envelope.
    basket = cfg['basket']; bx, by = basket['center_xy_m']; sx, sy, sz = basket['size_m']
    bz = basket['bottom_m']; wall = basket['wall_thickness_m']
    for name, center, size in [
        ('Floor', [bx, by, bz+.004], [sx, sy, .008]),
        ('Left', [bx-sx/2+wall/2, by, bz+sz/2], [wall, sy, sz]),
        ('Right', [bx+sx/2-wall/2, by, bz+sz/2], [wall, sy, sz]),
        ('Front', [bx, by-sy/2+wall/2, bz+sz/2], [sx, wall, sz]),
        ('Back', [bx, by+sy/2-wall/2, bz+sz/2], [sx, wall, sz])]:
        box('Basket/Collisions/'+name, center, size, ivory, True, False)
    for i, xx in enumerate(np.arange(bx-sx/2, bx+sx/2+.001, .018)):
        box('Basket/GridX'+str(i), [xx, by, bz+.005], [.0045, sy, .008], ivory)
    for i, yy in enumerate(np.arange(by-sy/2, by+sy/2+.001, .018)):
        box('Basket/GridY'+str(i), [bx, yy, bz+.005], [sx, .0045, .008], ivory)
    for side, yy in [('Front', by-sy/2), ('Back', by+sy/2)]:
        for i, xx in enumerate(np.linspace(bx-sx/2, bx+sx/2, 19)):
            box('Basket/'+side+'Upright'+str(i), [xx, yy, bz+sz/2], [.0045, wall, sz], ivory)
        for i, zz in enumerate(np.linspace(bz+.012, bz+sz, 6)):
            box('Basket/'+side+'Rail'+str(i), [bx, yy, zz], [sx, wall, .006], ivory)
    for side, xx in [('Left', bx-sx/2), ('Right', bx+sx/2)]:
        for i, yy in enumerate(np.linspace(by-sy/2, by+sy/2, 16)):
            box('Basket/'+side+'Upright'+str(i), [xx, yy, bz+sz/2], [wall, .0045, sz], ivory)
        for i, zz in enumerate(np.linspace(bz+.012, bz+sz, 6)):
            box('Basket/'+side+'Rail'+str(i), [xx, by, zz], [wall, sy, .006], ivory)
    for i, (center, size) in enumerate([
        ([bx, by-sy/2, bz+sz], [sx+.014, .017, .014]),
        ([bx, by+sy/2, bz+sz], [sx+.014, .017, .014]),
        ([bx-sx/2, by, bz+sz], [.017, sy+.014, .014]),
        ([bx+sx/2, by, bz+sz], [.017, sy+.014, .014])]):
        box('Basket/Rim'+str(i), center, size, ivory)
    # The legacy cabinet was one solid box beneath the entire sink. Keep the
    # cabinet footprint but open its basin cavity; otherwise released fruit
    # would hit an invisible solid at 0.84 m instead of the basket floor.
    for name, center, size in [
        ('LowerCabinet', [7.25, -3.56, .36], [2.8, .70, .72]),
        ('CabinetLeft', [6.25, -3.56, .80], [.80, .70, .16]),
        ('CabinetRight', [8.10, -3.56, .80], [1.10, .70, .16]),
        ('CabinetFront', [7.10, -3.235, .80], [.90, .035, .16]),
        ('CabinetBack', [7.10, -3.86, .80], [.90, .10, .16]),
        ('FaucetSpout', [6.912, -3.66, 1.20], [.06, .21, .28]),
        ('FaucetHandle', [6.83, -3.74, 1.07], [.05, .07, .14])]:
        shell = name.startswith('Cabinet') or name == 'LowerCabinet'
        box('SinkContact/'+name, center, size, cabinet if shell else steel, True, shell)
    objects = []
    for fruit in cfg['fruits']:
        path = root+'/Fruits/'+fruit['id']; body = UsdGeom.Xform.Define(stage, path)
        asset = stage.DefinePrim(path+'/Visual', 'Xform')
        asset.GetReferences().AddReference(str(ASSETS/'Fruit'/fruit['asset']))
        lo, hi = bounds(asset); size = np.array(fruit['size_m']); scale = size/(hi-lo)
        center = np.r_[fruit['xy_m'], cfg['support_height_m']+cfg['initial_contact_gap_m']+size[2]/2]
        transform = np.eye(4); transform[:3, :3] = np.diag(scale); transform[:3, 3] = -(lo+hi)/2*scale
        UsdGeom.Xformable(asset).MakeMatrixXform().Set(Gf.Matrix4d(transform.T.tolist()))
        UsdGeom.XformCommonAPI(body).SetTranslate(Gf.Vec3d(*center))
        meshes = []
        for prim in Usd.PrimRange(asset):
            for schema in (UsdPhysics.RigidBodyAPI, UsdPhysics.MassAPI):
                if prim.HasAPI(schema): prim.RemoveAPI(schema)
            if prim.HasAPI(UsdPhysics.CollisionAPI): UsdPhysics.CollisionAPI(prim).CreateCollisionEnabledAttr(False)
            if prim.IsA(UsdGeom.Mesh): meshes.append(prim)
        # Use the actual largest fruit mesh as convex contact geometry; stems do not create support contacts.
        mesh = max(meshes, key=lambda p: float(np.prod(bounds(p)[1]-bounds(p)[0])))
        UsdPhysics.CollisionAPI.Apply(mesh).CreateCollisionEnabledAttr(True)
        UsdPhysics.MeshCollisionAPI.Apply(mesh).CreateApproximationAttr('convexHull')
        UsdPhysics.RigidBodyAPI.Apply(body.GetPrim()).CreateKinematicEnabledAttr(False)
        UsdPhysics.MassAPI.Apply(body.GetPrim()).CreateMassAttr(fruit['mass_kg'])
        body.GetPrim().AddAppliedSchema('PhysxRigidBodyAPI')
        body.GetPrim().CreateAttribute('physxRigidBody:angularDamping', Sdf.ValueTypeNames.Float).Set(2.)
        body.GetPrim().CreateAttribute('physxRigidBody:linearDamping', Sdf.ValueTypeNames.Float).Set(.15)
        mat = preview(stage, path+'/Appearance', (.7, .5, .2), ASSETS/'Fruit'/fruit['texture'])
        UsdShade.MaterialBindingAPI.Apply(asset).Bind(mat, UsdShade.Tokens.strongerThanDescendants)
        for prim in meshes:
            binding = UsdShade.MaterialBindingAPI.Apply(prim)
            for purpose in (UsdShade.Tokens.allPurpose, UsdShade.Tokens.preview, UsdShade.Tokens.full):
                binding.Bind(mat, UsdShade.Tokens.strongerThanDescendants, purpose)
        # The support gap follows the actual collision mesh, never the decorative stem.
        low = bounds(mesh)[0][2]
        center[2] += cfg['support_height_m']+cfg['initial_contact_gap_m']-low
        UsdGeom.XformCommonAPI(body).SetTranslate(Gf.Vec3d(*center))
        objects.append(dict(fruit, prim_path=path, initial_center_world_m=center.tolist(),
                            collision_mesh=str(mesh.GetPath()), dynamic=True))
    dest = ASSETS/'pantry/sink_station'; dest.mkdir(parents=True, exist_ok=True)
    text = stage.Flatten().ExportToString().replace(str(ASSETS), '/opt/rby1-sim-isaac/assets/research_environment')
    # D455 texture/resources are embedded in its native USD; retain only the flattened stage.
    out = Usd.Stage.CreateInMemory(); out.GetRootLayer().ImportFromString(text)
    out.GetRootLayer().Export(str(dest/'station.usd'))
    manifest = dict(config=cfg, objects=objects, obstacles=collisions, camera_world_from_usd=pose.tolist(),
                    basket_layout_audit=layout_audit,
                    robot_commands_enabled=False, grasp_verified=False,
                    basket_geometry_source='Project-authored perforated wash basket; five open contact parts',
                    fruit_source='Local licensed NVIDIA ArchVis fruit assets; original albedo textures')
    (dest/'manifest.json').write_text(json.dumps(manifest, ensure_ascii=False, indent=2)+'\n')
    (dest/'config.json').write_text(json.dumps(cfg, ensure_ascii=False, indent=2)+'\n')
    print(json.dumps(dict(output=str(dest/'station.usd'), fruits=[o['id'] for o in objects],
                          camera=cfg['camera']['path'], grasp_verified=False), ensure_ascii=False))
    return manifest


if __name__ == '__main__':
    build()
