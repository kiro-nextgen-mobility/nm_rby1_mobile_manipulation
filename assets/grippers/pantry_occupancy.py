"""Native map of a temporary environment-only physics snapshot; never modify live robot."""
import asyncio,json,time,traceback
from pathlib import Path
import numpy as np
from pxr import Usd,UsdGeom,UsdPhysics,Sdf,Gf
TASK=None
async def generate(stage):
    import omni.kit.app,omni.usd,omni.physx
    from isaacsim.core.utils.extensions import enable_extension
    out=Path('/tmp/rby1_pantry_occupancy');out.mkdir(exist_ok=True)
    root='/World/_OccupancySnapshot';offset=np.array([100.,0.,0.])
    try:
        enable_extension('isaacsim.asset.gen.omap')
        from isaacsim.asset.gen.omap.bindings import _omap
        # Preserve composed pantry geometry, furniture poses and collision proxies,
        # but never include robot, manipulation props, sensor stands or ground plane.
        flat=stage.Flatten();Sdf.CopySpec(flat,Sdf.Path('/World/Pantry'),stage.GetRootLayer(),Sdf.Path(root))
        snapshot=stage.GetPrimAtPath(root)
        for prim in Usd.PrimRange(snapshot):
            if prim.IsA(UsdPhysics.Joint):prim.SetActive(False)
            for schema in (UsdPhysics.ArticulationRootAPI,UsdPhysics.RigidBodyAPI,UsdPhysics.MassAPI):
                if prim.HasAPI(schema):prim.RemoveAPI(schema)
        UsdGeom.Xformable(snapshot).AddTranslateOp(opSuffix='mapOffset').Set(Gf.Vec3d(*offset))
        UsdGeom.Imageable(snapshot).MakeInvisible()
        for _ in range(10):await omni.kit.app.get_app().next_update_async()
        generator=_omap.Generator(omni.physx.get_physx_interface(),omni.usd.get_context().get_stage_id())
        generator.update_settings(.05,1.,0.,.5)
        generator.set_transform((104.,-1.,.4),(-5.2,-3.2,-.35),(5.2,5.2,1.2))
        generator.generate2d()
        occupied=np.array(generator.get_occupied_positions(),dtype=float).reshape(-1,3)-offset
        free=np.array(generator.get_free_positions(),dtype=float).reshape(-1,3)-offset
        dims=list(generator.get_dimensions());bounds=[(np.asarray(generator.get_min_bound())-offset).tolist(),(np.asarray(generator.get_max_bound())-offset).tolist()]
        if len(occupied)==0:raise RuntimeError('Native scene query returned no obstacles; refusing an empty map')
        np.savez(out/'native_cells.npz',occupied_world=occupied,free_world=free,buffer=np.asarray(generator.get_buffer()),dimensions=dims)
        (out/'result.json').write_text(json.dumps({'ok':True,'engine':'isaacsim.asset.gen.omap.bindings._omap.Generator.generate2d','resolution_m':.05,'seed_world_m':[4,-1,.4],'requested_world_bounds_m':[[-1.2,-4.2,.05],[9.2,4.2,1.6]],'native_bounds':bounds,'dimensions':dims,'occupied_count':len(occupied),'free_count':len(free),'method':'Environment-only composed pantry snapshot translated +100m in X for physics scene-query isolation, then cells translated back. Live robot collision attributes never modified.','snapshot_source':'/World/Pantry','snapshot_offset_m':offset.tolist(),'excluded_roots':['/World/RBY1','/World/PantryTwoTables','/World/ResearchSensors'],'wall_time_unix':time.time()},indent=2))
    except Exception:
        (out/'result.json').write_text(json.dumps({'ok':False,'error':traceback.format_exc()}))
    finally:
        if stage.GetPrimAtPath(root):stage.RemovePrim(root)
        (out/'restored.json').write_text(json.dumps({'snapshot_removed':True,'live_robot_unchanged':True,'done':True}))
def update(stage):
    global TASK
    request=Path('/tmp/rby1_generate_occupancy')
    if request.exists() and (TASK is None or TASK.done()):
        request.unlink()
        import runpy
        TASK=asyncio.ensure_future(runpy.run_path(__file__)['generate'](stage))
