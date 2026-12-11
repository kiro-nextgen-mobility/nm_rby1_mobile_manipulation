"""Fixed shelf-mounted sink RGB-D camera and passive scene telemetry. No SDK goals."""
import json
import os
import runpy
import time
from pathlib import Path

import numpy as np
from pxr import Gf, UsdGeom, UsdPhysics

ASSETS = Path(__file__).parent.parent/'research_environment/pantry/sink_station'
STATE = {}
REPLACED_COLLIDERS = ('/World/Pantry/Collisions/KitchenCabinet', '/World/Pantry/Collisions/SinkFaucet')


def mount(stage):
    config = ASSETS/'config.json'
    if not config.exists(): return
    cfg = json.loads(config.read_text())
    if not cfg.get('enabled'): return
    root = stage.DefinePrim(cfg['root'], 'Xform')
    root.GetReferences().AddReference(str(ASSETS/'station.usd'))
    stage.Load(cfg['root'])
    for path in cfg['remove_prims']:
        prim = stage.GetPrimAtPath(path)
        if prim: prim.SetActive(False)
    for path in REPLACED_COLLIDERS:
        prim = stage.GetPrimAtPath(path)
        if prim: UsdPhysics.CollisionAPI(prim).CreateCollisionEnabledAttr(False)


def update(stage):
    if not STATE:
        if not (ASSETS/'config.json').exists(): return
        cfg = json.loads((ASSETS/'config.json').read_text())
        if not cfg.get('enabled'): return
        if not stage.GetPrimAtPath(cfg['root']):
            raise RuntimeError('Sink station must be mounted before physics initialization')
        from isaacsim.sensors.experimental.rtx import RtxCamera, CameraSensor
        camera = RtxCamera(cfg['camera']['path'], tick_rate=cfg['camera']['requested_rate_hz'],
                           reset_xform_op_properties=False)
        width, height = cfg['camera']['resolution_wh']
        sensor = CameraSensor(camera, resolution=(height, width), annotators=['rgb', 'distance_to_image_plane'])
        pose = np.eye(4); pose[:3, 3] = cfg['camera']['position_world_m']
        UsdGeom.Xformable(stage.GetPrimAtPath(cfg['camera']['path'])).MakeMatrixXform().Set(Gf.Matrix4d(pose.T.tolist()))
        stream = runpy.run_path(str(Path(__file__).parent/'table_camera_stream.py'))
        stream['initialize'](sensor, 3, stream_path=cfg['camera']['transport_path'])
        from isaacsim.core.prims import SingleRigidPrim
        bodies = {}
        for fruit in cfg['fruits']:
            body = SingleRigidPrim(cfg['root']+'/Fruits/'+fruit['id'], name='sink_'+fruit['id'])
            body.initialize(); bodies[fruit['id']] = body
        STATE.update(config=cfg, sensor=sensor, stream=stream, pose=pose.tolist(),
                     bodies=bodies, last_report=0., frames=0, snapshot=None)
    cfg = STATE['config']; width, height = cfg['camera']['resolution_wh']
    camera = UsdGeom.Camera(stage.GetPrimAtPath(cfg['camera']['path']))
    fx = width*camera.GetFocalLengthAttr().Get()/camera.GetHorizontalApertureAttr().Get()
    fy = height*camera.GetFocalLengthAttr().Get()/camera.GetVerticalApertureAttr().Get()
    metadata = dict(camera_id='sink', camera_path=cfg['camera']['path'],
                    world_from_camera_usd=STATE['pose'], resolution_wh=[width, height],
                    intrinsics=[[fx, 0, width/2], [0, fy, height/2], [0, 0, 1]],
                    requested_rate_hz=cfg['camera']['requested_rate_hz'],
                    depth_model='Ideal RGB-aligned simulation depth', purpose='sink fruit and wash basket')
    frame = STATE['stream']['process'](STATE['sensor'], metadata)
    if frame is not None: STATE['frames'] += 1
    request = Path('/dev/shm/rby1_sink_snapshot_request.json')
    if request.exists():
        data = json.loads(request.read_text()); request.unlink()
        if not isinstance(data.get('id'), str) or not data['id'].replace('_', '').replace('-', '').isalnum():
            raise ValueError('Invalid sink snapshot ID')
        STATE['snapshot'] = data['id']
    if frame is not None and STATE['snapshot']:
        # Explicit QA snapshots only; perception runs through shared memory.
        from PIL import Image
        dest = Path('/tmp/rby1_sink_snapshots')/STATE['snapshot']; dest.mkdir(parents=True, exist_ok=True)
        rgb, depth, meta = frame
        Image.fromarray(rgb).save(dest/'rgb.png'); np.save(dest/'depth_m.npy', depth)
        (dest/'state.json').write_text(json.dumps(meta)); STATE['snapshot'] = None
    # Manipulation slip checks compare these poses with fresh TCP feedback.
    # A one-second setup-only report falsely appears as centimetres of slip.
    if time.monotonic()-STATE['last_report'] < .02: return
    STATE['last_report'] = time.monotonic()
    measured = []
    for fruit in cfg['fruits']:
        body = STATE['bodies'][fruit['id']]; position, orientation = body.get_world_pose()
        measured.append(dict(id=fruit['id'], position_world_m=np.asarray(position).tolist(),
                             orientation_wxyz=np.asarray(orientation).tolist(),
                             kinematic_enabled=UsdPhysics.RigidBodyAPI(stage.GetPrimAtPath(cfg['root']+'/Fruits/'+fruit['id'])).GetKinematicEnabledAttr().Get(),
                             linear_velocity_m_s=np.asarray(body.get_linear_velocity()).tolist()))
    from isaacsim.core.api import World
    report = dict(wall_time_unix=time.time(), simulation_time_s=float(World.instance().current_time),
                  pose_reporting_interval_wall_s=.02,camera=metadata, published_frames=STATE['frames'],
                  fruits=measured, basket=cfg['basket'],
                  counter_cups_removed=all(not stage.GetPrimAtPath(p).IsActive() for p in cfg['remove_prims']),
                  robot_commands_enabled=False, grasp_verified=False)
    dest = Path('/dev/shm/rby1_sink_station_state.json')
    temporary = dest.with_suffix('.tmp'); temporary.write_text(json.dumps(report)); os.replace(temporary, dest)
