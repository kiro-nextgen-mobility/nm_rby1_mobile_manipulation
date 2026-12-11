"""Camera-specific render identities and direct RGB-D RAM publication."""
import time,json,runpy
from pathlib import Path
import numpy as np
TRANSPORT=runpy.run_path(str(Path(__file__).parent/'rgbd_transport.py'))
S={}
POLICY_PATH=Path('/dev/shm/rby1_rgbd_render_policy.json')

def render_enabled(sensor):
    """Suspend only RGB-D render products while a frozen-target task owns them.

    A short renewable lease restores live perception if the task process dies.
    Physics, contact reports and the operator viewport are independent.
    """
    now=time.time();policy={}
    try:
        stat=POLICY_PATH.stat();signature=(stat.st_mtime_ns,stat.st_size)
        if signature!=S.get('policy_signature'):
            S['policy']=json.loads(POLICY_PATH.read_text());S['policy_signature']=signature
        policy=S['policy']
    except (OSError,ValueError):pass
    active=policy.get('active_camera_ids');valid=isinstance(active,list) and all(type(x) is int and x in (1,2,3,4) for x in active)
    leased=valid and isinstance(policy.get('expires_wall_time_unix'),(int,float)) and policy['expires_wall_time_unix']>now
    # Optional operator-preview setting; sensor pixels and physics are unchanged.
    if S['table_id']==1:
        resolution=policy.get('preview_resolution_wh') if leased else None
        bounded=isinstance(resolution,list) and len(resolution)==2 and all(type(x) is int for x in resolution) and 320<=resolution[0]<=1920 and 240<=resolution[1]<=1080
        if bounded and tuple(resolution)!=S.get('preview_resolution'):
            from omni.kit.viewport.utility import get_active_viewport
            viewport=get_active_viewport()
            if 'preview_original' not in S:S['preview_original']=viewport.resolution
            viewport.resolution=tuple(resolution);S.update(preview_resolution=tuple(resolution),preview_viewport=viewport)
        elif not bounded and 'preview_original' in S:
            S['preview_viewport'].resolution=S.pop('preview_original');S.pop('preview_resolution',None)
    enabled=not leased or S['table_id'] in active
    if enabled!=S.get('render_enabled',True):
        if not enabled and policy.get('release_render_products') is True:
            S['render_enabled']=False;S['suspended_annotators']=list(sensor.annotators)
            S['observer']=None;S['reference'].detach([sensor._hydra_texture.path])
            sensor._invalidate_sensor();S['render_product_released']=True
        elif enabled and S.get('render_product_released'):
            sensor._initialize_sensor(S.pop('suspended_annotators'))
            sensor._subscribe_to_render_events();bind_render_reference(sensor)
            S.update(render_product_released=False,last_key=None,poses=[])
        else:sensor._hydra_texture.hydra_texture.set_updates_enabled(enabled)
        S['render_enabled']=enabled;S['pending']=None
    token=(policy.get('id'),enabled)
    if token!=S.get('policy_ack'):
        dest=POLICY_PATH.parent/f"rby1_rgbd_render_policy_camera{S['table_id']}.json"
        temporary=dest.with_suffix('.tmp');temporary.write_text(json.dumps(dict(id=policy.get('id'),camera_id=S['table_id'],render_enabled=enabled,render_product_released=S.get('render_product_released',False),wall_time_unix=now,preview_resolution_wh=S.get('preview_resolution'))));temporary.replace(dest);S['policy_ack']=token
    return enabled

def bind_render_reference(sensor):
    import omni.replicator.core as rep
    import carb.eventdispatcher,omni.usd
    import omni.syntheticdata._syntheticdata as sd
    import omni.graph.core as og
    ref=rep.AnnotatorRegistry.get_annotator('ReferenceTime');ref.attach([sensor._hydra_texture.path])
    interface=sd.acquire_syntheticdata_interface();controller=og.Controller();graph=controller.graph('/Render/PostProcess/SDGPipeline');product_path=sensor._hydra_texture.path
    S['reference']=ref
    def rendered(event):
        if not S.get('render_enabled',True):return
        parsed=interface.parse_rendered_simulation_event(event['product_path_handle'],event['results'])
        if parsed[0]!=product_path:return
        controller.evaluate_sync(graph_id=graph)
        stamp=ref.get_data()
        if isinstance(stamp,dict) and stamp.get('referenceTimeDenominator'):S['pending']=dict(stamp)
    S['observer']=carb.eventdispatcher.get_eventdispatcher().observe_event(event_name=omni.usd.get_context().stage_rendering_event_name(omni.usd.StageRenderingEventType.NEW_FRAME,True),on_event=rendered,observer_name=f'rby1.table{S["table_id"]}.rgbd')

def initialize(sensor,table_id,stream_path=None):
    S.update(reference=None,pending=None,last_key=None,writer=None,count=0,last_report=0.,table_id=table_id,times=[],poses=[],stream_path=stream_path or f'/dev/shm/rby1_table{table_id}_rgbd_v1')
    bind_render_reference(sensor)


def process(sensor,metadata):
    if not render_enabled(sensor):return
    from isaacsim.core.simulation_manager import SimulationManager
    now_sim=SimulationManager.get_simulation_time();S['poses'].append((now_sim,dict(metadata)));S['poses']=S['poses'][-500:]
    stamp=S['pending'];S['pending']=None
    if not stamp:return
    key=(int(stamp['referenceTimeNumerator']),int(stamp['referenceTimeDenominator']))
    if key==S['last_key']:return
    start=time.perf_counter();rgb,_=sensor.get_data('rgb');depth,_=sensor.get_data('distance_to_image_plane')
    if rgb is None or depth is None:return
    rgb=rgb.numpy() if hasattr(rgb,'numpy') else np.asarray(rgb);depth=depth.numpy() if hasattr(depth,'numpy') else np.asarray(depth)
    rgb=np.ascontiguousarray(rgb[:,:,:3],dtype=np.uint8);depth=np.ascontiguousarray(np.squeeze(depth),dtype=np.float32)
    interface=SimulationManager._simulation_manager_interface;capture=float(interface.get_simulation_time_at_time(key));source_wall=float(interface.get_system_time_at_time(key))
    pose_sim,pose=min(S['poses'],key=lambda p:abs(p[0]-capture));metadata=dict(pose,capture_sim_time_s=capture,source_system_time_s=source_wall,frame_key=list(key),pose_capture_delta_sim_s=abs(pose_sim-capture),pose_source='Nearest fixed-camera USD extrinsics sampled by render simulation time',wall_time_unix=time.time(),transport='shared_memory',head_camera_used=False)
    if S['writer'] is None:S['writer']=TRANSPORT['RGBDWriter'](S['stream_path'],rgb.shape)
    S['writer'].publish(rgb,depth,metadata);S['last_key']=key;S['count']+=1
    wall=time.time();S['times'].append((wall,time.perf_counter()-start));S['times']=S['times'][-300:]
    if wall-S['last_report']>1:
        S['last_report']=wall;times=S['times'];report={'wall_time_unix':wall,'frames':S['count'],'table_id':S['table_id'],'transport':'shared_memory','continuous_image_file_writes':False,'main_thread_ms_p95':float(np.percentile([x[1]*1000 for x in times],95)),'observed_wall_fps':(len(times)-1)/(times[-1][0]-times[0][0]) if len(times)>1 else 0.}
        p=Path(f"/tmp/rby1_table{S['table_id']}_stream_health.json");p.with_suffix('.tmp').write_text(json.dumps(report));p.with_suffix('.tmp').replace(p)

    return rgb,depth,metadata
