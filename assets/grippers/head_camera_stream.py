"""Latest-only RGB-D shared memory, frame identity/timestamps, optional snapshots."""
import json,os,time,struct,mmap
from pathlib import Path
from collections import deque
import numpy as np
HEADER=4096
PATH='/dev/shm/rby1_head_rgbd_v1'
S={}

def initialize(sensor):
    import omni.replicator.core as rep
    ref=rep.AnnotatorRegistry.get_annotator('ReferenceTime');ref.attach([sensor._hydra_texture.path])
    S.update(reference=ref,pending_stamp=None,render_events=0,last_key=None,seq=0,frames=deque(maxlen=2000),poses=deque(maxlen=2000),last_report=0.,last_snapshot=0.,mapping=None,rate=None)
    import carb.eventdispatcher,omni.usd
    import omni.syntheticdata._syntheticdata as sd
    import omni.graph.core as og
    interface=sd.acquire_syntheticdata_interface();controller=og.Controller();graph=controller.graph('/Render/PostProcess/SDGPipeline')
    product_path=sensor._hydra_texture.path
    def rendered(event):
        parsed=interface.parse_rendered_simulation_event(event['product_path_handle'],event['results'])
        if parsed[0]!=product_path:return
        controller.evaluate_sync(graph_id=graph)
        stamp=ref.get_data()
        if isinstance(stamp,dict) and stamp.get('referenceTimeDenominator'):
            S['pending_stamp']=dict(stamp);S['render_events']+=1
    S['observer']=carb.eventdispatcher.get_eventdispatcher().observe_event(
        event_name=omni.usd.get_context().stage_rendering_event_name(omni.usd.StageRenderingEventType.NEW_FRAME,True),
        on_event=rendered,observer_name='rby1.head_rgbd.render_complete')


def process(sensor,cfg,pose_sample=None):
    """Called at sync frequency; GPU frame identity gates all expensive CPU copies."""
    if pose_sample is not None:S['poses'].append(pose_sample)
    request=Path('/tmp/rby1_head_rgbd_control.json')
    if request.exists():
        data=json.loads(request.read_text());request.unlink();rate=float(data['tick_rate_hz'])
        if rate not in (5.,15.,30.):raise ValueError('Supported camera benchmark rates: 5,15,30')
        import omni.usd
        omni.usd.get_context().get_stage().GetPrimAtPath(sensor.authoring_object.paths[0]).GetAttribute('omni:sensor:tickRate').Set(rate)
        cfg['tick_rate_hz']=rate;S['frames'].clear();S['rate']=rate
    stamp=S['pending_stamp']
    S['pending_stamp']=None
    if not isinstance(stamp,dict) or not stamp.get('referenceTimeDenominator'):return None
    key=(int(stamp['referenceTimeNumerator']),int(stamp['referenceTimeDenominator']))
    if key==S['last_key']:return None
    t0=time.perf_counter();rgb,ri=sensor.get_data('rgb');depth,di=sensor.get_data('distance_to_image_plane')
    if rgb is None or depth is None:return None
    t1=time.perf_counter();rgb=rgb.numpy() if hasattr(rgb,'numpy') else np.asarray(rgb);depth=depth.numpy() if hasattr(depth,'numpy') else np.asarray(depth);rgb=np.ascontiguousarray(rgb[:,:,:3],dtype=np.uint8);depth=np.ascontiguousarray(np.squeeze(depth),dtype=np.float32)
    if not rgb.size or not depth.size:return None
    t2=time.perf_counter()
    from isaacsim.core.simulation_manager import SimulationManager
    interface=SimulationManager._simulation_manager_interface
    sim=float(interface.get_simulation_time_at_time(key));source_wall=float(interface.get_system_time_at_time(key));wall=time.time()
    age=1000*(wall-source_wall) if 0<=wall-source_wall<60 else None
    meta={'camera_render_event_index':S['render_events'],'frame_key':list(key),'frame_index':S['seq']//2+1,'capture_sim_time_s':sim,'source_system_time_s':source_wall,'publish_wall_time_s':wall,'frame_age_at_publish_ms':age,'tick_rate_hz':cfg['tick_rate_hz'],'rgb_shape':list(rgb.shape),'depth_shape':list(depth.shape),'get_data_ms':(t1-t0)*1000,'gpu_to_cpu_ms':(t2-t1)*1000,'stream':'latest-only shared memory; no queue','depth_dtype':'float32','rgb_dtype':'uint8'}
    if S['poses']:
        pose=min(S['poses'],key=lambda p:abs(p['pose_sim_time_s']-sim))
        meta.update(pose)
        meta['pose_capture_delta_sim_s']=abs(pose['pose_sim_time_s']-sim)
        meta['pose_source']='Nearest sampled PhysX camera transform by render reference simulation time; ideal simulator extrinsics'
    size=HEADER+rgb.nbytes+depth.nbytes
    if S['mapping'] is None:
        fd=os.open(PATH,os.O_CREAT|os.O_RDWR,0o666);os.fchmod(fd,0o666);os.ftruncate(fd,size);S['mapping']=mmap.mmap(fd,size);os.close(fd)
    buf=S['mapping'];S['seq']+=1;struct.pack_into('<Q',buf,0,S['seq']);payload=json.dumps(meta).encode();assert len(payload)<HEADER-16;struct.pack_into('<I',buf,8,len(payload));buf[16:16+len(payload)]=payload;buf[HEADER:HEADER+rgb.nbytes]=rgb.tobytes();buf[HEADER+rgb.nbytes:]=depth.tobytes();S['seq']+=1;struct.pack_into('<Q',buf,0,S['seq'])
    S['last_key']=key;S['frames'].append((wall,sim,age,(t2-t0)*1000));S['latest']=(rgb,depth,meta)
    if wall-S['last_report']>=1:
        S['last_report']=wall;items=[x for x in S['frames'] if x[0]>=wall-15];elapsed=items[-1][0]-items[0][0] if len(items)>1 else 0.;sim_elapsed=items[-1][1]-items[0][1] if len(items)>1 else 0.;ages=[x[2] for x in items if x[2] is not None]
        report={'wall_time_unix':wall,'configured_sensor_hz':cfg['tick_rate_hz'],'window_s':elapsed,'unique_frames':len(items),'wall_fps':(len(items)-1)/elapsed if elapsed else None,'sim_fps':(len(items)-1)/sim_elapsed if sim_elapsed else None,'rtf':sim_elapsed/elapsed if elapsed else None,'frame_age_at_publish_p50_ms':float(np.percentile(ages,50)) if ages else None,'frame_age_at_publish_p95_ms':float(np.percentile(ages,95)) if ages else None,'readback_p95_ms':float(np.percentile([x[3] for x in items],95)),'frame_key':list(key),'shm_path':PATH,'continuous_image_file_writes':False}
        p=Path('/tmp/rby1_head_rgbd/performance.json');p.parent.mkdir(exist_ok=True);p.with_suffix('.tmp').write_text(json.dumps(report));os.replace(p.with_suffix('.tmp'),p)
    if Path('/tmp/rby1_head_rgbd_snapshot').exists():
        Path('/tmp/rby1_head_rgbd_snapshot').unlink();save_snapshot(rgb,depth,cfg)
    return rgb,depth,meta

def save_snapshot(rgb,depth,cfg):
    from PIL import Image
    out=Path('/tmp/rby1_head_rgbd');out.mkdir(exist_ok=True)
    Image.fromarray(rgb).save(out/'rgb.tmp.png');os.replace(out/'rgb.tmp.png',out/'rgb.png')
    with (out/'depth.tmp.npy').open('wb') as f:np.save(f,depth)
    os.replace(out/'depth.tmp.npy',out/'depth_m.npy')
    valid=np.isfinite(depth)&(depth>0)&(depth<cfg['clipping_range_m'][1]);vis=np.zeros(depth.shape,dtype=np.uint8);vis[valid]=(255*(1-np.clip(depth[valid]/8.,0,1))).astype(np.uint8);Image.fromarray(vis).save(out/'depth.tmp.png');os.replace(out/'depth.tmp.png',out/'depth.png')
