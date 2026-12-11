"""Continuously detect language-selected targets in both fixed cameras, in one batch.
No object locations or table assignments are supplied to the detector.
"""
import argparse,concurrent.futures,json,os,subprocess,time,sys
from pathlib import Path
from contextlib import nullcontext
import cv2,numpy as np
ROOT=Path(__file__).resolve().parents[1]
if not __package__:
    sys.path.insert(0,str(ROOT))
    __package__ = "tools"
from .rgbd_geometry import (estimate_surface_position,estimate_open_box,estimate_lying_cylinder,
    color_depth_cylinder_candidates,missing_cylinder_candidates)
from .render_detected_map import render as render_map
from .detection_instances import deduplicate_fitted_cylinders
CONTAINER='rby1-research-isaac61'

READERS={}
FRAMES={}
def read_camera(index):
    if index not in READERS:
        from runpy import run_path
        transport = run_path(str(ROOT/'assets/grippers/rgbd_transport.py'))
        READERS[index] = transport['RGBDReader'](f'/dev/shm/rby1_table{index}_rgbd_v1')
    try:frame=READERS[index].latest()
    except (OSError,ValueError,RuntimeError):
        READERS.pop(index).close();FRAMES.pop(index,None);raise
    if frame is not None:
        rgb,depth,meta=frame;meta['_depth']=depth;FRAMES[index]=(rgb,meta)
    if index not in FRAMES:raise RuntimeError('Waiting for complete camera frame')
    if time.time()-FRAMES[index][1]['publish_wall_time_s']>1.:raise RuntimeError('Camera frame stale')
    return FRAMES[index]

def atomic_json(path,value):
    tmp=path.with_suffix('.tmp');tmp.write_text(json.dumps(value,ensure_ascii=False,indent=2));os.replace(tmp,path)

def color_fraction(rgb,bbox,label,mask=None):
    color=label.split()[0]
    if color not in ('red','blue','pink','yellow'):return 1.
    hsv=cv2.cvtColor(rgb,cv2.COLOR_RGB2HSV);h,s,v=cv2.split(hsv)
    x1,y1,x2,y2=np.asarray(bbox,dtype=int);x1=max(0,x1);y1=max(0,y1);x2=min(rgb.shape[1],x2);y2=min(rgb.shape[0],y2)
    region=np.zeros(h.shape,dtype=bool);region[y1:y2,x1:x2]=True
    if mask is not None:region &= cv2.resize(mask.astype(np.float32),(rgb.shape[1],rgb.shape[0]))>.5
    region &= (s>70)&(v>40)
    ranges={'red':(h<12)|(h>173),'blue':(h>=90)&(h<135),'pink':(h>=135)&(h<=173),'yellow':(h>=18)&(h<40)}
    return float((ranges[color]&region).sum()/max(1,region.sum()))

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('command',nargs='?',default='빨간색 캔을 분홍색 박스에 넣어줘');p.add_argument('--max-updates',type=int,default=0);p.add_argument('--confidence',type=float,default=.15);p.add_argument('--output',type=Path,default=ROOT/'runtime/perception/two_tables');p.add_argument('--no-debug-images',action='store_true');p.add_argument('--include-box-context',action='store_true')
    p.add_argument('--ros-table1', action='store_true', help='Observe red can and yellow box from ROS 2 table1')
    p.add_argument('--ros-cameras', nargs='+', choices=['table1','table2'])
    p.add_argument('--pick-label')
    p.add_argument('--place-label')
    p.add_argument('--device', default='0')
    p.add_argument('--semantic-db', action='store_true', help='Record validated ROS table1 observations in the run directory')
    args=p.parse_args()
    if args.semantic_db and (not (args.ros_table1 or args.ros_cameras) or args.max_updates < 1):
        p.error('--semantic-db requires --ros-table1 and a positive --max-updates')
    if args.ros_table1 and args.output == ROOT/'runtime/perception/two_tables':
        p.error('--ros-table1 requires a separate --output directory')
    run(args)


def run(args, *, model_dir=None, queries=None, on_observation=None, stop_requested=lambda: False):
    import torch
    from ultralytics import YOLOE

    out=args.output.resolve();out.mkdir(parents=True,exist_ok=True)
    ros_cameras = getattr(args, 'ros_cameras', None) or (['table1'] if args.ros_table1 else None)
    ros_mode = bool(ros_cameras)
    if ros_mode:
        from .ros_rgbd_input import RosRgbdGroup
        source = RosRgbdGroup(ros_cameras)
        selected = queries or {'pick': getattr(args, 'pick_label', None) or 'red can',
                               'place': getattr(args, 'place_label', None) or 'yellow box'}
        command = {'ok': True, **selected}
        atomic_json(out/'command.json', command)
    else:
        source = nullcontext()
        # Invoke the existing ROS-based parser in its own environment; never start a node.
        parsed_file=out/'command.json'
        subprocess.run(['bash','-c','source /opt/ros/humble/setup.bash\nexec /usr/bin/python3 "$@"','parse',str(ROOT/'tools/parse_natural_language.py'),args.command,'--output',str(parsed_file)],check=True,stdout=subprocess.DEVNULL)
        command=json.loads(parsed_file.read_text())
        if not command['ok']:raise RuntimeError('Command needs clarification: '+command['reason'])
    catalog={'can':['red can','blue can'],'box':['yellow box','pink box','plastic storage bin','open plastic crate','box']}
    groups={}
    for query in (command['pick'],command['place']):
        category=query.split()[-1];groups[category]=list(dict.fromkeys([query]+catalog.get(category,[])))
    if args.include_box_context:groups['box']=list(dict.fromkeys(groups.get('box',[])+catalog['box']))
    model_dir = model_dir or ROOT/'runtime/perception/yoloe11s'
    model_dir.mkdir(parents=True,exist_ok=True);os.chdir(model_dir);torch.set_num_threads(4)
    models=[]
    for labels in groups.values():
        model=YOLOE(str(model_dir/'yoloe-11s-seg.pt'));model.set_classes(labels,model.get_text_pe(labels));models.append(model)
    previous=None;updates=0;failures=0
    with source as ros_camera, concurrent.futures.ThreadPoolExecutor(max_workers=2) as pool,(out/'history.jsonl').open('x' if ros_mode else 'a') as log:
        while (args.max_updates==0 or updates<args.max_updates) and not (out/'stop').exists() and not stop_requested():
            try:
                if ros_camera is None:
                    frames = list(pool.map(read_camera, (1, 2)))
                else:
                    frames = ros_camera.read()
                stamps=tuple(f[1]['wall_time_unix'] for f in frames)
                if stamps==previous:time.sleep(.15);continue
                # Skip processing until BOTH cameras have a newly published frame.
                if previous and any(a==b for a,b in zip(stamps,previous)):time.sleep(.15);continue
                age=[time.time()-t for t in stamps]
                if max(age)>10:raise RuntimeError('Camera frame older than 10 seconds')
                start=time.perf_counter();heads=[model.predict([rgb[:,:,::-1].copy() for rgb,_ in frames],imgsz=960,conf=args.confidence,device=args.device,quantize=32 if args.device == 'cpu' else 16,verbose=False) for model in models]
                inference_ms=(time.perf_counter()-start)*1000;camera_results=[];panels=[];matches={'pick':[],'place':[]}
                for i,(rgb,meta) in enumerate(frames,1):
                    camera_id = ros_cameras[i-1] if ros_mode else f'table{i}'
                    if ros_mode and meta.get('camera_id') != camera_id:
                        raise ValueError('ROS camera identity disagrees with source stream')
                    detections=[];rejected=[];panel=rgb[:,:,::-1].copy()
                    for results in heads:
                        result=results[i-1]
                        for j,b in enumerate(result.boxes):
                            label=result.names[int(b.cls.item())];bbox=b.xyxy[0].cpu().tolist()
                            mask=result.masks.data[j].cpu().numpy() if result.masks is not None else None
                            model_label=label
                            if label in ('plastic storage bin','open plastic crate','box'):
                                fractions={name:color_fraction(rgb,bbox,name,mask) for name in ('pink box','yellow box')};label=max(fractions,key=fractions.get)
                                if fractions[label]<.2:continue
                            fraction=color_fraction(rgb,bbox,label,mask)
                            d={'label':label,'model_label':model_label,'confidence':float(b.conf.item()),'bbox_xyxy_px':bbox,'color_fraction':fraction}
                            if fraction<.2:rejected.append(dict(d,reason='Image color disagrees with label'));continue
                            d['localization']=estimate_surface_position(meta['_depth'],mask,bbox,meta['intrinsics'],meta['world_from_camera_usd'])
                            if label.endswith(' box'):d['container_geometry']=estimate_open_box(meta['_depth'],mask,bbox,meta['intrinsics'],meta['world_from_camera_usd'])
                            if label.endswith(' can'):d['cylinder_geometry']=estimate_lying_cylinder(meta['_depth'],mask,bbox,meta['intrinsics'],meta['world_from_camera_usd'])
                            detections.append(d)
                            x1,y1,x2,y2=map(int,bbox);cv2.rectangle(panel,(x1,y1),(x2,y2),(0,255,0),2);cv2.putText(panel,f'{label} {d["confidence"]:.2f}',(x1,max(55,y1-8)),cv2.FONT_HERSHEY_SIMPLEX,.6,(0,255,0),2)
                            for role in matches:
                                if label==command[role]:matches[role].append(dict(d,camera_id=camera_id,camera_path=meta['camera_path'],frame_time_unix=meta['wall_time_unix']))
                    # A missed colored can requires a complete depth component,
                    # a visible support plane, and the unchanged cylinder fit.
                    # Its score is explicitly geometric, never a model confidence.
                    can_labels=[label for label in groups.get('can',[]) if label in ('red can','blue can')]
                    recovered=color_depth_cylinder_candidates(rgb,meta['_depth'],meta['intrinsics'],meta['world_from_camera_usd'],can_labels)
                    for d in missing_cylinder_candidates(detections,recovered):
                        detections.append(d)
                        x1,y1,x2,y2=map(int,d['bbox_xyxy_px']);cv2.rectangle(panel,(x1,y1),(x2,y2),(0,200,255),2);cv2.putText(panel,d['label']+' RGBD',(x1,max(55,y1-8)),cv2.FONT_HERSHEY_SIMPLEX,.6,(0,200,255),2)
                        for role in matches:
                            if d['label']==command[role]:matches[role].append(dict(d,camera_id=camera_id,camera_path=meta['camera_path'],frame_time_unix=meta['wall_time_unix']))
                    # A color component is accepted as a box only if observed RGB-D
                    # has an upper rim and a distinct lower interior surface.
                    # This fallback uses no simulator object positions/classes.
                    hsv=cv2.cvtColor(rgb,cv2.COLOR_RGB2HSV)
                    for box_label,(hlo,hhi) in {'pink box':(135,173),'yellow box':(18,40)}.items():
                        if any(d['label']==box_label and d.get('container_geometry',{}).get('ok') for d in detections):continue
                        region=((hsv[:,:,0]>=hlo)&(hsv[:,:,0]<=hhi)&(hsv[:,:,1]>70)&(hsv[:,:,2]>40)).astype('uint8')
                        region=cv2.morphologyEx(region,cv2.MORPH_CLOSE,np.ones((5,5),np.uint8));_,components,stats,_=cv2.connectedComponentsWithStats(region)
                        for component in range(1,len(stats)):
                            x,y,w,h,area=map(int,stats[component])
                            if area<1500 or area>.35*region.size or min(w,h)<35:continue
                            mask=(components==component).astype('uint8');bbox=[x,y,x+w,y+h];geometry=estimate_open_box(meta['_depth'],mask,bbox,meta['intrinsics'],meta['world_from_camera_usd'])
                            if not geometry.get('ok'):continue
                            d=dict(label=box_label,model_label=None,confidence=None,confidence_kind='geometric_validation_not_model_probability',bbox_xyxy_px=bbox,color_fraction=color_fraction(rgb,bbox,box_label,mask),container_geometry=geometry,localization=estimate_surface_position(meta['_depth'],mask,bbox,meta['intrinsics'],meta['world_from_camera_usd']),provider='rgb_color_depth_open_container_fallback');detections.append(d);cv2.rectangle(panel,(x,y),(x+w,y+h),(0,200,255),2);cv2.putText(panel,box_label+' RGBD',(x,max(55,y-8)),cv2.FONT_HERSHEY_SIMPLEX,.6,(0,200,255),2)
                            for role in matches:
                                if box_label==command[role]:matches[role].append(dict(d,camera_id=camera_id,camera_path=meta['camera_path'],frame_time_unix=meta['wall_time_unix']))
                    # Collapse only demonstrated same-frame observations of
                    # the same fitted cylinder. Genuine multi-target ambiguity
                    # remains visible to the unchanged stable-window selector.
                    detections,duplicates=deduplicate_fitted_cylinders([
                        dict(d,camera_id=camera_id,camera_path=meta['camera_path'],frame_time_unix=meta['wall_time_unix']) for d in detections])
                    for role in matches:
                        matches[role]=[d for d in matches[role] if d['camera_id']!=camera_id]+[
                            d for d in detections if d['label']==command[role]]
                    cv2.putText(panel,f'Table {i} | live RGB | update {updates+1}',(15,28),cv2.FONT_HERSHEY_SIMPLEX,.75,(255,255,255),2)
                    camera_results.append({'camera_id':camera_id,'frame_time_unix':meta['wall_time_unix'],'intrinsics':meta['intrinsics'],'world_from_camera_usd':meta['world_from_camera_usd'],'transport':meta.get('transport'),'frame_key':meta.get('frame_key'),'session':meta.get('session'),'source_system_time_s':meta.get('source_system_time_s'),'capture_sim_time_s':meta.get('capture_sim_time_s'),'pose_capture_delta_sim_s':meta.get('pose_capture_delta_sim_s'),'frame_age_at_read_s':age[i-1],'detections':detections,'same_instance_duplicate_observations':duplicates,'rejected_color_mismatch':rejected});panels.append(panel)
                record={'command':f"{command['pick']} / {command['place']}" if ros_mode else args.command,'queries':{'pick':command['pick'],'place':command['place']},'update':updates+1,'wall_time_unix':time.time(),'batch_size':len(frames),'category_heads':groups,'color_verification':'HSV on model masks or connected RGB components; depth-observed support and curved-cylinder fit or open-container geometry validate fallbacks; no simulator truth','inference_ms':inference_ms,'camera_timestamp_skew_s':max(stamps)-min(stamps),'confidence_threshold':args.confidence,'cameras':camera_results,'matches':matches,'both_targets_found':bool(matches['pick'] and matches['place']),'robot_execution':False,'uses_simulator_object_poses':False,'camera_transport':'ros2' if ros_mode else 'shared_memory','head_camera_used':False,'synchronization':'Exact per-camera bridge stamp' if ros_mode else 'Coherent RGB/depth/extrinsics per render frame; latest frames from both cameras, not hardware synchronized'}
                if on_observation is not None and on_observation(record, frames[0][1]) is False:
                    previous = stamps
                    continue
                atomic_json(out/'latest.json',record);atomic_json(out/'health.json',{'ok':True,'update':updates+1,'wall_time_unix':time.time()});
                if not args.no_debug_images:cv2.imwrite(str(out/'latest.tmp.jpg'),np.hstack(panels));os.replace(out/'latest.tmp.jpg',out/'latest.jpg')
                log.write(json.dumps(record,ensure_ascii=False)+'\n');log.flush()
                map_dir=ROOT/'assets/maps/pantry_20261023'
                if not args.no_debug_images and (map_dir/'pantry_map.png').exists():render_map(record,map_dir,out/'latest_map.png')
                updates+=1;previous=stamps;failures=0
                print(json.dumps({'update':updates,'both_targets_found':record['both_targets_found'],'pick_cameras':[m['camera_id'] for m in matches['pick']],'place_cameras':[m['camera_id'] for m in matches['place']],'inference_ms':round(inference_ms,1)}),flush=True)
            except (subprocess.CalledProcessError,OSError,ValueError,RuntimeError,EOFError) as exc:
                failures+=1;atomic_json(out/'health.json',{'ok':False,'error':str(exc),'wall_time_unix':time.time()})
                if failures>=5:raise
                time.sleep(.5)
    if args.semantic_db:
        from tools.demo_command_session import ingest_camera_observations

        history = out/'history.jsonl'
        rows = [json.loads(line) for line in history.read_text().splitlines()]
        database_path = out/'semantic_map.sqlite3'
        required = (command['pick'], command['place'])
        for row in rows:
            for camera in row['cameras']:
                camera['detections'] = [hit for hit in camera['detections'] if hit['label'] in required]
                for label in required:
                    if sum(hit['label'] == label and hit.get(
                            'cylinder_geometry' if label.endswith(' can') else 'container_geometry',
                            {}).get('ok', False) for hit in camera['detections']) > 1:
                        raise ValueError(f'Ambiguous ROS table1 observation: {label}')
        try:
            resolved = ingest_camera_observations(rows, history, required, database_path,
                                                  out/'semantic_seed.json')
        except ValueError as exc:
            atomic_json(out/'health.json', {'ok': False, 'updates': updates, 'error': str(exc)})
            raise
        atomic_json(out/'semantic_resolution.json', resolved)
    atomic_json(out/'health.json',{'ok':True,'updates':updates,'stopped_after_requested_validation':True})
if __name__=='__main__':main()
