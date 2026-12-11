"""Camera-only fruit/rim observations for the sink mission; no simulator object poses."""
import argparse,json,os,runpy,time
from pathlib import Path
import cv2,numpy as np
from scipy.optimize import least_squares
from tools.context import PROJECT_ROOT as ROOT
from tools.rgbd_geometry import estimate_open_box

def world_points(depth,meta):
    v,u=np.indices(depth.shape);k=np.array(meta['intrinsics']);T=np.array(meta['world_from_camera_usd'])
    p=np.stack(((u-k[0,2])*depth/k[0,0],-(v-k[1,2])*depth/k[1,1],-depth),axis=-1)
    return p@T[:3,:3].T+T[:3,3]

def support_near(depth,world,bbox):
    x1,y1,x2,y2=map(int,bbox);h,w=depth.shape
    mask=np.zeros((h,w),np.uint8);mask[max(0,y1-15):min(h,y2+15),max(0,x1-15):min(w,x2+15)]=1
    mask[max(0,y1-2):min(h,y2+2),max(0,x1-2):min(w,x2+2)]=0
    values=world[:,:,2][mask.astype(bool)&np.isfinite(depth)&(depth>.03)]
    if len(values)<50:raise ValueError('Missing observed support annulus')
    hist,edges=np.histogram(values,bins=np.arange(.3,1.51,.003));peak=edges[np.argmax(hist)]+.0015
    inliers=values[abs(values-peak)<.004]
    if len(inliers)<50:raise ValueError('No locally observed planar support')
    return float(np.median(inliers))

def fruit_geometry(depth,world,mask,bbox):
    support=support_near(depth,world,bbox)
    region=cv2.erode(mask.astype('uint8'),np.ones((3,3),np.uint8)).astype(bool)
    points=world[region&np.isfinite(depth)&(world[:,:,2]>support+.004)]
    if len(points)<100:raise ValueError('Too few curved fruit samples')
    center=np.median(points,axis=0);radius=float(np.clip((np.percentile(points[:,2],95)-support)/2,.022,.055))
    center[2]=support+radius
    def residual(x):return np.linalg.norm(points-np.r_[x[:2],support+x[2]],axis=1)-x[2]
    sol=least_squares(residual,np.r_[center[:2],radius],bounds=(np.r_[center[:2]-.04,.018],np.r_[center[:2]+.04,.065]),loss='soft_l1',f_scale=.002,max_nfev=150)
    fitted=np.r_[sol.x[:2],support+sol.x[2]]
    rms=float(np.sqrt(np.mean(residual(sol.x)**2)))
    if rms>.006:raise ValueError('Curved fruit fit residual above 6mm')
    return dict(ok=True,center_world_m=fitted.tolist(),radius_m=float(sol.x[2]),support_height_m=support,fit_residual_m=rms,sample_count=len(points),method='Observed colored YOLOE fruit surface; robust support-constrained sphere approximation, not CAD center')

def wash_basket(rgb,depth,world,meta,support):
    hsv=cv2.cvtColor(rgb,cv2.COLOR_RGB2HSV)
    height=world[:,:,2]
    white=(hsv[:,:,1]<45)&(hsv[:,:,2]>120)&np.isfinite(depth)
    bands=[(None,white&(height>support+.018)&(height<support+.14))]
    # A recessed rim is below the counter. Use separate observed horizontal
    # depth bands so reflections on the sink cannot join its white floor to
    # the rim and enlarge the basket footprint.
    samples=height[white&(height>support-.23)&(height<support-.018)]
    hist,edges=np.histogram(samples,bins=np.arange(support-.23,support-.017,.002))
    peaks=[]
    for i in np.argsort(hist)[::-1]:
        level=float(edges[i]+.001)
        if hist[i]<100 or any(abs(level-p)<.008 for p in peaks):continue
        peaks.append(level);bands.append((level,white&(abs(height-level)<.003)))
        if len(peaks)==12:break
    choices=[]
    for level,selected in bands:
        region=cv2.morphologyEx(selected.astype('uint8'),cv2.MORPH_CLOSE,np.ones((3,3),np.uint8))
        contours,_=cv2.findContours(region,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)
        for contour in contours:
            x,y,w,h=cv2.boundingRect(contour)
            if min(w,h)<70 or w*h<8000:continue
            mask=np.zeros_like(region);cv2.drawContours(mask,[cv2.convexHull(contour)],-1,1,-1)
            geometry=estimate_open_box(depth,mask,[x,y,x+w,y+h],meta['intrinsics'],meta['world_from_camera_usd'])
            if not geometry.get('ok') or min(geometry['outer_rim_size_m'])<=.15 or max(geometry['outer_rim_size_m'])>=.6:continue
            if level is not None and abs(geometry['opening_height_world_m']-level)>.008:continue
            interior=cv2.erode(mask,np.ones((15,15),np.uint8)).astype(bool)
            lower=height[interior&np.isfinite(depth)&(height<geometry['opening_height_world_m']-.03)]
            if len(lower)<100:continue
            geometry['observed_lower_surface_height_world_m']=float(np.percentile(lower,25))
            geometry['lower_surface_method']='Lower interior RGB-D surface; perforations may expose the basin floor'
            choices.append((w*h,dict(label='sink basket',confidence=None,confidence_kind='geometry_not_model_probability',bbox_xyxy_px=[x,y,x+w,y+h],container_geometry=geometry,provider='white_upper_rim_and_distinct_lower_depth_surface')))
    if not choices:raise ValueError('No camera-observed open wash basket rim')
    return max(choices,key=lambda row:row[0])[1]

def observe_sink(output,updates=6,required=('apple','orange','lime')):
    import torch
    from ultralytics import YOLOE
    out=Path(output).resolve();out.mkdir(parents=True,exist_ok=True);torch.set_num_threads(4)
    old=Path.cwd();model_dir=ROOT/'runtime/perception/yoloe11s';model_dir.mkdir(exist_ok=True,parents=True)
    try:
        os.chdir(model_dir);model=YOLOE(str(model_dir/'yoloe-11s-seg.pt'))
        labels=['apple','orange fruit','green lime'];model.set_classes(labels,model.get_text_pe(labels))
    finally:os.chdir(old)
    reader=(__import__('tools.ros_rgbd_input',fromlist=['RosFrameReader']).RosFrameReader('sink') if __import__('os').environ.get('RBY1_CAMERA_TRANSPORT')=='ros2' else runpy.run_path(str(ROOT/'assets/grippers/rgbd_transport.py'))['RGBDReader']('/dev/shm/rby1_sink_rgbd_v1',max_age_s=2.))
    names=dict(zip(labels,['apple','orange','lime']));rows=[];deadline=time.monotonic()+45
    try:
        with (out/'history.jsonl').open('w') as log:
            while len(rows)<updates and time.monotonic()<deadline:
                frame=reader.latest()
                if frame is None:time.sleep(.03);continue
                rgb,depth,meta=frame;world=world_points(depth,meta)
                hsv=cv2.cvtColor(rgb,cv2.COLOR_RGB2HSV)
                foreground=(hsv[:,:,1]>65)&(hsv[:,:,2]>35)&np.isfinite(depth)&(world[:,:,2]>.93)&(world[:,:,2]<1.06)
                yy,xx=np.nonzero(foreground)
                if len(xx)>100:
                    x0=max(0,int(xx.min())-80);x3=min(rgb.shape[1],int(xx.max())+81)
                    y0=max(0,int(yy.min())-80);y3=min(rgb.shape[0],int(yy.max())+81)
                else:x0,y0,x3,y3=0,0,rgb.shape[1],rgb.shape[0]
                cropped=rgb[y0:y3,x0:x3]
                result=model.predict(cropped[:,:,::-1].copy(),imgsz=960,conf=.12,device=__import__('os').environ.get('RBY1_DETECTION_DEVICE','0'),verbose=False)[0]
                hits=[];errors=[]
                for i,b in enumerate(result.boxes):
                    label=result.names[int(b.cls.item())];bbox=(b.xyxy[0].cpu().numpy()+[x0,y0,x0,y0]).tolist()
                    if names[label] not in required:continue
                    mask=np.zeros(depth.shape,bool)
                    mask[y0:y3,x0:x3]=cv2.resize(result.masks.data[i].cpu().numpy(),(x3-x0,y3-y0))>.5
                    saturated=mask&(hsv[:,:,1]>65)&(hsv[:,:,2]>35);h=hsv[:,:,0]
                    colors={'apple':(h<15)|(h>170),'orange fruit':(h>=5)&(h<27),'green lime':(h>=25)&(h<90)}
                    color=colors[label]
                    fraction=float((color&saturated).sum()/max(1,saturated.sum()))
                    dominant=max(float((c&saturated).sum()/max(1,saturated.sum())) for c in colors.values())
                    if fraction<.4 or fraction<dominant-.15:continue
                    try:geometry=fruit_geometry(depth,world,mask&color,bbox)
                    except ValueError as exc:errors.append(dict(label=label,error=str(exc)));continue
                    hits.append(dict(label=names[label],model_label=label,confidence=float(b.conf.item()),color_fraction=fraction,bbox_xyxy_px=bbox,fruit_geometry=geometry))
                if not set(required).issubset({h['label'] for h in hits}):
                    print(json.dumps(dict(waiting_for_three_fruits=True,found=[h['label'] for h in hits],errors=errors)),flush=True);continue
                basket=wash_basket(rgb,depth,world,meta,float(np.median([h['fruit_geometry']['support_height_m'] for h in hits])))
                record=dict(camera_id='sink',frame_time_unix=meta['wall_time_unix'],frame_key=meta.get('frame_key'),inference_crop_xyxy=[x0,y0,x3,y3],camera_metadata={k:v for k,v in meta.items() if not k.startswith('_')},detections=hits+[basket],uses_simulator_object_poses=False)
                rows.append(record);log.write(json.dumps(record)+'\n');log.flush()
                if len(rows)==updates:
                    cv2.imwrite(str(out/'camera.png'),rgb[:,:,::-1]);cv2.imwrite(str(out/'model_detections.jpg'),result.plot())
                    np.save(out/'depth_m.npy',depth)
    finally:reader.close()
    if len(rows)!=updates:raise RuntimeError('Stable sink observations not acquired')
    for label in required:
        centers=np.array([next(h['fruit_geometry']['center_world_m'] for h in r['detections'] if h['label']==label) for r in rows]);spread=float(np.linalg.norm(centers-np.median(centers,axis=0),axis=1).max())
        if spread>.005:raise RuntimeError('Fruit observations unstable: '+label)
    frozen=dict(frozen_wall_time_unix=time.time(),source_camera='sink',observations=len(rows),uses_simulator_object_poses=False,objects={h['label']:h for h in rows[-1]['detections']})
    (out/'frozen.json').write_text(json.dumps(frozen,indent=2)+'\n');return frozen

def observe_sink_basket(output,updates=6,finish_event=None):
    """Use the same rim fit, without requiring fruits to locate the counter."""
    from collections import deque
    from tools.ros_rgbd_input import RosFrameReader
    out=Path(output);out.mkdir(parents=True,exist_ok=True);reader=RosFrameReader('sink')
    rows=deque(maxlen=updates);deadline=time.monotonic()+110.
    try:
        while time.monotonic()<deadline:
            if finish_event is not None:
                raw=reader.reader;raw.frame=None;frame_deadline=time.monotonic()+3.
                while raw.frame is None and time.monotonic()<frame_deadline:
                    if finish_event.is_set() and len(rows)==updates:break
                    raw.executor.spin_once(timeout_sec=.02)
                if finish_event.is_set() and len(rows)==updates:break
                if raw.frame is None:raise RuntimeError('No coherent ROS sink basket frame')
                rgb,meta=raw.frame;depth=meta['_depth']
            else:rgb,depth,meta=reader.latest()
            world=world_points(depth,meta)
            hsv=cv2.cvtColor(rgb,cv2.COLOR_RGB2HSV)
            heights=world[:,:,2][np.isfinite(depth)&(hsv[:,:,1]<45)&(hsv[:,:,2]>120)&(world[:,:,2]>.80)&(world[:,:,2]<1.10)]
            hist,edges=np.histogram(heights,bins=np.arange(.80,1.101,.002))
            if hist.max()<1000:raise ValueError('No observed white counter support plane')
            support=float(edges[int(np.argmax(hist))]+.001)
            basket=wash_basket(rgb,depth,world,meta,support)
            rows.append(dict(camera_id='sink',frame_time_unix=meta['wall_time_unix'],
                camera_metadata={k:v for k,v in meta.items() if not k.startswith('_')},detections=[basket],uses_simulator_object_poses=False))
            if len(rows)==updates and (finish_event is None or finish_event.is_set()):break
        if len(rows)!=updates:raise RuntimeError('Stable sink basket observations not acquired')
        centers=np.array([r['detections'][0]['container_geometry']['position_world_m'] for r in rows])
        if np.max(np.linalg.norm(centers-np.median(centers,axis=0),axis=1))>.005:raise RuntimeError('Basket observations unstable')
        (out/'history.jsonl').write_text(''.join(json.dumps(row)+'\n' for row in rows))
        frozen=dict(source_camera='sink',observations=updates,objects={'sink basket':rows[-1]['detections'][0]},uses_simulator_object_poses=False)
        (out/'frozen.json').write_text(json.dumps(frozen,indent=2)+'\n');return frozen
    finally:reader.close()

def main():
    p=argparse.ArgumentParser();p.add_argument('--output',required=True,type=Path);p.add_argument('--updates',type=int,default=6);p.add_argument('--objects',nargs='+',choices=['apple','orange','lime'],default=['apple','orange','lime']);a=p.parse_args();print(json.dumps(observe_sink(a.output,a.updates,a.objects),indent=2))

if __name__=='__main__':main()
