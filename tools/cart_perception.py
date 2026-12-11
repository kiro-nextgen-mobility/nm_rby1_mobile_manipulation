"""RGB-D evidence for the fixed cart's left cavity; right solid tray is never a target."""
import argparse,json,time,runpy
from pathlib import Path
import cv2,numpy as np
from tools.weekend_perception import world_points
from tools.context import PROJECT_ROOT

def opening(rgb,depth,meta):
    world=world_points(depth,meta);hsv=cv2.cvtColor(rgb,cv2.COLOR_RGB2HSV)
    color=(hsv[:,:,0]>75)&(hsv[:,:,0]<105)&(hsv[:,:,1]>100)&(hsv[:,:,2]>35)&np.isfinite(depth)
    colored=world[:,:,2][color]
    hist,edges=np.histogram(colored,bins=np.arange(.60,1.21,.005));tray=float(edges[np.argmax(hist)]+.0025)
    low=(color&(world[:,:,2]<tray-.12)&(world[:,:,2]>.10)).astype('uint8')
    count,labels,stats,_=cv2.connectedComponentsWithStats(low)
    if count<2:raise ValueError('No observed cart cavity')
    i=1+int(np.argmax(stats[1:,4]));cavity=labels==i
    if stats[i,4]<3000:raise ValueError('Cart cavity too small')
    z=world[:,:,2][cavity];hh,ee=np.histogram(z,bins=np.arange(.10,tray-.10,.005));floor=float(ee[np.argmax(hh)]+.0025)
    flat=cavity&(abs(world[:,:,2]-floor)<.015);yy,xx=np.nonzero(flat)
    if len(xx)<1000:raise ValueError('Cavity lower surface is not observed')
    x0,y0,x1,y1=int(xx.min()),int(yy.min()),int(xx.max()),int(yy.max())
    cx,cy,cw,ch=stats[i,:4];region=np.zeros(depth.shape,bool);region[max(0,cy-18):cy+ch+18,max(0,cx-18):cx+cw+18]=True
    rim_samples=world[:,:,2][region&color&(world[:,:,2]>tray-.02)&(world[:,:,2]<tray+.08)]
    if len(rim_samples)<100:raise ValueError('Cavity rim not observed')
    rim=float(np.percentile(rim_samples,95));T=np.array(meta['world_from_camera_usd']);K=np.array(meta['intrinsics'])
    if T[2,2]<.999:raise ValueError('This fixed cart observer requires calibrated top-down orientation')
    def ray(u,v):
        d=(T[2,3]-rim)/T[2,2];return (T@np.array([(u-K[0,2])*d/K[0,0],-(v-K[1,2])*d/K[1,1],-d,1]))[:3]
    corners=np.array([ray(x0,y0),ray(x1,y0),ray(x1,y1),ray(x0,y1)])
    lo=corners[:,:2].min(0)+.012;hi=corners[:,:2].max(0)-.012
    center=(lo+hi)/2
    interior_xy=world[:,:,:2][cavity]
    interior_bounds=np.array([interior_xy.min(0),interior_xy.max(0)])
    cart_xy=world[:,:,:2][color&(world[:,:,2]>.7)]
    cart_mid=(np.quantile(cart_xy,.02,axis=0)+np.quantile(cart_xy,.98,axis=0))/2
    if center[0]>=cart_mid[0]-.05:raise ValueError('Observed cavity is not the cart left side')
    if min(hi-lo)<.16:raise ValueError('Observed safe drop patch too narrow')
    return dict(ok=True,label='left cart trash bin',position_world_m=[*center,rim],opening_height_world_m=rim,
        safe_drop_patch_xy_bounds_m=[lo.tolist(),hi.tolist()],safe_drop_size_m=(hi-lo).tolist(),
        observed_cavity_xy_bounds_m=interior_bounds.tolist(),
        observed_cavity_bounds_method='XY bounds of visible internal RGB-D surfaces below the upper tray plane; separate from the conservative aim patch',
        observed_floor_height_m=floor,right_solid_tray_height_m=tray,cart_top_midpoint_xy_m=cart_mid.tolist(),
        observed_cavity_bbox_xyxy_px=[int(cx),int(cy),int(cx+cw),int(cy+ch)],
        safe_patch_method='Camera rays to observed rim plane through the visible lower floor patch; inset 12mm',
        geometry_provider='calibrated RGB-D cyan cart segmentation and enclosed depth depression',confidence=None,
        uses_simulator_object_poses=False,source_camera='cart',frame_time_unix=meta['wall_time_unix'])

def observe(out,updates=6):
    out=Path(out);out.mkdir(parents=True,exist_ok=True);reader=(__import__('tools.ros_rgbd_input',fromlist=['RosFrameReader']).RosFrameReader('cart') if __import__('os').environ.get('RBY1_CAMERA_TRANSPORT')=='ros2' else runpy.run_path(str(PROJECT_ROOT/'assets/grippers/rgbd_transport.py'))['RGBDReader']('/dev/shm/rby1_cart_rgbd_v1',max_age_s=2.))
    rows=[];deadline=time.monotonic()+20
    try:
        while len(rows)<updates and time.monotonic()<deadline:
            frame=reader.latest()
            if frame is None:time.sleep(.02);continue
            rgb,depth,meta=frame;rows.append(dict(opening(rgb,depth,meta),camera_metadata={k:v for k,v in meta.items() if not k.startswith('_')}))
        if len(rows)!=updates:raise RuntimeError('Missing stable cart observations')
        centers=np.array([r['position_world_m'] for r in rows]);spread=float(np.linalg.norm(centers-np.median(centers,axis=0),axis=1).max())
        if spread>.005:raise RuntimeError('Cart cavity observations unstable')
        result=dict(rows[-1],frozen_wall_time_unix=time.time(),observations=updates,spread_m=spread)
        cv2.imwrite(str(out/'camera.png'),rgb[:,:,::-1]);np.save(out/'depth_m.npy',depth)
        (out/'history.json').write_text(json.dumps(rows,indent=2));(out/'frozen.json').write_text(json.dumps(result,indent=2));return result
    finally:reader.close()

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);a=p.parse_args();print(json.dumps(observe(a.output),indent=2))
