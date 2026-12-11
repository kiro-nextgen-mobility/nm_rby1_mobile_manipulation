"""Camera-only RGB-D surface localization. No simulator objects or geometry priors."""
import numpy as np
import cv2

def color_depth_cylinder_candidates(rgb,depth,intrinsics,world_from_camera_usd,labels=('red can','blue can')):
    """Recover model-missed colored cylinders using observed support and curvature.

    Color only seeds the region. Metric depth then recovers dark end caps and
    highlights, so the colored wrapper alone cannot bias the cylinder length.
    These are geometric candidates, not neural detector probabilities.
    """
    rgb=np.asarray(rgb);depth=np.asarray(depth,dtype=float).squeeze()
    if depth.shape!=rgb.shape[:2]:raise ValueError('RGB/depth resolution mismatch')
    hsv=cv2.cvtColor(rgb,cv2.COLOR_RGB2HSV);h,s,v=cv2.split(hsv)
    valid=np.isfinite(depth)&(depth>.03)&(depth<20.)
    saturated=(s>70)&(v>40)
    colors={'red can':(h<12)|(h>173),'blue can':(h>=90)&(h<135)}
    k=np.asarray(intrinsics,dtype=float);pose=np.asarray(world_from_camera_usd,dtype=float)
    accepted=[];seen=set()
    for label in labels:
        if label not in colors:continue
        seed=(colors[label]&saturated&valid).astype(np.uint8)
        seed=cv2.morphologyEx(seed,cv2.MORPH_CLOSE,np.ones((3,3),np.uint8))
        _,components,stats,_=cv2.connectedComponentsWithStats(seed)
        for component,(x,y,w,h_,area) in enumerate(stats):
            x,y,w,h_,area=map(int,(x,y,w,h_,area))
            if component==0 or area<100 or area>.35*depth.size or min(w,h_)<8:continue
            margin=max(10,int(np.ceil(.3*max(w,h_))))
            x0,y0=max(0,x-margin),max(0,y-margin)
            x3,y3=min(depth.shape[1],x+w+margin),min(depth.shape[0],y+h_+margin)
            vv,uu=np.mgrid[y0:y3,x0:x3];z=depth[y0:y3,x0:x3]
            height=(pose[2,0]*(uu-k[0,2])*z/k[0,0]
                    -pose[2,1]*(vv-k[1,2])*z/k[1,1]-pose[2,2]*z+pose[2,3])
            good=valid[y0:y3,x0:x3]
            annulus=good&((uu<x-1)|(uu>=x+w+1)|(vv<y-1)|(vv>=y+h_+1))
            support_samples=height[annulus]
            if len(support_samples)<50:continue
            median=float(np.median(support_samples))
            inliers=support_samples[np.abs(support_samples-median)<.004]
            if len(inliers)<max(50,len(support_samples)*.5):continue
            support=float(np.median(inliers))
            foreground=(good&(height>support+.004)).astype(np.uint8)
            _,objects,object_stats,_=cv2.connectedComponentsWithStats(foreground)
            color_seed=components[y0:y3,x0:x3]==component
            ids,counts=np.unique(objects[color_seed],return_counts=True)
            ids=ids[(ids!=0)&(counts>=max(100,area*.5))]
            if len(ids)!=1:continue
            object_id=int(ids[0]);ox,oy,ow,oh,_=map(int,object_stats[object_id])
            # A truncated foreground object is not a complete cylinder observation.
            if ox==0 or oy==0 or ox+ow==objects.shape[1] or oy+oh==objects.shape[0]:continue
            bbox=[x0+ox,y0+oy,x0+ox+ow,y0+oy+oh]
            key=(label,*bbox)
            if key in seen:continue
            seen.add(key)
            mask=np.zeros(depth.shape,dtype=np.uint8)
            mask[y0:y3,x0:x3]=(objects==object_id)
            colored=mask.astype(bool)&saturated
            fraction=float((colored&colors[label]).sum()/max(1,colored.sum()))
            if fraction<.2:continue
            geometry=estimate_lying_cylinder(depth,mask,bbox,k,pose)
            if not geometry.get('ok') or not geometry.get('support_constrained'):continue
            accepted.append(dict(label=label,model_label=None,confidence=None,
                confidence_kind='geometric_validation_not_model_probability',
                bbox_xyxy_px=bbox,color_fraction=fraction,cylinder_geometry=geometry,
                localization=estimate_surface_position(depth,mask,bbox,k,pose),
                provider='rgb_color_depth_supported_cylinder_fallback'))
    return accepted

def missing_cylinder_candidates(detections,candidates):
    """Do not emit a second fit for an already fitted same-color image region."""
    additions=[]
    for candidate in candidates:
        duplicate=False
        a=np.asarray(candidate['bbox_xyxy_px'],dtype=float)
        for existing in [*detections,*additions]:
            if existing.get('label')!=candidate['label'] or not existing.get('cylinder_geometry',{}).get('ok'):continue
            b=np.asarray(existing['bbox_xyxy_px'],dtype=float)
            overlap=np.maximum(0.,np.minimum(a[2:],b[2:])-np.maximum(a[:2],b[:2])).prod()
            minimum_area=min(np.maximum(0.,a[2:]-a[:2]).prod(),np.maximum(0.,b[2:]-b[:2]).prod())
            if overlap/max(minimum_area,1.)>=.5:duplicate=True;break
        if not duplicate:additions.append(candidate)
    return additions

def estimate_surface_position(depth,mask,bbox,intrinsics,world_from_camera_usd):
    depth=np.asarray(depth,dtype=np.float32).squeeze()
    if depth.ndim!=2:raise ValueError('Expected HxW metric depth')
    if mask is None:return {'ok':False,'reason':'segmentation mask required'}
    region=cv2.resize(np.asarray(mask,dtype=np.float32),(depth.shape[1],depth.shape[0]))>.5
    # Reject mask-boundary pixels, where the table and object mix.
    region=cv2.erode(region.astype(np.uint8),np.ones((3,3),np.uint8)).astype(bool)
    x1,y1,x2,y2=np.asarray(bbox,dtype=int);roi=np.zeros(depth.shape,dtype=bool)
    roi[max(0,y1):min(depth.shape[0],y2),max(0,x1):min(depth.shape[1],x2)]=True
    region &= roi & np.isfinite(depth) & (depth>.03) & (depth<20.)
    v,u=np.nonzero(region)
    if len(u)<20:return {'ok':False,'reason':'too few valid depth samples','sample_count':len(u)}
    z=depth[v,u].astype(float);median=np.median(z);mad=np.median(np.abs(z-median))
    keep=np.abs(z-median)<=max(.01,3*mad)
    u=u[keep];v=v[keep];z=z[keep]
    k=np.asarray(intrinsics,dtype=float);pose=np.asarray(world_from_camera_usd,dtype=float)
    camera=np.column_stack(((u-k[0,2])*z/k[0,0],-(v-k[1,2])*z/k[1,1],-z))
    world=camera@pose[:3,:3].T+pose[:3,3]
    return {'ok':True,'position_world_m':np.median(world,axis=0).tolist(),'position_kind':'visible_surface_median_not_object_center_or_grasp_pose','depth_median_m':float(np.median(z)),'valid_samples':len(z),'sample_pixels_uv_median':np.median(np.column_stack((u,v)),axis=0).tolist(),'world_point_iqr_m':(np.percentile(world,75,axis=0)-np.percentile(world,25,axis=0)).tolist(),'method':'Eroded YOLOE mask, metric image-plane depth, MAD outlier rejection, pinhole backprojection, calibrated camera-to-world transform'}

def estimate_open_box(depth,mask,bbox,intrinsics,world_from_camera_usd):
    """Estimate a horizontal box's outer-rim centre and rim plane, not a release pose."""
    depth=np.asarray(depth,dtype=np.float32).squeeze()
    if mask is None:return {'ok':False,'reason':'segmentation mask required'}
    region=cv2.resize(np.asarray(mask,dtype=np.float32),(depth.shape[1],depth.shape[0]))>.5
    region=cv2.erode(region.astype(np.uint8),np.ones((3,3),np.uint8)).astype(bool)
    x1,y1,x2,y2=np.asarray(bbox,dtype=int);roi=np.zeros(depth.shape,dtype=bool);roi[max(0,y1):min(depth.shape[0],y2),max(0,x1):min(depth.shape[1],x2)]=True
    v,u=np.nonzero(region&roi&np.isfinite(depth)&(depth>.03)&(depth<20))
    if len(u)<100:return {'ok':False,'reason':'too few valid depth samples'}
    z=depth[v,u].astype(float);k=np.asarray(intrinsics);pose=np.asarray(world_from_camera_usd)
    camera=np.column_stack(((u-k[0,2])*z/k[0,0],-(v-k[1,2])*z/k[1,1],-z));world=camera@pose[:3,:3].T+pose[:3,3]
    # An open box's bottom must not define the destination height. Select the
    # highest robust depth band and fit its horizontal outer rim footprint.
    upper=float(np.percentile(world[:,2],98))
    if upper-float(np.percentile(world[:,2],10))<.03:return {'ok':False,'reason':'No separable upper rim and lower surface visible'}
    rim=world[np.abs(world[:,2]-upper)<.006]
    if len(rim)<50:return {'ok':False,'reason':'insufficient upper-rim samples','rim_samples':len(rim)}
    rect=cv2.minAreaRect(rim[:,:2].astype(np.float32));center=np.array(rect[0]);size=np.array(rect[1]);corners=cv2.boxPoints(rect)
    if size.min()<.05:return {'ok':False,'reason':'rim footprint is degenerate'}
    return {'ok':True,'center_xy_world_m':center.tolist(),'opening_height_world_m':float(np.median(rim[:,2])),'position_world_m':[float(center[0]),float(center[1]),float(np.median(rim[:,2]))],'position_kind':'outer_rim_center_and_horizontal_opening_height_not_release_pose','outer_rim_size_m':size.tolist(),'outer_rim_corners_xy_world_m':corners.tolist(),'rim_samples':len(rim),'rim_height_iqr_m':float(np.percentile(rim[:,2],75)-np.percentile(rim[:,2],25)),'assumptions':['Box upright on a horizontal surface','Top rim visible in RGB-D mask'],'method':'Upper 98th-percentile height band (+/-6mm), horizontal minimum-area rectangle; no object CAD dimensions or true poses'}

def estimate_lying_cylinder(depth,mask,bbox,intrinsics,world_from_camera_usd):
    """Geometric candidate for a horizontal cylinder, fitted only to observed surface."""
    depth=np.asarray(depth,dtype=float).squeeze()
    if mask is None:return {'ok':False,'reason':'mask required'}
    region=cv2.resize(np.asarray(mask,dtype=np.float32),(depth.shape[1],depth.shape[0]))>.5
    region=cv2.erode(region.astype(np.uint8),np.ones((3,3),np.uint8)).astype(bool)
    x1,y1,x2,y2=np.asarray(bbox,dtype=int);roi=np.zeros(depth.shape,dtype=bool);roi[max(y1,0):y2,max(x1,0):x2]=True
    v,u=np.nonzero(region&roi&np.isfinite(depth)&(depth>.03)&(depth<20))
    if len(u)<100:return {'ok':False,'reason':'too few cylinder points'}
    z=depth[v,u];k=np.asarray(intrinsics);pose=np.asarray(world_from_camera_usd)
    camera=np.column_stack(((u-k[0,2])*z/k[0,0],-(v-k[1,2])*z/k[1,1],-z));world=camera@pose[:3,:3].T+pose[:3,3]
    # Estimate the observed tabletop before fitting any object geometry. A
    # segmentation mask can include a long flat cast shadow; retaining those
    # pixels would bias both PCA and the observed cylinder's length/centre.
    outer=np.zeros(depth.shape,dtype=np.uint8);outer[max(0,y1-10):min(depth.shape[0],y2+10),max(0,x1-10):min(depth.shape[1],x2+10)]=1
    outer[max(0,y1-1):min(depth.shape[0],y2+1),max(0,x1-1):min(depth.shape[1],x2+1)]=0
    rv,ru=np.nonzero(outer&np.isfinite(depth)&(depth>.03)&(depth<20))
    support=None
    if len(ru)>=50:
        rd=depth[rv,ru];rp=np.column_stack(((ru-k[0,2])*rd/k[0,0],-(rv-k[1,2])*rd/k[1,1],-rd))@pose[:3,:3].T+pose[:3,3]
        median=float(np.median(rp[:,2]));inliers=rp[np.abs(rp[:,2]-median)<.004,2]
        if len(inliers)>=max(50,len(rp)*.5):support=float(np.median(inliers))
    if support is not None:
        world=world[world[:,2]>support+.004]
        if len(world)<100:return {'ok':False,'reason':'too few cylinder points above the observed support plane'}
    values,vectors=np.linalg.eigh(np.cov(world[:,:2].T));axis=vectors[:,-1]
    if axis[np.argmax(np.abs(axis))]<0:axis=-axis
    ratio=values[-1]/max(values[0],1e-12)
    if ratio<1.3:return {'ok':False,'reason':'long axis ambiguous','pca_ratio':float(ratio)}
    across=np.array([-axis[1],axis[0]]);origin=np.median(world,axis=0);local=world-origin
    along=local[:,:2]@axis;cross=local[:,:2]@across;low,high=np.percentile(along,[25,75]);middle=(along>=low)&(along<=high)
    b=cross[middle];height=local[middle,2]
    # Fit a circle to the middle section, excluding both end caps.
    a=np.column_stack((2*b,2*height,np.ones(len(b))));target=b*b+height*height
    cb,cz,c=np.linalg.lstsq(a,target,rcond=None)[0];radius=np.sqrt(max(0,c+cb*cb+cz*cz))
    residual=np.sqrt(np.mean((np.sqrt((b-cb)**2+(height-cz)**2)-radius)**2))
    if not .005<radius<.15 or residual>.008:return {'ok':False,'reason':'cylinder fit unreliable','radius_m':float(radius),'fit_residual_m':float(residual)}
    along_center=float(np.mean(np.percentile(along,[2,98])));center=origin.copy();center[:2]+=axis*along_center+across*cb;center[2]+=cz
    # A horizontal can rests on the depth-observed support. Constrain the
    # circle so a short visible arc cannot put its centre below the tabletop.
    if support is not None:
        from scipy.optimize import least_squares
        h=world[middle,2]-support
        if np.ptp(np.percentile(h,[2,98]))<.004 or np.percentile(h,95)<.008:return {'ok':False,'reason':'No curved surface above the observed support plane'}
        def supported_circle(x):return np.sqrt((b-x[0])**2+(h-x[1])**2)-x[1]
        fit=least_squares(supported_circle,[cb,float(np.clip(radius,.006,.149))],bounds=([-np.inf,.005],[np.inf,.15]),loss='soft_l1',f_scale=.001,max_nfev=100)
        cb,radius=fit.x;residual=float(np.sqrt(np.mean(supported_circle(fit.x)**2)))
        if residual>.008 or not .0051<radius<.1499:return {'ok':False,'reason':'Support-constrained cylinder fit unreliable','fit_residual_m':residual}
        center=origin.copy();center[:2]+=axis*along_center+across*cb;center[2]=support+radius
    return {'ok':True,'support_plane_z_m':support,'support_constrained':support is not None,'center_world_m':center.tolist(),'axis_world':[*axis.tolist(),0.],'radius_m':float(radius),'observed_length_m':float(np.ptp(np.percentile(along,[2,98]))),'pca_ratio':float(ratio),'fit_residual_m':float(residual),'method':'Observed support-plane exclusion of flat mask pixels, world-XY PCA and central-section circle fit with support constraint when available; no true object pose, radius or CAD dimensions','assumptions':['Horizontal cylindrical object','Visible curved upper surface and distinguishable long axis']}
