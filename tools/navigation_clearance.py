"""Pure raster clearance for Nav2 transit/turning, with one footprint policy.

The asymmetric rectangle is authored about the body base origin. Nav2 poses
usually reference the drive axle; that offset is explicitly converted here.
Every non-free pixel is its complete square cell, including unknown cells.
There is no table-projection exemption. Custom departure/docking remains a
separate controller phase and must not be labelled as this padded policy.
"""
import math
import numpy as np

NAVIGATION_FOOTPRINT_PADDING_M=.08


class NavigationClearanceError(RuntimeError):
    def __init__(self,diagnostic):
        self.diagnostic=diagnostic
        super().__init__('Padded navigation footprint is not clear: '+str(diagnostic))


def _wrap(angle):return math.atan2(math.sin(angle),math.cos(angle))


def rectangle_cell_gaps(center,rotation,half_size,cell_centers,cell_half_size):
    """Signed rectangle/square gap: exact Euclidean outside, SAT depth inside.

    Positive distance is the minimum vertex-to-opposite-edge distance, tested
    in both directions. Merely taking the largest SAT separation underestimates
    diagonal corner distance; checking only cell centres misses corner overlap.
    """
    centers=np.asarray(cell_centers,dtype=float).reshape(-1,2)
    if not len(centers):return np.empty(0)
    center=np.asarray(center,float);rotation=np.asarray(rotation,float)
    half=np.asarray(half_size,float);h=float(cell_half_size)
    delta=centers-center;local=delta@rotation
    extent=np.abs(rotation)@half
    gaps=np.column_stack((np.abs(delta)-extent-h,
        np.abs(local)-half-h*np.abs(rotation).sum(axis=0)))
    separating=gaps.max(axis=1)
    signs=np.array([[-1.,-1.],[-1.,1.],[1.,1.],[1.,-1.]])
    cell_vertices=centers[:,None,:]+h*signs
    vertex_local=(cell_vertices-center)@rotation
    cell_to_rectangle=np.linalg.norm(np.maximum(np.abs(vertex_local)-half,0.),axis=2).min(axis=1)
    rectangle_vertices=center+(signs*half)@rotation.T
    rectangle_to_cell=np.linalg.norm(np.maximum(np.abs(rectangle_vertices[None,:,:]-centers[:,None,:])-h,0.),axis=2).min(axis=1)
    exact=np.minimum(cell_to_rectangle,rectangle_to_cell)
    return np.where(separating>1e-12,exact,np.minimum(separating,0.))


class RasterFootprintGuard:
    """Bounded-crop, vectorized oriented rectangle/cell checks, without ROS/SDK."""
    def __init__(self,image,resolution,origin_xy,body_bounds,
                 axle_offset_xy=(.228,0.),padding_m=NAVIGATION_FOOTPRINT_PADDING_M,
                 diagnostic_radius_m=.25,free_value=254):
        image=np.asarray(image)
        self.resolution=float(resolution);self.origin=np.asarray(origin_xy,dtype=float)
        self.body_bounds=np.asarray(body_bounds,dtype=float)
        self.axle_offset=np.asarray(axle_offset_xy,dtype=float)
        self.padding_m=float(padding_m);self.radius=float(diagnostic_radius_m)
        if image.ndim!=2 or not image.size:raise ValueError('Expected nonempty 2-D occupancy raster')
        if (not math.isfinite(self.resolution) or self.resolution<=0
            or self.origin.shape!=(2,) or self.axle_offset.shape!=(2,)
            or self.body_bounds.shape!=(2,2) or not np.all(np.isfinite(self.body_bounds))
            or not np.all(np.isfinite(self.origin)) or not np.all(np.isfinite(self.axle_offset))
            or np.any(self.body_bounds[1]<=self.body_bounds[0])
            or not math.isfinite(self.padding_m) or self.padding_m<0
            or not math.isfinite(self.radius) or self.radius<=0):
            raise ValueError('Invalid raster/footprint geometry')
        self.image=image.copy();self.blocked=self.image!=free_value
        self.height,self.width=image.shape
        self.map_hi=self.origin+self.resolution*np.array([self.width,self.height])
        self.local_center=self.body_bounds.mean(axis=0)
        self.half=(self.body_bounds[1]-self.body_bounds[0])/2
        self.padded_half=self.half+self.padding_m

    def _pose(self,pose,reference):
        pose=np.asarray(pose,dtype=float)
        if pose.shape==(4,4):pose=np.array([pose[0,3],pose[1,3],math.atan2(pose[1,0],pose[0,0])])
        if pose.shape!=(3,) or not np.all(np.isfinite(pose)):raise ValueError('Expected finite [x,y,yaw] or base 4x4 transform')
        if reference not in ('body','axle'):raise ValueError('Pose reference must be body or axle')
        c,s=math.cos(pose[2]),math.sin(pose[2]);rotation=np.array([[c,-s],[s,c]])
        body=pose[:2]-(rotation@self.axle_offset if reference=='axle' else 0.)
        return pose,rotation,body,body+rotation@self.local_center

    def _boundary_gap(self,center,rotation,half):
        extent=np.abs(rotation)@half
        lower=center-extent-self.origin
        upper=self.map_hi-center-extent
        return float(min(lower[0],lower[1],upper[0],upper[1]))

    def inspect_pose(self,pose,reference='body'):
        pose,rotation,body,center=self._pose(pose,reference)
        extent=np.abs(rotation)@self.padded_half
        lo=center-extent-self.radius;hi=center+extent+self.radius
        lower=np.floor((lo-self.origin)/self.resolution).astype(int)-1
        upper=np.floor((hi-self.origin)/self.resolution).astype(int)+1
        c0,c1=max(0,int(lower[0])),min(self.width-1,int(upper[0]))
        b0,b1=max(0,int(lower[1])),min(self.height-1,int(upper[1]))
        rows=cols=np.empty(0,dtype=int)
        if c0<=c1 and b0<=b1:
            r0,r1=self.height-1-b1,self.height-1-b0
            rows,cols=np.nonzero(self.blocked[r0:r1+1,c0:c1+1]);rows+=r0;cols+=c0
        centers=self.origin+self.resolution*np.column_stack((cols+.5,self.height-rows-.5))
        raw=rectangle_cell_gaps(center,rotation,self.half,centers,self.resolution/2)
        padded=rectangle_cell_gaps(center,rotation,self.padded_half,centers,self.resolution/2)
        raw_border=self._boundary_gap(center,rotation,self.half)
        padded_border=self._boundary_gap(center,rotation,self.padded_half)
        minimum_raw=min(raw_border,float(raw.min()) if len(raw) else float('inf'))
        minimum_padded=min(padded_border,float(padded.min()) if len(padded) else float('inf'))
        nearest=None
        if len(padded) and padded.min()<padded_border:
            index=int(padded.argmin())
            nearest=dict(row=int(rows[index]),column=int(cols[index]),
                occupancy_value=int(self.image[rows[index],cols[index]]),
                center_world_m=centers[index].tolist(),cell_size_m=self.resolution)
        else:nearest=dict(kind='outside_map_unknown',map_lower_world_m=self.origin.tolist(),map_upper_world_m=self.map_hi.tolist())
        if minimum_padded>self.radius:
            nearest=dict(kind='not_within_diagnostic_radius',clearance_lower_bound_m=self.radius)
        # Outside the expanded crop, every cell is at least radius from the
        # padded rectangle AABB. A farther reported distance is a lower bound.
        diagnostic=dict(passed=bool(minimum_padded>1e-9),pose_xyyaw=pose.tolist(),pose_reference=reference,
            body_origin_world_m=body.tolist(),padding_m=self.padding_m,
            padding_policy='Nav2 padFootprint: expand each body-local rectangle side',
            minimum_body_clearance_m=float(min(minimum_raw,self.radius)),
            minimum_padded_clearance_m=float(min(minimum_padded,self.radius)),
            body_gap_is_exact=bool(minimum_raw<=self.radius),
            padded_gap_is_exact=bool(minimum_padded<=self.radius),
            diagnostic_radius_m=self.radius,nearest_blocked=nearest,
            tested_blocked_cells=len(cols),unknown_and_outside_blocked=True,
            scope='Nav2 transit/turning only; no table or custom-dock exemption')
        return diagnostic

    def check_pose(self,pose,reference='body'):
        diagnostic=self.inspect_pose(pose,reference)
        if not diagnostic['passed']:raise NavigationClearanceError(diagnostic)
        return diagnostic

    def audit_path(self,poses,reference='axle',sample_step_m=.01,
                   sample_yaw_step_rad=.02,path_kind='nav2_planner',
                   certify_coarse_intervals=False):
        """Audit orientations and certify continuous interpolation between poses.

        The robot's maximum corner motion bounds the change in gap. Intervals
        whose endpoint clearance does not prove separation are bisected, rather
        than assuming coarse sampling proves a collision-free swept rectangle.
        Call separately for planner poses and the pre-handoff continuation.
        Do not include the subsequent custom dock under this Nav2 padding claim.
        """
        poses=np.asarray(poses,dtype=float)
        if poses.ndim!=2 or poses.shape[1]!=3 or not len(poses) or not np.all(np.isfinite(poses)):
            raise ValueError('Expected nonempty finite N×3 path poses')
        if sample_step_m<=0 or sample_yaw_step_rad<=0:raise ValueError('Path sample spacing must be positive')
        if reference not in ('body','axle'):raise ValueError('Pose reference must be body or axle')
        if path_kind not in ('nav2_planner','continuation_to_handoff','turning_sweep','actual_transit',
                             'departure_extension','braking_prediction'):
            raise ValueError('Audit planner, turning, and pre-handoff tail separately from custom dock')
        signs=np.array([[-1.,-1.],[-1.,1.],[1.,1.],[1.,-1.]])
        local=self.local_center+signs*self.padded_half-(self.axle_offset if reference=='axle' else 0.)
        radius=float(np.linalg.norm(local,axis=1).max())
        checks=0;minimum=float('inf');certified=float('inf');nearest=None
        def evaluate(pose):
            nonlocal checks,minimum,nearest
            diagnostic=self.check_pose(pose,reference);checks+=1
            if diagnostic['minimum_padded_clearance_m']<minimum:
                minimum=diagnostic['minimum_padded_clearance_m'];nearest=diagnostic
            return diagnostic['minimum_padded_clearance_m']
        def interval(a,b,ga,gb,depth=0):
            nonlocal certified
            translation=float(np.linalg.norm(b[:2]-a[:2]));angle=_wrap(b[2]-a[2])
            movement=translation+radius*abs(angle)
            bound=min(ga,gb)-movement/2
            if bound>1e-9:
                certified=min(certified,bound);return
            if depth>=16:
                raise NavigationClearanceError(dict(passed=False,reason='Swept interval cannot be certified at bounded refinement',
                    path_kind=path_kind,start_pose=a.tolist(),end_pose=b.tolist(),clearance_bound_m=bound))
            mid=(a+b)/2;mid[2]=a[2]+angle/2;gm=evaluate(mid)
            interval(a,mid,ga,gm,depth+1);interval(mid,b,gm,gb,depth+1)
        previous=poses[0].copy();previous_gap=evaluate(previous)
        whole_path_bound=None
        remaining=poses
        if certify_coarse_intervals and len(poses)>1:
            delta=np.diff(poses[:,2])
            angles=np.r_[0.,np.cumsum(np.arctan2(np.sin(delta),np.cos(delta)))]
            # Every point of each interpolated interval is inside this
            # maximum displacement from the checked initial footprint.
            # Distance to obstacles is 1-Lipschitz in footprint motion.
            movement=np.linalg.norm(poses[:,:2]-poses[0,:2],axis=1)+radius*np.abs(angles)
            bound=previous_gap-float(movement.max())
            # Keep useful clearance precision in the fast certificate. Nearer
            # paths retain the existing endpoint/refinement geometry checks.
            if bound>.10:
                whole_path_bound=certified=bound
                remaining=poses[:1]
        for start,end in zip(remaining,remaining[1:]):
            angle=_wrap(end[2]-start[2]);translation=float(np.linalg.norm(end[:2]-start[:2]))
            if certify_coarse_intervals:
                # The same maximum-corner-motion certificate can prove an
                # entire input interval. If it cannot, interval() still
                # bisects and checks geometry; no sample-only acceptance.
                current=end.copy();current[2]=start[2]+angle
                gap=evaluate(current);interval(previous,current,previous_gap,gap)
                previous,previous_gap=current,gap
                continue
            count=max(1,int(math.ceil((translation+radius*abs(angle))/sample_step_m)),
                      int(math.ceil(abs(angle)/sample_yaw_step_rad)))
            for alpha in np.linspace(0,1,count+1)[1:]:
                current=start+(end-start)*alpha;current[2]=start[2]+alpha*angle
                gap=evaluate(current);interval(previous,current,previous_gap,gap)
                previous,previous_gap=current,gap
        if not math.isfinite(certified):certified=minimum
        return dict(passed=True,path_kind=path_kind,pose_reference=reference,input_poses=len(poses),
            checked_poses=checks,padding_m=self.padding_m,minimum_sampled_padded_clearance_m=minimum,
            continuous_padded_clearance_lower_bound_m=certified,minimum_pose_diagnostic=nearest,
            interpolation='linear reference translation and shortest yaw; maximum-corner-motion bound with adaptive refinement',
            custom_dock_after_handoff_included=False,
            coarse_interval_certification=bool(certify_coarse_intervals),
            whole_path_initial_clearance_bound_m=whole_path_bound)
