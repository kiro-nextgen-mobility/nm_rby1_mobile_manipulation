"""Conservative surface boxes from the actual native cart triangles; keep the top cavity open."""
import json,math
from functools import lru_cache
import numpy as np
from tools.context import PROJECT_ROOT
from tools.weekend_manipulation import StationGuard
from tools.table_work_stance import segment_box_distance

@lru_cache(maxsize=1)
def native_cart_boxes():
    from tools.portable_collision_geometry import load
    exported = load()
    if exported is not None: return exported['cart_boxes']
    from pxr import Usd,UsdGeom
    stage=Usd.Stage.Open(str(PROJECT_ROOT/'vendor/rby1-sim-isaac/assets/research_environment/pantry/scene.usd'))
    path='/World/Pantry/NavigationObstacles/cleaning_cart/Asset/SM_SupplyCart_03a'
    mesh=UsdGeom.Mesh(stage.GetPrimAtPath(path));T=np.array(UsdGeom.Xformable(mesh).ComputeLocalToWorldTransform(0)).T
    points=np.array(mesh.GetPointsAttr().Get(),float);points=points@T[:3,:3].T+T[:3,3]
    indices=np.array(mesh.GetFaceVertexIndicesAttr().Get());counts=np.array(mesh.GetFaceVertexCountsAttr().Get());offset=0;triangles=[]
    for count in counts:
        face=indices[offset:offset+count];offset+=count
        for j in range(1,count-1):triangles.append(points[face[[0,j,j+1]]])
    triangles=np.array(triangles);lo=triangles.min(1)-.001;hi=triangles.max(1)+.001
    # Each box encloses one real triangle. No fill operation spans the bin.
    return [dict(path=path+'/triangle_'+str(i),lo=a,hi=b) for i,(a,b) in enumerate(zip(lo,hi))]

@lru_cache(maxsize=1)
def cart_camera_boxes():
    """Include all enabled physical wall-boom parts, even without map metadata."""
    from tools.portable_collision_geometry import load
    exported = load()
    if exported is not None: return exported['cart_camera_boxes']
    from pxr import Usd,UsdGeom,UsdPhysics
    path=PROJECT_ROOT/'vendor/rby1-sim-isaac/assets/research_environment/pantry/cart_station/station.usd'
    stage=Usd.Stage.Open(str(path));cache=UsdGeom.BBoxCache(0,['default','render','proxy'],False,True);boxes=[]
    for prim in stage.Traverse():
        if not prim.HasAPI(UsdPhysics.CollisionAPI) or UsdPhysics.CollisionAPI(prim).GetCollisionEnabledAttr().Get()is False:continue
        bounds=cache.ComputeWorldBound(prim).ComputeAlignedRange()
        boxes.append(dict(path=str(prim.GetPath()),lo=np.array(bounds.GetMin()),hi=np.array(bounds.GetMax())))
    if len(boxes)!=4:raise RuntimeError('Expected the four physical cart camera mounting parts')
    return boxes

class CartWorkGuard(StationGuard):
    def __init__(self,m,work_pose,gate_pose):
        super().__init__(m);self.table_id='cart_native_surface';self.work_pose=np.asarray(work_pose,float)
        self.gate_pose=np.asarray(gate_pose,float)
        prefix='/World/Pantry/NavigationObstacles/cleaning_cart/'
        self._boxes=[box for box in self._boxes if not box['path'].startswith(prefix)]+native_cart_boxes()+cart_camera_boxes()
        self.check_held_can=False
    def check(self,B,q):
        report=super().check(B,q)
        if self.check_held_can:
            T=np.asarray(B)@np.array(self._dynamics.compute_transformation(self._state,0,self._indices['ee_right']))@self._tool
            a=T[:3,3]-.065*T[:3,1];b=T[:3,3]+.065*T[:3,1];radius=.075
            lo=np.array([box['lo'] for box in self._boxes]);hi=np.array([box['hi'] for box in self._boxes])
            gaps=np.linalg.norm(np.maximum(0,np.maximum(lo-np.maximum(a,b),np.minimum(a,b)-hi)),axis=1)-radius
            for i in np.flatnonzero(gaps<self.minimum_gap_m):gaps[i]=segment_box_distance(a,b,lo[i],hi[i])-radius
            if gaps.min()<self.minimum_gap_m:raise RuntimeError('Held-can cart surface clearance %.5fm'%gaps.min())
            report.update(held_can_capsule_gap_m=float(gaps.min()),held_can_envelope='TCP +/-65mm along can axis, 75mm capsule radius includes 45mm centroid-slip allowance')
        return report
    def can_replace_map_check(self,B):
        B=np.asarray(B);yaw=math.atan2(B[1,0],B[0,0]);w=self.work_pose;g=self.gate_pose
        direction=np.array([math.cos(w[2]),math.sin(w[2])]);delta=B[:2,3]-w[:2]
        return bool(-np.linalg.norm(w[:2]-g[:2])-.03<delta@direction<.02 and
            abs(delta@np.array([-direction[1],direction[0]]))<.05 and
            abs(math.atan2(math.sin(yaw-w[2]),math.cos(yaw-w[2])))<.06 and abs(B[2,3])<.02)
