"""Spread furniture without enlarging it; stretch only room surfaces and zones."""
import numpy as np
from pxr import UsdGeom,Gf
ROOT='/World/Pantry'

def expand_scene(stage,factors):
    fx,fy=factors
    def mapped(v):return np.array([(v[0]+1)*fx-1,v[1]*fy,v[2]])
    def translate(prim):
        b=UsdGeom.BBoxCache(0,['default','render','proxy'],False,True).ComputeWorldBound(prim).ComputeAlignedRange()
        center=(np.array(b.GetMin())+np.array(b.GetMax()))/2
        if not np.all(np.isfinite(center)):return
        # Additional parent-space translation keeps the furniture shape and internal dimensions.
        x=UsdGeom.Xformable(prim);old=x.GetLocalTransformation();m=np.array(old).T;m[:3,3]+=mapped(center)-center
        x.ClearXformOpOrder();x.AddTransformOp().Set(Gf.Matrix4d(m.T.tolist()))
    def stretch(prim):
        x=UsdGeom.Xformable(prim);m=np.array(x.GetLocalTransformation()).T
        a=np.diag([fx,fy,1.,1.]);a[0,3]=fx-1
        x.ClearXformOpOrder();x.AddTransformOp().Set(Gf.Matrix4d((a@m).T.tolist()))
    root=stage.GetPrimAtPath(ROOT)
    for p in root.GetChildren():
        name=p.GetName()
        if name in ('Materials',):continue
        if name in ('Walls','Zones','FloorBoards'):
            for c in p.GetChildren():stretch(c)
        elif name=='Collisions':
            for c in p.GetChildren():
                if c.GetName().startswith('Wall'):stretch(c)
                # table parts must share the table centre, not spread individual legs.
                else:
                    table=c.GetName().split('_')[0]
                    # Translation uses the original table group's bound, before its later move.
                    tp=stage.GetPrimAtPath(ROOT+'/'+table)
                    b=UsdGeom.BBoxCache(0,['default','render']).ComputeWorldBound(tp).ComputeAlignedRange();v=(np.array(b.GetMin())+np.array(b.GetMax()))/2
                    x=UsdGeom.Xformable(c);m=np.array(x.GetLocalTransformation()).T;m[:3,3]+=mapped(v)-v;x.ClearXformOpOrder();x.AddTransformOp().Set(Gf.Matrix4d(m.T.tolist()))
        elif name=='Furnishings':
            for c in p.GetChildren():
                if any(c.GetName().startswith(n) for n in ('RearPanel','LeftPanel','RightPanel','Brick','Window')):stretch(c)
                else:translate(c)
        elif name=='Labels':
            for c in p.GetChildren():translate(c)
        elif name in ('Floor','EntranceThreshold'):stretch(p)
    # Move tables last so collision offsets above use the original centres.
    for p in root.GetChildren():
        if p.GetName().startswith('table'):translate(p)
