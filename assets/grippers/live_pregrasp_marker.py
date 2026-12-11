"""Viewport debug marker plus bounded, explicit test stimuli; no control goals."""
import json,time
from pathlib import Path
import numpy as np
from pxr import UsdGeom,Gf
DRAW=None
LAST=None
LAST_REQUEST=None
BODY=None

def update(stage):
    global DRAW,LAST,LAST_REQUEST,BODY
    # Visualization is a post-detection host overlay; never alter camera RGB.
    # Actual simulator movement/visibility is only a validation stimulus. It is
    # never read by the camera-only pose provider or arm controller.
    request=Path('/dev/shm/rby1_live_test_request.json')
    if not request.exists():return
    r=json.loads(request.read_text())
    if r['id']==LAST_REQUEST:return
    prim='/World/PantryTwoTables/red_can'
    from isaacsim.core.prims import SingleRigidPrim
    if BODY is None:
        BODY=SingleRigidPrim(prim_path=prim,name='live_test_red_can');BODY.initialize()
    body=BODY;pos,quat=body.get_world_pose()
    if 'position_world_m' in r:
        pos=np.array(r['position_world_m'],float)
        if not (5.35<pos[0]<5.7 and 1.32<pos[1]<1.52 and .76<pos[2]<.82):raise ValueError('Can move outside test tabletop envelope')
        transform=UsdGeom.Xformable(stage.GetPrimAtPath(prim));matrix=transform.GetLocalTransformation();matrix.SetTranslateOnly(Gf.Vec3d(*map(float,pos)));transform.MakeMatrixXform().Set(matrix)
        body.set_world_pose(position=pos,orientation=quat)
    occ=UsdGeom.Cube.Define(stage,'/World/LivePregraspTestOccluder');occ.CreateSizeAttr(1.)
    UsdGeom.XformCommonAPI(occ).SetTranslate(Gf.Vec3d(float(pos[0]),float(pos[1]),1.45));UsdGeom.XformCommonAPI(occ).SetScale(Gf.Vec3f(.14,.14,.01))
    if r.get('occlude',False):UsdGeom.Imageable(occ).MakeVisible()
    else:UsdGeom.Imageable(occ).MakeInvisible()
    LAST_REQUEST=r['id'];Path('/dev/shm/rby1_live_test_ack.json').write_text(json.dumps({'id':r['id'],'wall_time_unix':time.time(),'position_world_m':np.asarray(pos).tolist(),'occlude':r.get('occlude',False)}))
