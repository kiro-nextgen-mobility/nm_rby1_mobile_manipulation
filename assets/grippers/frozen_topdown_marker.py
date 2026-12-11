"""Persistent visual-only frozen poses. No robot commands, contacts or moving targets."""
import json,time
from pathlib import Path
import numpy as np
from pxr import UsdGeom,Gf,Vt
STATE={}
ROOT='/World/FrozenTopDownCandidate'
def update(stage):
    request=Path('/tmp/rby1_frozen_topdown_candidate.json')
    if request.exists():
        data=json.loads(request.read_text())
        if STATE.get('id')!=data['id']:
            if stage.GetPrimAtPath(ROOT):stage.RemovePrim(ROOT)
            UsdGeom.Xform.Define(stage,ROOT)
            pre=np.asarray(data['pregrasp_pose_world']);grasp=np.asarray(data['grasp_pose_world'])
            def point(name,position,color,radius):
                p=UsdGeom.Sphere.Define(stage,ROOT+'/'+name);p.CreateRadiusAttr(radius);p.CreateDisplayColorAttr([Gf.Vec3f(*color)]);UsdGeom.XformCommonAPI(p).SetTranslate(Gf.Vec3d(*position))
            def line(name,a,b,color,width=.003):
                a=np.array(a);b=np.array(b);d=b-a
                p=UsdGeom.Cylinder.Define(stage,ROOT+'/'+name);p.CreateRadiusAttr(width/2);p.CreateHeightAttr(float(np.linalg.norm(d)));p.CreateDisplayColorAttr([Gf.Vec3f(*color)])
                matrix=Gf.Matrix4d(1).SetRotate(Gf.Rotation(Gf.Vec3d(0,0,1),Gf.Vec3d(*d).GetNormalized()));matrix.SetTranslateOnly(Gf.Vec3d(*((a+b)/2)));UsdGeom.Xformable(p).MakeMatrixXform().Set(matrix)
            for name,pose,col in [('Grasp',grasp,(1.,.7,.05)),('PreGrasp',pre,(0.,.9,1.))]:
                point(name,pose[:3,3],col,.007)
                for i,(axis,color) in enumerate([('X',(1.,.1,.1)),('Y',(.1,1.,.1)),('Z',(.1,.35,1.))]):line(name+axis,pose[:3,3],pose[:3,3]+(.08 if name=='PreGrasp' else .04)*pose[:3,i],color)
            line('Approach',pre[:3,3],grasp[:3,3],(0.,.9,1.),.002)
            axis=np.array(data['can_axis_world']);line('EstimatedCanAxis',grasp[:3,3]-.07*axis,grasp[:3,3]+.07*axis,(1.,.3,1.),.002)
            # Open fingertip markers from the existing model-derived TCP calibration.
            cfg=json.loads((Path(__file__).parent/'tool_frame.json').read_text())
            tcp=np.array(cfg['gripper_to_tcp'])
            for i,p in enumerate(cfg['reference_fingertip_centers_m']):
                local=np.linalg.inv(tcp)@np.r_[p,1.];tip=(pre@local)[:3]
                point('OpenTip'+str(i),tip,(0.,.8,.8),.004);line('FingerGuide'+str(i),tip-.06*pre[:3,2],tip,(0.,.8,.8),.002)
            STATE.update(id=data['id'],candidate=data,capture_at=time.monotonic()+3.)
            from isaacsim.core.utils.viewports import set_camera_view
            from omni.kit.viewport.utility import get_active_viewport
            set_camera_view(eye=np.array([6.05,.65,1.38]),target=grasp[:3,3]+[0,0,.07],camera_prim_path='/OmniverseKit_Persp');get_active_viewport().camera_path='/OmniverseKit_Persp'
        request.unlink()
    if not STATE:return
    result=dict(STATE['candidate']);result.update(marker_prim=ROOT,robot_command_enabled=False)
    Path('/tmp/rby1_frozen_topdown_state.json').write_text(json.dumps(result))
    if STATE.get('capture_at') and time.monotonic()>STATE['capture_at']:
        from omni.kit.viewport.utility import get_active_viewport,capture_viewport_to_file
        capture_viewport_to_file(get_active_viewport(),'/tmp/rby1_frozen_topdown.png');STATE['capture_at']=None
