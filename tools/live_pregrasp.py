"""Continuous camera-only pregrasp provider. Independent of any robot command."""
import argparse,json,time,hashlib,shutil
from collections import deque
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from tools.context import RUNTIME_DIR,PROJECT_ROOT
from rby1_mobile_manipulation.runtime import atomic_json

class LivePregraspProvider:
    def __init__(self,reference_rotation):
        self.reference_rotation=np.array(reference_rotation);self.samples=deque(maxlen=3);self.last_stamp=None;self.last_seen=0.;self.goal=None;self.phase='WAITING_FOR_TARGET'
    def update(self,record,now):
        hits=[x for x in record.get('matches',{}).get('pick',[]) if x.get('label')=='red can' and x.get('confidence',0)>=.15 and x.get('cylinder_geometry',{}).get('ok')]
        hits=[x for x in hits if 0<=now-x['frame_time_unix']<.8]
        if len(hits)!=1:
            if now-self.last_seen>.6:self.phase='HOLD_OCCLUDED' if self.goal else 'WAITING_FOR_TARGET';self.samples.clear()
            return self.output(now)
        hit=hits[0];stamp=hit['frame_time_unix']
        if stamp==self.last_stamp:return self.output(now)
        self.last_stamp=stamp;g=hit['cylinder_geometry'];center=np.array(g['center_world_m']);axis=np.array(g['axis_world'],dtype=float);axis[2]=0.;axis/=max(np.linalg.norm(axis),1e-9)
        if not (np.all(np.isfinite(center)) and .005<g['radius_m']<.08 and g.get('fit_residual_m',1)<.006):return self.output(now)
        self.samples.append((center,axis,hit));self.last_seen=now
        if len(self.samples)<3:return self.output(now)
        centers=np.array([s[0] for s in self.samples]);center=np.median(centers,axis=0)
        if max(np.linalg.norm(centers-center,axis=1))>.006:return self.output(now)
        z=np.array([0.,0.,-1.]);options=[]
        for sign in (1,-1):
            y=sign*axis;R=np.column_stack((np.cross(y,z),y,z));options.append(R)
        prior=self.reference_rotation if self.goal is None else np.array(self.goal['pregrasp_pose_world'])[:3,:3]
        R=min(options,key=lambda x:np.linalg.norm(Rotation.from_matrix(prior.T@x).as_rotvec()))
        if self.goal is not None:
            previous=np.array(self.goal['grasp_pose_world'])
            if np.linalg.norm(center-previous[:3,3])>.12:self.phase='HOLD_LARGE_JUMP';return self.output(now)
            if np.linalg.norm(center-previous[:3,3])<.0015 and np.linalg.norm(Rotation.from_matrix(prior.T@R).as_rotvec())<np.deg2rad(2):
                self.goal['observation_wall_time']=stamp;self.phase='TRACKING';return self.output(now)
        grasp=np.eye(4);grasp[:3,:3]=R;grasp[:3,3]=center;pre=grasp.copy();pre[2,3]+=.15
        payload={'frame_id':'world','tool_frame':'right_grasp_tcp','grasp_pose_world':grasp.tolist(),'pregrasp_pose_world':pre.tolist(),'can_axis_world':R[:,1].tolist(),'source_camera':hit['camera_id'],'observation_wall_time':stamp,'approach_distance_m':.15,'uses_simulator_object_poses':False,'provider':'YOLOE_RGBD_horizontal_cylinder','occlusion_policy':'Retain last accepted world goal; resume on three stable fresh camera observations'}
        payload['goal_id']=hashlib.sha256(json.dumps(payload,sort_keys=True).encode()).hexdigest()[:16];self.goal=payload;self.phase='TRACKING'
        return self.output(now)
    def output(self,now):
        if self.goal is not None and now-self.last_seen>.6 and self.phase=='TRACKING':self.phase='HOLD_OCCLUDED'
        return dict(self.goal or {},phase=self.phase,wall_time_unix=now,last_seen_wall_time=self.last_seen)

def main():
    p=argparse.ArgumentParser();p.add_argument('--output',type=Path,default=RUNTIME_DIR/'perception/live_pregrasp');a=p.parse_args();a.output.mkdir(parents=True,exist_ok=True);stop=a.output/'stop';stop.unlink(missing_ok=True)
    view=PROJECT_ROOT/'assets/visualizations/live_pregrasp.html'
    if view.exists():shutil.copy2(view,a.output/'view.html')
    frozen=json.loads((RUNTIME_DIR/'perception/frozen_topdown/current.json').read_text());provider=LivePregraspProvider(np.array(frozen['pregrasp_pose_world'])[:3,:3]);last=None
    with (a.output/'history.jsonl').open('a') as history:
        while not stop.exists():
            try:record=json.loads((RUNTIME_DIR/'perception/two_tables/latest.json').read_text())
            except (OSError,ValueError):record={}
            state=provider.update(record,time.time());atomic_json(a.output/'latest.json',state)
            key=(state.get('goal_id'),state['phase'])
            if key!=last:history.write(json.dumps(state)+'\n');history.flush();print(json.dumps(state),flush=True);last=key
            time.sleep(.05)
if __name__=='__main__':main()
