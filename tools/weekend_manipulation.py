"""Reuse the verified SDK manipulator for the new fixed-base work stations."""
from rby1_mobile_manipulation.adapters.sim_json import read_sim_json
import json,math
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from tools.context import CONFIG_DIR,PROJECT_ROOT
from tools.physical_pick_place import Manipulator
from tools.scene import snapshot
from tools.table_work_stance import TableWorkGuard,_collision_geometry,segment_box_distance
from tools.check_direct_ready_return import open_link_hulls


class StationGuard(TableWorkGuard):
    """Same model capsule/open-hand checks, using the station's actual boxes."""
    def __init__(self,m):
        raw=read_sim_json('rby1_pantry_state.json','rby1-research-isaac61');boxes=[]
        for item in raw['obstacles']:
            if item.get('planning_only') or not item.get('collision_enabled'):continue
            T=np.array(item['world_pose']);half=np.abs(T[:3,:3])@np.array(item['size_m'])/2
            if np.linalg.norm(np.maximum(0,abs(T[:2,3]-m.B[:2,3])-half[:2]))>1.5:continue
            boxes.append(dict(path=item['prim_path'],lo=T[:3,3]-half,hi=T[:3,3]+half))
        self._boxes=boxes;_,self._shapes=_collision_geometry('table1')
        self._links=['base']+sorted({s['link'] for s in self._shapes}-{'base'})+['ee_right','ee_left']
        self._indices={n:i for i,n in enumerate(self._links)};self._dynamics=m.d
        self._joint_count=len(m.sdk.model.robot_joint_names)
        self._state=m.d.make_state(self._links,m.sdk.model.robot_joint_names)
        self._tool=m.tool.copy();self._hand_hulls=open_link_hulls()
        self.minimum_gap_m=.008;self.table_id='sink_station';self.work_pose=m.B.copy()
        self._open_hulls=self._hand_hulls;self._geometry=None
        mounts=json.loads((PROJECT_ROOT/'assets/grippers/dg3f_b/mount.json').read_text())
        left=np.eye(4);left[:3,:3]=Rotation.from_euler('xyz',mounts['left']['rpy_rad']).as_matrix()
        left[:3,3]=np.array(mounts['wrist_to_gripper_xyz_m'])+[0,0,.1261]
        self._left_tool=left@np.array(json.loads((CONFIG_DIR/'tool_frame.json').read_text())['gripper_to_tcp'])
    def reference_check(self,B,q):
        report=super().check(B,q)
        from tools.check_direct_ready_return import hull_box_separation
        tcp=np.asarray(B)@np.array(self._dynamics.compute_transformation(self._state,0,self._indices['ee_left']))@self._left_tool
        for name,p,n,e in self._open_hulls:
            vertices=p@tcp[:3,:3].T+tcp[:3,3]
            for box in self._boxes:
                gap=hull_box_separation(vertices,n@tcp[:3,:3].T,e@tcp[:3,:3].T,box['lo'],box['hi'])
                if gap<self.minimum_gap_m:raise RuntimeError('Left hand station clearance %.6fm: %s / %s'%(gap,name,box['path']))
        return report
    def check(self,B,q):
        """Same capsules/SAT, with conservative vectorized broad-phase bounds."""
        from tools.check_direct_ready_return import hull_box_separation
        B=np.asarray(B);q=np.asarray(q)
        if B.shape!=(4,4) or q.shape!=(self._joint_count,) or not np.all(np.isfinite(np.r_[B.ravel(),q])):raise RuntimeError('Invalid station geometry')
        self._state.set_q(q);self._dynamics.compute_forward_kinematics(self._state)
        poses={name:B@np.array(self._dynamics.compute_transformation(self._state,0,index)) for name,index in self._indices.items()}
        lo=np.array([b['lo'] for b in self._boxes]);hi=np.array([b['hi'] for b in self._boxes]);minimum=(float('inf'),None,None)
        for shape in self._shapes:
            T=poses[shape['link']];a=T[:3,:3]@shape['a']+T[:3,3];b=T[:3,:3]@shape['b']+T[:3,3]
            gap=np.linalg.norm(np.maximum(0,np.maximum(lo-np.maximum(a,b),np.minimum(a,b)-hi)),axis=1)-shape['radius']
            for i in np.flatnonzero(gap<self.minimum_gap_m):gap[i]=segment_box_distance(a,b,lo[i],hi[i])-shape['radius']
            i=int(np.argmin(gap))
            if gap[i]<minimum[0]:minimum=(float(gap[i]),shape['path'],self._boxes[i]['path'])
        for side,tool,hulls in [('right',self._tool,self._hand_hulls),('left',self._left_tool,self._open_hulls)]:
            T=poses['ee_'+side]@tool
            for name,p,n,e in hulls:
                P=p@T[:3,:3].T+T[:3,3];gap=np.max(np.maximum(P.min(0)-hi,lo-P.max(0)),axis=1)
                for i in np.flatnonzero(gap<self.minimum_gap_m):gap[i]=hull_box_separation(P,n@T[:3,:3].T,e@T[:3,:3].T,lo[i],hi[i])
                i=int(np.argmin(gap))
                if gap[i]<minimum[0]:minimum=(float(gap[i]),side+'_hand/'+name,self._boxes[i]['path'])
        if minimum[0]<self.minimum_gap_m:raise RuntimeError('Station 3D clearance %.6fm < %.3fm: %s / %s'%(minimum[0],self.minimum_gap_m,minimum[1],minimum[2]))
        return dict(passed=True,table_id=self.table_id,minimum_gap_m=minimum[0],nearest_robot=minimum[1],nearest_obstacle=minimum[2],required_gap_m=self.minimum_gap_m,
            hand_model='Both articulated per-link convex hulls',broad_phase='Conservative AABB lower bounds; exact capsule/SAT refinement below required margin')
    def hand_posture(self,positions=None):
        """Use measured articulated hulls when closing; never lower an open hand through the counter."""
        if positions is None:self._hand_hulls=self._open_hulls;return
        from tools.gripper_contact_geometry import ContactGeometry
        if self._geometry is None:
            self._geometry=ContactGeometry();self._neutral_frames=self._geometry.frames(self._geometry.ready)
        frames=self._geometry.frames(positions);links=[]
        for name,p,n,e in self._open_hulls:
            old=np.linalg.inv(self._geometry.tcp)@self._neutral_frames[name]
            new=np.linalg.inv(self._geometry.tcp)@frames[name];change=new@np.linalg.inv(old)
            links.append((name,p@change[:3,:3].T+change[:3,3],n@change[:3,:3].T,e@change[:3,:3].T))
        self._hand_hulls=links
    def can_replace_map_check(self,B):
        # This class is for an explicitly fixed work base, never navigation.
        return bool(np.linalg.norm(np.asarray(B)[:2,3]-self.work_pose[:2,3])<.004)


class FruitManipulator(Manipulator):
    def __init__(self,*args,**kwargs):
        super().__init__(*args,**kwargs);self.object_id='apple'
        self.ready_q=self.q.copy()
        session=PROJECT_ROOT/'vendor/rby1-sim-isaac/assets/research_environment/pantry/weekend_session.json'
        if session.exists():
            cfg=json.loads(session.read_text())
            if cfg.get('enabled') and cfg.get('mission')=='fruit':
                for group,indices in [('torso',self.ti),('right_arm',self.ai),('left_arm',list(self.sdk.model.left_arm_idx))]:
                    values=cfg.get('initial_ready_pose',{}).get(group+'_deg')
                    if values is not None:self.ready_q[indices]=np.deg2rad(values)
        self.torso_posture_limits_deg=[2,35,70,35,2,65]
        self.speed_scale=2.;self.settle_time_s=.12;self.cartesian_step_m=.006
        from tools.task_speed_profile import load_profile,apply_reach_config
        self.speed_profile=load_profile();apply_reach_config(self.sdk.config,self.speed_profile)
        self.remote_profile=dict(unified_motion_speed=True,smooth_phase_clock=True)
        from tools.task_speed_profile import apply_manipulation_policy
        apply_manipulation_policy(self)
        reference=self.q.copy();ready=json.loads((CONFIG_DIR/'default_pose.json').read_text())
        reference[self.ti]=np.deg2rad(ready['torso_deg']);self.ds.set_q(reference);self.d.compute_forward_kinematics(self.ds)
        self.torso_xy_reference=np.array(self.d.compute_transformation(self.ds,0,2))[:2,3].copy()
    def obj(self):
        return self.obj_at_scene(snapshot())
    def obj_at_scene(self,frame):
        import time
        import os
        if os.environ.get('RBY1_GATEWAY_SOCKET'):
            from rby1_mobile_manipulation.adapters.sim_json import read_remote_state_at_sim
            data=read_remote_state_at_sim('sink_station_state',frame['simulation_time_s'])
        else:
            data=read_sim_json('rby1_sink_station_state.json','rby1-research-isaac61')
        if (time.time()-data['wall_time_unix']>1. or 'simulation_time_s' not in data or
                abs(data['simulation_time_s']-frame['simulation_time_s'])>.04):
            raise RuntimeError('Sink manipulation QA/TCP telemetry is not temporally coherent')
        if data.get('coherence'):
            atomic_path=self.out/'qa_coherence.jsonl'
            with atomic_path.open('a') as log:
                log.write(json.dumps(dict(data['coherence'],scene_simulation_time_s=frame['simulation_time_s'],
                    qa_simulation_time_s=data['simulation_time_s'],qa_source_wall_time_unix=data['source_wall_time_unix']))+'\n')
        return np.array(next(o['position_world_m'] for o in data['fruits'] if o['id']==self.object_id))
    def send(self,q):
        from rby1_mobile_manipulation.models import ControlCommand
        self.sdk.send(ControlCommand(q[self.ai],q[self.ti],0.,0.,{}))
    def check(self):
        if getattr(self,'work_table_guard',None):
            from tools.gripper import state
            hand=next(h for h in state()['hands'] if h['side']=='right')
            self.work_table_guard.hand_posture(hand['positions_deg'])
        s=super().check();B=np.array(s['world_transforms']['base'])
        if np.linalg.norm(B[:2,3]-self.B[:2,3])>.003 or np.linalg.norm(Rotation.from_matrix(B[:3,:3]@self.B[:3,:3].T).as_rotvec())>.01:
            raise RuntimeError('Fruit mission fixed base moved')
        return s


def top_down(yaw,tilt_deg=0.,pinch_roll_deg=0.):
    T=np.eye(4);T[:3,:3]=Rotation.from_euler('z',yaw).as_matrix()@Rotation.from_euler('y',-tilt_deg,degrees=True).as_matrix()@np.diag([1.,-1.,-1.])@Rotation.from_euler('z',pinch_roll_deg,degrees=True).as_matrix();return T


def endpoint_candidates(m,xyz,seed=None,preferred_yaw=None,tilt_deg=15.):
    """Fruit yaw is free: choose natural arm/waist, not a camera-frame yaw."""
    cache_key=tuple(np.round(np.r_[xyz,tilt_deg],5))
    cache=getattr(m,'endpoint_seed_cache',{}).get(cache_key)
    if cache is None:
        priors=getattr(m,'endpoint_seed_priors',{})
        nearby=[(float(np.linalg.norm(np.array(key[:3])-xyz)),values) for key,values in priors.items()
                if abs(float(key[3])-tilt_deg)<1e-6 and np.linalg.norm(np.array(key[:3])-xyz)<=.02]
        if nearby:cache=min(nearby,key=lambda item:item[0])[1]
    if cache is None and getattr(m,'endpoint_seed_cache_only',False):raise RuntimeError('No preflighted endpoint branch at this tilt')
    if cache is not None:
        choices=[]
        for _,q,pose in cache:
            try:
                pose=np.asarray(pose).copy();pose[:3,3]=xyz
                q=m.solve(np.asarray(pose),np.asarray(q),torso_yaw=float(q[m.ti[-1]]))
                arm=np.rad2deg(q[m.ai])
                if not (arm[3]<-30 and abs(arm[2])<105 and abs(arm[6])<115):continue
                m.work_table_guard.check(m.B,q)
                reference=m.q if seed is None else seed
                choices.append((float(np.linalg.norm(q[m.ix]-reference[m.ix])),q,np.asarray(pose)))
            except RuntimeError:continue
        if choices:
            if hasattr(m,'endpoint_seed_records'):m.endpoint_seed_records[cache_key]=choices
            return sorted(choices,key=lambda row:row[0])
        if getattr(m,'endpoint_seed_cache_only',False):raise RuntimeError('Preflighted branches cannot be retargeted at actual arrival')
    seed=m.q.copy() if seed is None else seed.copy();local=(np.linalg.inv(m.B)@np.r_[xyz,1])[:3]
    bearing=math.atan2(local[1],local[0]);shoulder_bearing=math.atan2(local[1]+.22,local[0]);bodyyaw=float(np.clip(.7*shoulder_bearing,-math.radians(55),math.radians(55)))
    baseyaw=math.atan2(m.B[1,0],m.B[0,0]);solutions=[];failures=[]
    # A 15-degree approach toward the object shortens required wrist reach
    # while keeping a downward grasp. Finger-roll choices do not change it.
    rolls=(0,90,-90,180,45,-45)
    for roll in rolls:
        pose=top_down(baseyaw+bearing,tilt_deg=tilt_deg,pinch_roll_deg=roll);pose[:3,3]=xyz
        for knee in (45.,60.,30.):
            q=seed.copy();q[m.ti[1:4]]=np.deg2rad([knee/2,-knee,knee/2]);q[m.ti[-1]]=bodyyaw
            try:
                solution=m.solve(pose,q,torso_yaw=bodyyaw);arm=np.rad2deg(solution[m.ai])
                natural=bool(arm[3]<-30 and abs(arm[2])<105 and abs(arm[6])<115)
                if not natural:raise RuntimeError('Unnatural elbow/upper-arm/wrist branch: '+str(np.round(arm,1).tolist()))
                if getattr(m,'work_table_guard',None):m.work_table_guard.check(m.B,solution)
                score=float(np.linalg.norm(solution[m.ix]-seed[m.ix])+.3*abs(math.radians(arm[3]+75)))
                solutions.append((score,solution,pose))
                break
            except RuntimeError as exc:failures.append(str(exc))
    if not solutions:raise RuntimeError('No natural collision-checked endpoint: '+str(failures[:8]))
    if hasattr(m,'endpoint_seed_records'):m.endpoint_seed_records[cache_key]=solutions
    return sorted(solutions,key=lambda r:r[0])


def checked_joint_path(m,end,start=None):
    start=m.q.copy() if start is None else start.copy();points=[]
    n=max(21,int(np.max(abs(end[m.ix]-start[m.ix]))/.025)+1)
    for alpha in np.linspace(0,1,n)[1:]:
        q=start+(end-start)*alpha;m.work_table_guard.check(m.B,q)
        m.ds.set_q(q);m.d.compute_forward_kinematics(m.ds);torso=np.array(m.d.compute_transformation(m.ds,0,2))
        if np.linalg.norm(torso[:2,3]-m.torso_xy_reference)>.004:raise RuntimeError('Joint path torso XY constraint')
        points.append(q)
    return points
