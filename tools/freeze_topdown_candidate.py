"""Freeze one stable camera-derived top-down candidate. No SDK/robot commands."""
import argparse,hashlib,json,time,subprocess
from pathlib import Path
import numpy as np

def keep_or_freeze(candidate,path):
    if path.exists():return json.loads(path.read_text())
    if candidate is None:raise ValueError('No observation available to freeze')
    path.parent.mkdir(parents=True,exist_ok=True)
    with path.open('x') as f:json.dump(candidate,f,ensure_ascii=False,indent=2)
    return candidate

def build(rows):
    samples=[];stamps=[]
    for row in rows[-8:]:
        hits=[m for m in row['matches']['pick'] if m.get('cylinder_geometry',{}).get('ok')]
        if len(hits)!=1:raise ValueError('Exactly one fitted pick target required in every observation')
        samples.append(hits[0]);stamps.append(hits[0]['frame_time_unix'])
    if len(samples)<8 or len(set(stamps))<8:raise ValueError('Eight distinct observations required')
    centers=np.array([m['cylinder_geometry']['center_world_m'] for m in samples]);axes=np.array([m['cylinder_geometry']['axis_world'] for m in samples]);axis=axes.mean(0);axis[2]=0;axis/=np.linalg.norm(axis)
    position=np.median(centers,axis=0);spread=float(np.max(np.linalg.norm(centers-position,axis=1)));angles=np.degrees(np.arccos(np.clip(axes@axis,-1,1)))
    if spread>.005 or angles.max()>3:raise ValueError('Candidate observation is not stable enough')
    # TCP +Z is finger/approach direction. +Y follows can length; opposed
    # finger opening spans +X, across the can. This uses the existing TCP convention.
    z=np.array([0.,0.,-1.]);y=axis;x=np.cross(y,z);rotation=np.column_stack((x,y,z))
    grasp=np.eye(4);grasp[:3,:3]=rotation;grasp[:3,3]=position;pre=grasp.copy();pre[:3,3]=position-.15*z
    payload={'phase':'FROZEN','frame_id':'world','tool_frame':'right_grasp_tcp','object_query':samples[-1]['label'],'source_camera':samples[-1]['camera_id'],'provider':'camera_rgbd_horizontal_cylinder_geometry','frozen_at_wall_time':time.time(),'last_observation_time':stamps[-1],'grasp_pose_world':grasp.tolist(),'pregrasp_pose_world':pre.tolist(),'can_axis_world':axis.tolist(),'fitted_radius_m':float(np.median([s['cylinder_geometry']['radius_m'] for s in samples])),'approach_distance_m':.15,'stability':{'observations':8,'center_max_deviation_m':spread,'axis_max_deviation_deg':float(angles.max())},'orientation_convention':'+Z downward approach; +Y can long axis; +X finger opposition across can','occlusion_policy':'Keep frozen world poses even when detections disappear or change; explicit removal/rearm required','robot_command_enabled':False,'collision_check_performed':False,'uses_simulator_object_poses':False,'scope':'One geometric visualization candidate; no reachability, contact or physical grasp validation'}
    payload['id']=hashlib.sha256(json.dumps(payload,sort_keys=True).encode()).hexdigest()[:16];return payload

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--history',required=True,type=Path);p.add_argument('--output',required=True,type=Path);p.add_argument('--send',action='store_true');a=p.parse_args()
    candidate=None
    if not a.output.exists():candidate=build([json.loads(x) for x in a.history.read_text().splitlines()])
    frozen=keep_or_freeze(candidate,a.output)
    if a.send:subprocess.run(['docker','exec','-i','rby1-research-isaac61','tee','/tmp/rby1_frozen_topdown_candidate.json'],input=json.dumps(frozen),text=True,stdout=subprocess.DEVNULL,check=True)
    print(json.dumps(frozen,ensure_ascii=False,indent=2))
if __name__=='__main__':main()
