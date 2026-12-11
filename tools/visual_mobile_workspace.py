"""Scenario-specific, read-only IK/FCL workspace audit. No robot commands."""
import argparse, json, math, time
from pathlib import Path
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation
from tools.context import CONFIG_DIR, PROJECT_ROOT, RUNTIME_DIR
from tools.scene import snapshot
from tools.execute_planned_trajectory import CollisionMonitor
from rby1_mobile_manipulation.adapters.sdk import LocalSdk
from rby1_mobile_manipulation.core.tool_frame import FixedToolFrame
from rby1_mobile_manipulation.core.geometry import rotation_log
from rby1_mobile_manipulation.core.vertical_workspace_policy import allocate_height

OUT=PROJECT_ROOT/'verification/visual_mobile_20261021'

def profile():
    path=CONFIG_DIR/'pantry_visual_pregrasp.json'
    return json.loads(path.read_text()) if path.exists() else {}

def selection():
    return profile().get('workspace_selection') or json.loads((OUT/'selected_workspace.json').read_text())

def config():
    read=lambda n:json.loads((CONFIG_DIR/n).read_text())
    cfg=read('live_blending_config.json');cfg.update(read('stage2_pose_config.json'))
    cfg['tool_frame']=read('tool_frame.json')
    return cfg,read('default_pose.json'),read('torso_z_reference.json')

def approach_rotation(yaw=math.pi/2,pitch=60.,roll=0.):
    p=math.radians(pitch)
    R=np.array([[math.sin(p),0,math.cos(p)],[0,-1,0],[math.cos(p),0,-math.sin(p)]])
    return Rotation.from_euler('z',yaw).as_matrix()@R@Rotation.from_euler('z',roll,degrees=True).as_matrix()

def target_pose(center,rotation,offset=.12):
    T=np.eye(4);T[:3,:3]=rotation;T[:3,3]=np.asarray(center)-offset*rotation[:,2]
    return T

def collision_scene(raw,B):
    inv=np.linalg.inv(B)
    objects=[]
    for original in raw['obstacles']:
        o=dict(original)
        if raw.get('_verified_closed_fridge') and o['id'].endswith('Refrigerator031_sweep_envelope'):
            # Invert the known +Y one-metre planning-only sweep expansion.
            # Only permitted while fresh measured doors/drawers are closed.
            t=np.array(o['world_pose']);t[1,3]-=.5;s=np.array(o['size_m']);s[1]-=1.
            o.update(world_pose=t.tolist(),size_m=s.tolist(),scope='Closed fixture body AABB; live joint closure checked')
        objects.append(dict(o,frame_id='base',pose_base=(inv@np.asarray(o['world_pose'])).tolist()))
    return {'obstacles':objects}

def main():
    parser=argparse.ArgumentParser();parser.add_argument('--refine',action='store_true');parser.add_argument('--offset',type=float,default=.12);args=parser.parse_args()
    suffix=('_offset'+str(round(args.offset*1000))) if args.offset!=.12 else ('_refined' if args.refine else '')
    OUT.mkdir(exist_ok=True,parents=True);cfg,pose,ref=config();sdk=LocalSdk(cfg)
    dyn=sdk.dynamics;mod=sdk.model;names=list(mod.robot_joint_names);arm=list(mod.right_arm_idx);torso=list(mod.torso_idx)
    ds=dyn.make_state(['base','ee_right','link_torso_5'],names);q0=np.asarray(sdk.initial.position).copy();ds.set_q(q0);dyn.compute_forward_kinematics(ds)
    lower=np.asarray(dyn.get_limit_q_lower(ds)).reshape(-1);upper=np.asarray(dyn.get_limit_q_upper(ds)).reshape(-1)
    tool=FixedToolFrame(cfg['tool_frame']);base=np.asarray(snapshot()['world_transforms']['base'])
    raw=json.loads((OUT/'baseline/rby1_planning_scene_state.json').read_text())
    source=OUT/'workspace_collision_input.json';source.write_text(json.dumps({'isaac_scene':collision_scene(raw,base),'collision_margin_m':.015}))
    monitor=CollisionMonitor(source);rows=[];center=np.array([5.05,1.39,.800])
    try:
      for distance in ([.86,.84,.82,.80,.78,.76] if args.refine else [1.15,1.0,.9,.8,.75,.70,.65,.60,.55]):
        B=base.copy();B[1,3]=center[1]-distance;scene=collision_scene(raw,B)
        monitor.process.stdin.write(json.dumps({'update_scene':{'isaac_scene':scene,'collision_margin_m':.015}})+'\n');monitor.process.stdin.flush();monitor.read()
        for pitch in ([45.] if args.refine else [45.,60.,75.]):
          for roll in ([90.] if args.refine else [0.,90.,-90.]):
            T=target_pose(center,approach_rotation(pitch=pitch,roll=roll),args.offset);goal=np.linalg.inv(B)@T
            q=q0.copy();h,valid,_=allocate_height(goal[2,3],ref,cfg);desired=np.asarray(ref['base_to_torso_reference']).copy();desired[2,3]=h
            def torso_res(x):
              q[torso]=x;ds.set_q(q);dyn.compute_forward_kinematics(ds);a=np.asarray(dyn.compute_transformation(ds,0,2))
              return np.r_[a[:3,3]-desired[:3,3],.3*rotation_log(a[:3,:3].T@desired[:3,:3])]
            result=least_squares(torso_res,np.clip(ref['torso_joint_positions_rad'],lower[torso]+.05,upper[torso]-.05),bounds=(lower[torso]+.05,upper[torso]-.05),max_nfev=100)
            q[torso]=result.x
            def arm_res(x):
              q[arm]=x;ds.set_q(q);dyn.compute_forward_kinematics(ds);a=tool.pose(dyn.compute_transformation(ds,0,1))
              return np.r_[a[:3,3]-goal[:3,3],.25*rotation_log(a[:3,:3].T@goal[:3,:3])]
            solutions=[]
            for seed in [q0[arm],np.deg2rad([-35,-25,20,-90,0,60,0])]:
              a=least_squares(arm_res,np.clip(seed,lower[arm]+.08,upper[arm]-.08),bounds=(lower[arm]+.08,upper[arm]-.08),max_nfev=130)
              e=arm_res(a.x);solutions.append((np.linalg.norm(e),a.x.copy(),e.copy()))
            _,qa,e=min(solutions,key=lambda s:s[0]);q[arm]=qa
            monitor.process.stdin.write(json.dumps({'joint_positions':dict(zip(names,q.tolist()))})+'\n');monitor.process.stdin.flush();collision=monitor.read()
            margin=float(np.min(np.minimum(qa-lower[arm],upper[arm]-qa)))
            wrist=float(np.max(np.abs(np.rad2deg(qa[4:]))))
            reached=bool(valid and np.linalg.norm(e[:3])<.005 and np.linalg.norm(e[3:])/.25<math.radians(2))
            row={'object_forward_distance_m':distance,'pregrasp_offset_m':args.offset,'base_world':B.tolist(),'pitch_deg':pitch,'roll_deg':roll,'goal_world':T.tolist(),'joint_positions':q.tolist(),'position_error_m':float(np.linalg.norm(e[:3])),'orientation_error_deg':float(np.rad2deg(np.linalg.norm(e[3:])/.25)),'joint_margin_deg':float(np.rad2deg(margin)),'elbow_flex_deg':float(abs(np.rad2deg(qa[3]))),'wrist_max_deg':wrist,'collision':collision,'reachable':reached,'comfortable':bool(reached and not collision.get('collision',True) and margin>math.radians(12) and abs(qa[3])>math.radians(35) and wrist<90)}
            rows.append(row)
          print(distance,pitch,[(r['roll_deg'],r['comfortable'],round(r['position_error_m'],3),r['collision'].get('pairs')) for r in rows[-3:]],flush=True)
        (OUT/('workspace'+suffix+'.json')).write_text(json.dumps({'rows':rows,'scope':'Sampled full-pose IK and imported box/self FCL checks at endpoints; not a continuous collision-free path proof.'},indent=2))
    finally:monitor.close()
    feasible=[r for r in rows if r['comfortable']]
    if not feasible:raise RuntimeError('No comfortable sampled endpoint')
    # Prefer farthest feasible stance, then natural 60-degree approach and low wrist load.
    selected=min(feasible,key=lambda r:(-r['object_forward_distance_m'],abs(r['pitch_deg']-60),r['wrist_max_deg']))
    (OUT/('selected_workspace'+suffix+'.json')).write_text(json.dumps(selected,indent=2));print('SELECTED',selected['object_forward_distance_m'],selected['pitch_deg'],selected['roll_deg'])

if __name__=='__main__':main()
