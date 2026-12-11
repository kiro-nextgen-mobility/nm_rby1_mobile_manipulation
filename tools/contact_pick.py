"""Prepare a physical cylinder or sphere grasp and run the measured local-simulator experiment."""
import argparse,json,os,signal,shutil,subprocess,time
from pathlib import Path
import numpy as np
from tools.context import PROJECT_ROOT,RUNTIME_DIR,CONFIG_DIR
from tools.scene import snapshot,place
from tools.pose_goal import measured_controlled_tool
from tools.gripper import command,state as hand_state
from tools.tabletop import request,state as object_state
from rby1_mobile_manipulation.runtime import command_lock


def status():
    data=json.loads((RUNTIME_DIR/'live_blend_status.json').read_text())
    if time.time()-data['wall_time_unix']>2:raise RuntimeError('Controller status stale')
    return data


def wait_for(process,started,predicate,timeout):
    deadline=time.monotonic()+timeout
    while time.monotonic()<deadline:
        if process.poll() is not None:raise RuntimeError('Controller exited; inspect runtime/contact_*_launch.log')
        try:
            data=status()
            if data['wall_time_unix']>=started and predicate(data):return data
        except (FileNotFoundError,json.JSONDecodeError,RuntimeError):pass
        time.sleep(.15)
    raise RuntimeError('Controller wait timed out')


def stop(process):
    if process is None or process.poll() is not None:return
    (RUNTIME_DIR/'stop_live_blend').touch()
    try:wait_for(process,0,lambda d:d['phase'] in ('STOPPED','STOP_FAILED'),8)
    finally:
        process.send_signal(signal.SIGINT)
        try:process.wait(timeout=8)
        except subprocess.TimeoutExpired:
            process.terminate();process.wait(timeout=5)


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--record',action='store_true');p.add_argument('--object-shape',choices=['cylinder','sphere'],default='cylinder');p.add_argument('--radius',type=float);p.add_argument('--mass',type=float);p.add_argument('--approach-pitch',type=float);args=p.parse_args()
    if hand_state()['mode']!='physical_articulated':raise RuntimeError('Start scripts/run_contact_sim.sh first')
    # Refuse to interrupt another SDK owner. Each launched worker acquires the same lock.
    with command_lock():pass
    config=json.loads((CONFIG_DIR/'contact_pick_config.json').read_text())
    if args.approach_pitch is not None:
        if not 30<=args.approach_pitch<=90:raise ValueError('Approach pitch must be 30–90 degrees')
        config['approach_pitch_deg']=args.approach_pitch
    if args.radius is not None:config['cylinder_radius_m']=args.radius
    if args.mass is not None:config['cylinder_mass_kg']=args.mass
    if args.object_shape=='sphere':config['cylinder_height_m']=2*config['cylinder_radius_m']
    generated=RUNTIME_DIR/'contact_pick_config';shutil.copytree(CONFIG_DIR,generated,dirs_exist_ok=True)
    tuning=json.loads((generated/'grasp_posture_config.json').read_text());tuning.update(grasp_pitch_min_deg=config['approach_pitch_deg'],grasp_pitch_max_deg=config['approach_pitch_deg']);(generated/'grasp_posture_config.json').write_text(json.dumps(tuning,indent=2)+'\n')
    base=np.array(snapshot()['world_transforms']['base']);pregrasp=(base@np.r_[config['pregrasp_base_xy_m'],0,1])[:3];pregrasp[2]=config['pregrasp_world_z_m']
    env=os.environ.copy();env.setdefault('ROS_DOMAIN_ID','143');env['CYCLONEDDS_URI']=''
    process=None;logs=[];code=1
    def launch(script,extra):
        log=(RUNTIME_DIR/('contact_'+script+'_launch.log')).open('w');logs.append(log);started=time.time()
        proc=subprocess.Popen(['bash',str(PROJECT_ROOT/'scripts'/script),f'config_dir:={generated}',*extra],cwd=PROJECT_ROOT,env=env,stdout=log,stderr=subprocess.STDOUT)
        return proc,started
    try:
        command('open');place(pregrasp)
        process,started=launch('run_grasp_posture_ros.sh',['fixed_base:=true'])
        wait_for(process,started,lambda d:d['phase']=='REACHED_WAITING' and d['position_error_m']<.004 and d['orientation_error_deg']<1.,75)
        stop(process);process=None
        measured=measured_controlled_tool(snapshot());point=measured[:3,3]+config['approach_distance_m']*measured[:3,2]
        try:fixture=object_state()
        except (subprocess.CalledProcessError,RuntimeError):fixture=None
        if fixture and 'object' in fixture:
            if fixture['object'].get('shape','cylinder')!=args.object_shape or abs(fixture['object']['radius_m']-config['cylinder_radius_m'])>1e-6 or abs(fixture['object']['mass_kg']-config['cylinder_mass_kg'])>1e-6:raise RuntimeError('Fixture shape/dimensions/mass differ; restart contact simulator')
            if np.linalg.norm(np.array(fixture['object']['initial_position_m'])-point)>(.06 if args.object_shape=='sphere' else .03):raise RuntimeError('Existing fixture differs; restart contact simulator for a fresh scene')
            request('reset')
        else:
            request('spawn',point,config['cylinder_radius_m'],config['cylinder_height_m'],config['cylinder_mass_kg'],shape=args.object_shape)
        place([5,5,2])  # Keep the debug sphere outside the contact camera.
        process,started=launch('run_stage2_ros.sh',[])
        wait_for(process,started,lambda d:d['phase']=='WAITING_FOR_GOAL',15)
        module='tools.recording.record_contact_pick' if args.record else 'verification.verify_tabletop_pick'
        result=subprocess.run([str(PROJECT_ROOT/'.venv_ros/bin/python'),'-m',module,'--lift',str(config['lift_height_m']),'--stationary-before-close','--no-table-contact','--case-label','ORANGE' if args.object_shape=='sphere' else 'CYLINDER'],cwd=PROJECT_ROOT,env=env)
        code=result.returncode
    finally:
        stop(process)
        for log in logs:log.close()
        # Keep the goal at the measured approach pose for the next interactive session.
        place(pregrasp)
    raise SystemExit(code)


if __name__=='__main__':main()
