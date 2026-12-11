"""Natural command -> existing two-camera detector/DB -> preserved source blend -> cart."""
import argparse,json,subprocess,sys,time
from contextlib import ExitStack
from datetime import datetime,timezone
from pathlib import Path
import numpy as np
from tools.context import PROJECT_ROOT as ROOT,CONFIG_DIR,RUNTIME_DIR
from tools.stable_observations import acquire_stable_window
from tools.freeze_topdown_candidate import build
from tools.cart_perception import observe
from tools.cart_disposal import station_from_camera
from tools.demo_command_session import semantic_db_class
from rby1_mobile_manipulation.runtime import atomic_json

def resolve_command(rows,cavity,out,database_path=None):
    parsed=json.loads((out/'table_perception/command.json').read_text());candidate=build(rows)
    if candidate.get('source_camera')!='table1':raise ValueError('This cart episode requires the red can on the first table')
    if parsed.get('pick')!='red can' or not all(word in parsed.get('place','') for word in ('left','trash','cart')):raise ValueError('Cart demo requires red can and the left cart trash bin')
    station=station_from_camera(cavity);table_station=json.loads((CONFIG_DIR/'base_navigation.json').read_text())['stations']['table1'];point=np.array(candidate['grasp_pose_world'])[:3,3]
    stamp=datetime.now(timezone.utc).isoformat()
    def item(identifier,name,aliases,kind,roles,sensor,zone,xyz,stance,evidence):
        return dict(object_id=identifier,canonical_name=name,aliases=aliases,semantic_class=kind,capabilities=roles,source_sensor=sensor,zone=zone,status='AVAILABLE',object_pose=dict(zip(('x','y','z'),map(float,xyz))),approach_pose=dict(zip(('x','y','yaw'),map(float,stance))),approach_clearance_m=.33,observation=evidence,location_reference='camera:'+sensor,updated_at=stamp)
    items=[item('red_can','red can',['red can'],'can',['pick'],candidate['source_camera'],'first_table',point,table_station['work_pose'],candidate),
        item('cart_left_bin','left cart trash bin',[parsed['place'],'left trash can of cleaning cart'],'trash_bin',['place'],'cart','cleaning_cart',cavity['position_world_m'],station['work_pose'],cavity)]
    seed=out/'semantic_seed.json';atomic_json(seed,dict(frame_id='world',objects=items));database_path=Path(database_path) if database_path is not None else out/'semantic_map.sqlite3';database=semantic_db_class()(database_path)
    try:
        count=database.load_seed(seed);resolution={role:database.find(parsed[role]) for role in ('pick','place')}
    finally:database.close()
    if any(resolution[role] is None or role not in resolution[role]['capabilities'] for role in resolution):raise ValueError('No executable current camera-derived semantic match')
    result=dict(input=parsed['input'],parsed=parsed,resolved=resolution,objects_ingested=count,station=station,database=str(database_path.resolve()),uses_simulator_object_poses_for_targets=False)
    atomic_json(out/'semantic_resolution.json',result);return result

def run(out,name,text,sink_command=None,record_gate=None,speed_profile=None,preview_resolution=None):
    out=Path(out).resolve();out.mkdir(parents=True,exist_ok=False);result=dict(passed=False,object_attachment=False)
    def execute(module,*args,ros=False,log=None):
        command=[sys.executable,'-m',module,*map(str,args)]
        if ros:command=['bash','-c','source /opt/ros/humble/setup.bash\nsource scripts/env.sh\nexec "$@"','cart-task',*command]
        subprocess.run(command,cwd=ROOT,check=True,stdout=log,stderr=subprocess.STDOUT if log else None)
    resources=ExitStack();preflight=None
    try:
        from tools.task_speed_profile import load_profile
        selected_speed=load_profile(speed_profile)
        atomic_json(out/'speed_profile.json',selected_speed)
        from tools.run_nav2_stack import ensure_running
        ensure_running()
        detection=out/'table_perception'
        execute('tools.two_camera_detection',text,'--max-updates','10','--confidence','.10','--include-box-context','--no-debug-images','--output',detection,log=(out/'perception.log').open('w'))
        rows=[json.loads(line) for line in (detection/'history.jsonl').read_text().splitlines()]
        from tools.remote_can_sequence import box_at
        build(rows);box_at(rows,'yellow box');cavity=observe(out/'cart_perception');resolution=resolve_command(rows,cavity,out)
        session=None
        frozen_sink=None
        if sink_command is not None:
            from tools.weekend_perception import observe_sink
            frozen_sink=observe_sink(out/'sink_session/perception')
        # All task targets now come from frozen RGB-D observations. Physics
        # and contact guards remain live while rendering/metadata is suspended.
        from tools.rgbd_render_policy import frozen_camera_rendering
        resources.enter_context(frozen_camera_rendering(out,preview_resolution if preview_resolution is not None else ([1280,720] if record_gate is None else None),selected_speed['rgbd_render_mode']))
        if sink_command is not None:
            # Nominal kitchen IK/collision planning is read-only and independent
            # of the can mission. Run it during source approach/cart transport.
            session=out/'sink_session/session.json'
            preflight=subprocess.Popen([sys.executable,'-m','tools.cart_sink_session',
                '--prepare-output',str(out/'sink_session'),'--frozen',str(out/'sink_session/perception/frozen.json'),
                '--text',sink_command,'--database',str(out/'semantic_map.sqlite3'),
                '--speed-profile',str(out/'speed_profile.json')],cwd=ROOT,
                stdout=(out/'sink_preflight.log').open('w'),stderr=subprocess.STDOUT)
        execute('tools.prepare_integrated_yellow','--detection',detection,'--natural-torso',log=(out/'source_preparation.log').open('w'))
        from tools.remote_motion_profile import DEFAULTS,load
        baseline=load(ROOT/'verification/frozen_blend_20261023/demo_curved_hq_20261030_take02/pick_place/remote_profile.json')
        profile={key:baseline[key] for key in [*DEFAULTS,'forward_only_transit'] if key in baseline}
        profile.update(study_scope='first_command',cart_cavity_file=str(out/'cart_perception/frozen.json'),verification_status='current_cart_trial_unverified',render_hz=15)
        if session is not None:profile['cart_sink_session_file']=str(session)
        remote=out/'cart_remote_profile.json';atomic_json(remote,profile)
        if record_gate is not None:
            deadline=time.monotonic()+60
            while not Path(record_gate).exists():
                if time.monotonic()>deadline:raise RuntimeError('Recording gate timed out')
                time.sleep(.1)
        (RUNTIME_DIR/'stop_pick_place').unlink(missing_ok=True)
        execute('tools.run_frozen_blend','--global-route','--cart-disposal','--name',name,'--plan','integrated_yellow_plan.json','--yellow-place-detection',detection,'--remote-profile',remote,'--speed-profile',out/'speed_profile.json',ros=True,log=(out/'execution.log').open('w'))
        source=ROOT/'verification/frozen_blend_20261023'/name;physical=json.loads((source/'pick_place/cart_result.json').read_text());blending=json.loads((source/'integrated_result.json').read_text())
        if not physical['passed'] or not blending['passed']:raise RuntimeError('Cart physical/blending result failed')
        if preflight is not None and preflight.wait(timeout=5.)!=0:raise RuntimeError('Sink read-only preflight failed')
        if session is not None:
            chain=json.loads((source/'pick_place/cart_sink/result.json').read_text())
            if not chain['passed']:raise RuntimeError('Cart-to-sink continuation failed')
            result['cart_sink']=chain
        result.update(passed=True,physical=physical,source_run=str(source),semantic_resolution=str(out/'semantic_resolution.json'),same_sdk_stream=True,finished_wall_time_unix=time.time())
    except Exception as exc:result.update(error=str(exc));raise
    finally:
        if preflight is not None and preflight.poll() is None:
            preflight.terminate();preflight.wait(timeout=5.)
        resources.close()
        atomic_json(out/'result.json',result)

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',type=Path,required=True);p.add_argument('--name',required=True);p.add_argument('--command',default='빨간색 캔을 청소 카트의 왼쪽 쓰레기통에 버려줘');p.add_argument('--sink-command');p.add_argument('--record-gate',type=Path);p.add_argument('--speed-profile',type=Path);p.add_argument('--preview-resolution',nargs=2,type=int);a=p.parse_args()
    if not a.name.replace('_','').replace('-','').isalnum():p.error('Use a simple run name')
    run(a.output,a.name,a.command,a.sink_command,a.record_gate,a.speed_profile,a.preview_resolution)
