"""One actual language/semantic-DB task through the existing short pick/place executor."""
import argparse,json,subprocess,sys,shutil
from contextlib import nullcontext
from pathlib import Path
from tools.context import PROJECT_ROOT as ROOT,CONFIG_DIR,RUNTIME_DIR
from tools.stable_observations import acquire_stable_window
from tools.freeze_topdown_candidate import build
from rby1_mobile_manipulation.runtime import atomic_json


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--name',required=True);p.add_argument('--commands-file',type=Path);p.add_argument('--remote-profile',type=Path,required=True);p.add_argument('--speed-profile',type=Path,default=CONFIG_DIR/'task_speed_profile.json');p.add_argument('--freeze-camera-rendering',action='store_true',default=True);p.add_argument('--preview-resolution',nargs=2,type=int,metavar=('WIDTH','HEIGHT'))
    p.add_argument('--ros-python', help='ROS-enabled Python for gateway and table1 perception')
    p.add_argument('--detection-device', default='cpu')
    p.add_argument('--preflight-only', action='store_true')
    p.add_argument('--descend-diagnostic-retime', action='store_true',
                   help='Use the provisional fixed DESCEND slowdown for a comparison run')
    a=p.parse_args()
    if not a.ros_python and (not a.commands_file or a.preflight_only):
        p.error('Local mode requires --commands-file; --preflight-only requires --ros-python')
    if a.ros_python and a.commands_file:
        p.error('Remote mode uses the fixed red can / yellow box task')
    if a.preview_resolution and (not a.freeze_camera_rendering or not 320<=a.preview_resolution[0]<=1920 or not 240<=a.preview_resolution[1]<=1080):p.error('Preview resolution requires frozen cameras and bounded 320..1920 x 240..1080 pixels')
    out=ROOT/'verification/short_can_sequence_20261103'/a.name;out.mkdir(parents=True,exist_ok=False)
    if a.ros_python:
        from tools.short_remote_io import run_remote
        run_remote(a, out)
        return
    from tools.demo_command_session import create_session
    demo=create_session(a.commands_file,out/'demo',scenario='short');text=demo.command(0)['text']
    def run(module,*args):subprocess.run([sys.executable,'-m',module,*map(str,args)],cwd=ROOT,check=True)
    def acquire(attempt):
        folder=out/f'detection_{attempt}';run('tools.two_camera_detection',text,'--max-updates',10,'--confidence',.10,'--no-debug-images','--output',folder);return folder
    detection,rejected=acquire_stable_window(acquire,build);rows=[json.loads(x) for x in (detection/'history.jsonl').read_text().splitlines()]
    resolution=demo.resolve(0,rows,detection/'history.jsonl');candidate=build(rows);candidate['object_id']='red_can';demo.check_frozen_pick(resolution,candidate)
    atomic_json(out/'observation_acquisition.json',dict(selected=str(detection),rejected=rejected))
    run('tools.prepare_integrated_yellow','--detection',detection,'--natural-torso')
    shutil.copy2(ROOT/'verification/frozen_blend_20261023/integrated_yellow_plan.json',out/'blending_plan.json')
    demo.event('EXECUTION_DISPATCHED',detection=str(detection),same_sdk_stream=True)
    (RUNTIME_DIR/'stop_pick_place').unlink(missing_ok=True)
    from tools.task_speed_profile import load_profile
    from tools.rgbd_render_policy import frozen_camera_rendering
    diagnostic_args = ['--descend-diagnostic-retime'] if a.descend_diagnostic_retime else []
    with frozen_camera_rendering(out,a.preview_resolution,load_profile(a.speed_profile)['rgbd_render_mode']) if a.freeze_camera_rendering else nullcontext():
        run('tools.run_frozen_blend','--global-route','--name',a.name,'--plan','integrated_yellow_plan.json','--yellow-place-detection',detection,'--remote-profile',a.remote_profile,'--speed-profile',a.speed_profile,*diagnostic_args)


if __name__=='__main__':main()
