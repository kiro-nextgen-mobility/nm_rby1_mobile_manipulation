"""Detect red/pink and enter the preserved blended approach with remote continuation."""
import argparse,json,subprocess,sys,shutil
from pathlib import Path
from tools.context import PROJECT_ROOT as ROOT,CONFIG_DIR,RUNTIME_DIR
from tools.stable_observations import acquire_stable_window
from tools.freeze_topdown_candidate import build

def main():
 p=argparse.ArgumentParser();p.add_argument('--name',required=True);p.add_argument('--preview-resolution',nargs=2,type=int);p.add_argument('--speed-profile',type=Path);p.add_argument('--remote-profile',type=Path);inputs=p.add_mutually_exclusive_group();inputs.add_argument('--commands-file',type=Path);inputs.add_argument('--demo-request-dir',type=Path,help='Directory containing user-submitted commands.json');args=p.parse_args();out=ROOT/'verification/remote_can_sequence_20261028'/args.name;out.mkdir(parents=True,exist_ok=False)
 from tools.remote_motion_profile import load as load_motion_profile
 from tools.resume_remote_can_sequence import assert_navigation_environment
 motion_profile=load_motion_profile(args.remote_profile)
 assert_navigation_environment(motion_profile)
 demo=None;first_command='빨간색 캔을 분홍색 박스에 넣어줘'
 if args.commands_file is not None or args.demo_request_dir is not None:
  from tools.demo_command_session import create_session
  if motion_profile['study_scope']!='two_commands':raise ValueError('Directed demo requires an explicit two_commands remote profile')
  demo=create_session(args.commands_file or args.demo_request_dir/'commands.json',out/'demo')
  first_command=demo.command(0)['text']
 if motion_profile['navigation_backend']=='nav2':
  from tools.run_nav2_stack import ensure_running
  ensure_running()
 def run(module,*arguments):subprocess.run([sys.executable,'-m',module,*map(str,arguments)],cwd=ROOT,check=True)
 def acquire(attempt):
  folder=out/f'detection_{attempt}';run('tools.two_camera_detection',first_command,'--max-updates',10,'--confidence',.10,'--no-debug-images','--output',folder);return folder
 def validate(rows):
  candidate=build(rows)
  from tools.remote_can_sequence import box_at
  box_at(rows,'pink box');box_at(rows,'yellow box')
  if any(not any(h.get('container_geometry',{}).get('ok') for h in row['matches']['place']) for row in rows[-8:]):raise ValueError('Destination box must be valid in all eight observations')
  return candidate
 detection,rejected=acquire_stable_window(acquire,validate)
 selected_profile=args.remote_profile
 if demo is not None:
  from tools.remote_can_sequence import rows_at
  rows=rows_at(detection)
  demo.resolve(0,rows,detection/'history.jsonl');demo.resolve(1,rows,detection/'history.jsonl')
  selected_profile=out/'demo_remote_profile.json'
  selected_profile.write_text(json.dumps(dict(motion_profile,demo_session_file=str(demo.path)),ensure_ascii=False,indent=2))
  demo.event('EXECUTION_DISPATCHED',detection=str(detection.resolve()),remote_profile=str(selected_profile.resolve()),same_sdk_stream=True)
 run('tools.prepare_integrated_yellow','--detection',detection,'--natural-torso');shutil.copy2(ROOT/'verification/frozen_blend_20261023/integrated_yellow_plan.json',out/'first_pick_blend_plan.json');(RUNTIME_DIR/'stop_pick_place').unlink(missing_ok=True)
 extra=[] if selected_profile is None else ['--remote-profile',selected_profile]
 from tools.task_speed_profile import load_profile
 from tools.rgbd_render_policy import frozen_camera_rendering
 with frozen_camera_rendering(out,args.preview_resolution,load_profile(args.speed_profile)['rgbd_render_mode']):
  run('tools.run_frozen_blend',*extra,'--global-route','--remote-sequence','--name',args.name,'--plan','integrated_yellow_plan.json','--yellow-place-detection',detection,'--speed-profile',args.speed_profile or CONFIG_DIR/'task_speed_profile.json')
if __name__=='__main__':main()
