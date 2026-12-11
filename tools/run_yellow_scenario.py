"""One entry point: detect/freeze, blended navigation/reach, grasp/place, live hold."""
import argparse,json,subprocess,sys,shutil
from pathlib import Path
import numpy as np
from tools.context import PROJECT_ROOT,RUNTIME_DIR,CONFIG_DIR

def main():
 p=argparse.ArgumentParser();p.add_argument('--name',required=True);p.add_argument('--speed-profile',type=Path);a=p.parse_args();out=PROJECT_ROOT/'verification/integrated_yellow_20261027'/a.name;out.mkdir(parents=True,exist_ok=False);detection=out/'detection'
 from tools.task_speed_profile import load_profile
 speed=load_profile(a.speed_profile);profile_path=out/'speed_profile.json';profile_path.write_text(json.dumps(speed,indent=2)+'\n')
 from tools.scene import snapshot
 import rby1_sdk as rby
 robot=rby.create_robot('127.0.0.1:50051','a')
 if not robot.connect():raise RuntimeError('Simulator unavailable')
 model=robot.model();q=np.array(robot.get_state().position);ready=json.loads((CONFIG_DIR/'default_pose.json').read_text());base=np.array(snapshot()['world_transforms']['base'])
 if base[2,2]<.995 or abs(base[2,3])>.02:raise RuntimeError('Restore upright robot before scenario')
 for group in ('torso','right_arm','left_arm'):
  if np.max(np.abs(np.degrees(q[list(getattr(model,group+'_idx'))])-ready[group+'_deg']))>2:raise RuntimeError('Restore ready pose before scenario')
 # Clear previous episodes only at explicit scenario start, never at handoff.
 (RUNTIME_DIR/'stop_pick_place').unlink(missing_ok=True)
 def run(module,*args):
  (out/'pipeline_status.json').write_text(json.dumps(dict(module=module,arguments=list(map(str,args))),indent=2)+'\n');subprocess.run([sys.executable,'-m',module,*map(str,args)],cwd=PROJECT_ROOT,check=True)
 from tools.stable_observations import acquire_stable_window
 from tools.freeze_topdown_candidate import build
 def acquire(attempt):
  folder=detection if attempt==1 else out/f'detection_retry{attempt}'
  run('tools.two_camera_detection','빨간색 캔을 노란색 박스에 넣어줘','--max-updates',10,'--output',folder)
  return folder
 detection,failures=acquire_stable_window(acquire,build)
 (out/'observation_acquisition.json').write_text(json.dumps(dict(selected_folder=str(detection),rejected_windows=failures,freeze_criteria_unchanged=True),indent=2)+'\n')
 run('tools.prepare_integrated_yellow','--detection',detection)
 shutil.copy2(PROJECT_ROOT/'verification/frozen_blend_20261023/integrated_yellow_plan.json',out/'blending_plan.json');shutil.copy2(PROJECT_ROOT/'runtime/perception/frozen_topdown/current.json',out/'frozen_candidate.json')
 run('tools.run_frozen_blend','--global-route','--name',a.name,'--plan','integrated_yellow_plan.json','--yellow-place-detection',detection,'--speed-profile',profile_path)
if __name__=='__main__':main()
