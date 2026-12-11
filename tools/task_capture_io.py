"""Consume checked immutable artifacts from the public perception service."""
from hashlib import sha256
import json,shutil,os,subprocess,time
from pathlib import Path
from urllib.parse import urlparse,unquote
from uuid import uuid4

def capture_to_folder(cameras,out,*,pick_label='red can',place_label='yellow box',freeze_pair=None):
    from tools.ros_process import environment
    from tools.context import PROJECT_ROOT
    out=Path(out);out.mkdir(parents=True,exist_ok=False)
    coordination=os.environ.get('RBY1_PLAN_COORDINATION_DIR')
    if coordination:
        from rby1_mobile_manipulation.runtime import atomic_json
        atomic_json(Path(coordination)/'task_phase.json',dict(phase='OBSERVING',module='perception',active=True,cameras=list(cameras)))
    req=dict(request_id=uuid4().hex,camera_ids=list(cameras),pick_label=pick_label,place_label=place_label,
      min_frames=10 if any(c.startswith('table') for c in cameras) else 6,max_observation_age_s=7.)
    if freeze_pair:req['freeze_pair']=list(freeze_pair)
    request=out/'capture_request.json';response=out/'capture_response.json';request.write_text(json.dumps(req))
    with (out/'client.log').open('w') as log:
        child=subprocess.Popen([os.environ['RBY1_ROS_PYTHON'],'-m','tools.task_capture_client',str(request),str(response)],
          cwd=PROJECT_ROOT,env=environment(),stdout=log,stderr=subprocess.STDOUT)
        deadline=time.monotonic()+140.
        try:
            while child.poll() is None:
                stop=os.environ.get('RBY1_SKILL_STOP_PATH')
                if (stop and Path(stop).exists()) or time.monotonic()>deadline:raise RuntimeError('Capture wait cancelled or timed out')
                time.sleep(.03)
            if child.returncode:raise RuntimeError('Perception service client failed: '+str(out/'client.log'))
        finally:
            if child.poll() is None:
                child.terminate()
                try:child.wait(timeout=3.)
                except subprocess.TimeoutExpired:child.kill();child.wait()
    reply=json.loads(response.read_text());uri=urlparse(reply['artifact_uri'])
    if uri.scheme!='file' or uri.netloc:raise RuntimeError('Perception artifact is not a local file URI')
    path=Path(unquote(uri.path)).resolve()
    if sha256(path.read_bytes()).hexdigest()!=reply['artifact_sha256']:raise RuntimeError('Perception artifact hash mismatch')
    manifest=json.loads(path.read_text())
    if manifest.get('uses_simulator_object_poses_for_targets') is not False:raise RuntimeError('Unqualified perception artifact')
    for name,expected in manifest['files'].items():
        source=(path.parent/name).resolve()
        if not source.is_relative_to(path.parent) or sha256(source.read_bytes()).hexdigest()!=expected:
            raise RuntimeError('Perception observation content differs from the frozen artifact')
    for key,relative in manifest['artifacts'].items():
        if relative not in manifest['files']:raise RuntimeError('Unhashed perception artifact reference')
        target=out/('history.jsonl' if key=='tables' else key+'_frozen.json')
        shutil.copyfile(path.parent/relative,target)
    (out/'capture_manifest.json').write_text(json.dumps(manifest,indent=2))
    if coordination:atomic_json(Path(coordination)/'task_phase.json',dict(phase='FROZEN_TARGETS',module='perception',active=False))
    return reply
