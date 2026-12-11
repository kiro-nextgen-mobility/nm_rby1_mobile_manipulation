"""Select robot/overview viewport or export current simulated head RGB-D frames."""
import argparse,json,subprocess
from pathlib import Path
from tools.context import SIMULATOR_CONTAINER,PROJECT_ROOT

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('action',choices=['robot','overview','mount','capture','status']);args=p.parse_args()
    if args.action in ('robot','overview','mount'):
        subprocess.run(['docker','exec','-i',SIMULATOR_CONTAINER,'/isaac-sim/kit/python/bin/python3','-c',"import sys,os;from pathlib import Path;p=Path('/tmp/rby1_head_camera_view.json');p.with_suffix('.tmp').write_text(sys.stdin.read());os.replace(p.with_suffix('.tmp'),p)"],input=json.dumps({'view':args.action}),text=True,check=True);print('Requested viewport:',args.action);return
    state=json.loads(subprocess.check_output(['docker','exec',SIMULATOR_CONTAINER,'cat','/tmp/rby1_head_rgbd/state.json'],text=True))
    if args.action=='capture':
        import time
        subprocess.run(['docker','exec',SIMULATOR_CONTAINER,'touch','/tmp/rby1_head_rgbd_snapshot'],check=True)
        deadline=time.monotonic()+5
        while subprocess.run(['docker','exec',SIMULATOR_CONTAINER,'test','-e','/tmp/rby1_head_rgbd_snapshot']).returncode==0:
            if time.monotonic()>deadline:raise RuntimeError('Snapshot request timed out')
            time.sleep(.1)
        time.sleep(.2)
        dest=PROJECT_ROOT/'runtime/head_rgbd';dest.mkdir(exist_ok=True)
        for name in ('rgb.png','depth.png','depth_m.npy','state.json'):subprocess.run(['docker','cp',SIMULATOR_CONTAINER+':/tmp/rby1_head_rgbd/'+name,str(dest/name)],check=True)
        print(dest)
    else:print(json.dumps(state,indent=2))
if __name__=='__main__':main()
