"""Set a live pantry refrigerator door target; no robot SDK commands.
Usage: python -m tools.set_fridge_door 60 [--door freezer]
"""
import argparse,json,subprocess,time,uuid
from tools.context import SIMULATOR_CONTAINER

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('degrees',type=float);p.add_argument('--door',choices=['fridge','freezer'],default='fridge');args=p.parse_args()
    if not 0<=args.degrees<=90:p.error('degrees must be within 0..90')
    request={'id':str(uuid.uuid4()),'joint':args.door+'_door_joint','target_deg':args.degrees}
    subprocess.run(['docker','exec','-i',SIMULATOR_CONTAINER,'/isaac-sim/kit/python/bin/python3','-c',"import sys,os;from pathlib import Path;p=Path('/tmp/rby1_fixture_request.json');t=p.with_suffix('.tmp');t.write_text(sys.stdin.read());os.replace(t,p)"],input=json.dumps(request),text=True,check=True)
    deadline=time.monotonic()+60
    while time.monotonic()<deadline:
        result=subprocess.run(['docker','exec',SIMULATOR_CONTAINER,'cat','/tmp/rby1_pantry_state.json'],capture_output=True,text=True)
        if result.returncode==0:
            command=json.loads(result.stdout).get('fixture_command',{})
            if command.get('id')==request['id'] and command['error_deg']<1.:
                print(json.dumps(command,indent=2));return
        time.sleep(.3)
    raise TimeoutError('No measured fixture confirmation; inspect simulator log')
if __name__=='__main__':main()
