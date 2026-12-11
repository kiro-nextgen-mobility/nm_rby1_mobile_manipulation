"""Bounded tabletop-cylinder fixture in local Isaac Sim; no object attachment."""
import argparse,json,subprocess,time,uuid
from tools.context import SIMULATOR_CONTAINER


def state():
    result=subprocess.run(['docker','exec',SIMULATOR_CONTAINER,'cat','/tmp/rby1_tabletop_state.json'],capture_output=True,text=True,check=True,timeout=5)
    data=json.loads(result.stdout)
    if time.time()-data['wall_time_unix']>3:raise RuntimeError('Tabletop state stale')
    return data


def request(action='spawn',position=(.55,-.25,1.02),radius=.025,height=.12,mass=.06,camera_eye=None,camera_target=None,shape='cylinder'):
    data={'id':str(uuid.uuid4()),'action':action,'position_m':list(position),'radius_m':radius,'height_m':height,'mass_kg':mass,'shape':shape}
    if camera_eye is not None:data['camera_eye_m']=list(camera_eye)
    if camera_target is not None:data['camera_target_m']=list(camera_target)
    subprocess.run(['docker','exec','-i',SIMULATOR_CONTAINER,'/isaac-sim/python.sh','-c',"import os,sys;p='/tmp/rby1_tabletop_request.json';open(p+'.tmp','w').write(sys.stdin.read());os.replace(p+'.tmp',p)"],input=json.dumps(data),text=True,check=True,timeout=5)
    deadline=time.monotonic()+6
    while time.monotonic()<deadline:
        try:
            result=state();ack=result.get('last_request')
            if ack and ack['id']==data['id']:
                if not ack['ok']:raise RuntimeError(ack.get('error'))
                if 'position_m' in result:return result
        except subprocess.CalledProcessError:pass
        time.sleep(.1)
    raise RuntimeError('Tabletop request timed out')


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('action',choices=['spawn','reset','relocate','status']);p.add_argument('--position',nargs=3,type=float,default=[.55,-.25,1.02]);a=p.parse_args()
    print(json.dumps(state() if a.action=='status' else request(a.action,a.position),indent=2))


if __name__=='__main__':main()
