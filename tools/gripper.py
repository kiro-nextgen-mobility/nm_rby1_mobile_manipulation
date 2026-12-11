"""Control only the local Isaac DG-3F-B simulation; no hardware gripper driver."""
import argparse
import json
import os
import subprocess
import time
import uuid
from tools.context import SIMULATOR_CONTAINER


_ATOMIC_REQUEST_SCRIPT = '''set -eu
request_path=$1
temporary_path=$2
trap 'rm -f -- "$temporary_path"' EXIT HUP INT TERM
cat > "$temporary_path"
mv -f -- "$temporary_path" "$request_path"
trap - EXIT HUP INT TERM
'''


def _write_request(filename, data):
    """Keep simulator request/ack IO atomic without booting Isaac Python."""
    if filename not in ('rby1_gripper_request.json', 'rby1_gripper_drive_request.json'):
        raise ValueError('Unknown simulator gripper request file')
    destination = '/tmp/' + filename
    temporary = destination + '.' + str(uuid.uuid4()) + '.tmp'
    subprocess.run(['docker', 'exec', '-i', SIMULATOR_CONTAINER, 'sh', '-c',
                    _ATOMIC_REQUEST_SCRIPT, 'rby1-request-write', destination, temporary],
                   input=json.dumps(data), text=True, check=True, timeout=5)


def state():
    from rby1_mobile_manipulation.adapters.sim_json import read_sim_json
    data=read_sim_json('rby1_gripper_state.json',SIMULATOR_CONTAINER)
    if time.time()-data['wall_time_unix']>3:raise RuntimeError('Gripper state is stale; simulator must be playing')
    return data


def command(action,side='right',wait=True,closure=1.,force_n=5.,*,trace=None):
    if action not in ('open','close','grasp_force'):raise ValueError('Invalid simulator hand action')
    if not 0<=force_n<=10:raise ValueError('Simulator force command outside 0..10 N')
    current=state()
    if current['mode'] not in ('visual_open_close','physical_articulated'):raise RuntimeError('Supported gripper mode is not active')
    data={'id':str(uuid.uuid4()),'action':action,'side':side,'closure':float(closure),'force_n':float(force_n)}
    remote = bool(os.environ.get('RBY1_GATEWAY_SOCKET'))
    from tools.skill_stop import require_running
    require_running()
    trace_open = trace is not None and remote and action == 'open'
    trace_args = {'trace_open': True} if trace_open else {}
    if trace_open:
        trace.update(request_id=data['id'], side=side)
    if remote:
        from tools.sim_gateway_client import gateway_call
        published = gateway_call('publish', channel='gripper', payload=data, **trace_args)
        if trace_open:
            trace.update(published)
    else:
        _write_request('rby1_gripper_request.json', data)
    deadline=time.monotonic()+5
    while time.monotonic()<deadline:
        require_running()
        latest=state();ack=latest['last_request']
        if remote:
            replies = gateway_call('acks', channel='gripper', id=data['id'], **trace_args)
            if trace_open:
                trace.update(replies['trace'])
                replies = replies['replies']
            if replies and not replies[0]['ok']:
                raise RuntimeError(replies[0].get('error', 'Gateway gripper request rejected'))
            if not replies:
                time.sleep(.05)
                continue
        if ack and ack['id']==data['id']:
            if not ack['ok']:raise RuntimeError(ack['error'])
            if not wait or all(not h['moving'] for h in latest['hands'] if side in (h['side'],'both')):
                if trace_open:
                    trace.update(controller_return_wall_time_unix=time.time(),
                                 controller_return_monotonic_s=time.monotonic())
                return latest
        time.sleep(.05)
    raise RuntimeError('Gripper request acknowledgement timed out')



def tune_finger(finger,stiffness_nm_rad,damping_nm_s_rad,max_effort_nm,side='right'):
    """Bounded simulator-only drive tuning, acknowledged by the physics thread."""
    data=dict(id=str(uuid.uuid4()),side=side,finger=int(finger),stiffness_nm_rad=float(stiffness_nm_rad),damping_nm_s_rad=float(damping_nm_s_rad),max_effort_nm=float(max_effort_nm))
    if finger not in (1,2,3) or side not in ('left','right'):raise ValueError('Invalid hand/finger')
    if not (1<=stiffness_nm_rad<=200 and .05<=damping_nm_s_rad<=5 and .05<=max_effort_nm<=5):raise ValueError('Drive settings outside simulator test bounds')
    _write_request('rby1_gripper_drive_request.json', data)
    deadline=time.monotonic()+5
    while time.monotonic()<deadline:
        latest=state();ack=latest.get('debug',{}).get('drive_request_ack')
        if ack and ack.get('id')==data['id']:
            if not ack['ok']:raise RuntimeError(ack['error'])
            return latest
        time.sleep(.05)
    raise RuntimeError('Drive request acknowledgement timed out')


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action',choices=['open','close','grasp_force','status'])
    parser.add_argument('--side',choices=['left','right','both'],default='right')
    parser.add_argument('--force-n',type=float,default=5.,help='Simulator force command only (0..10 N)')
    args=parser.parse_args()
    print(json.dumps(state() if args.action=='status' else command(args.action,args.side,force_n=args.force_n),indent=2))


if __name__=='__main__':main()
