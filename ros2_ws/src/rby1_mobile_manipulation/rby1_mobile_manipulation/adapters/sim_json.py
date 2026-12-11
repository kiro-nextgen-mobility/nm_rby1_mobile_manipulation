"""Fresh native simulator JSON via shared RAM, with legacy Docker fallback."""
import json,math,os,subprocess,time
from pathlib import Path

def source_clock_bounds(calibration, wall, mono):
    elapsed = mono - calibration['measured_monotonic_s']
    wall_elapsed = wall - calibration['measured_wall_time_unix']
    if not 0 <= elapsed <= 8.:
        raise ValueError('Source clock measurement expired; remeasure')
    drift = .001 * elapsed
    if abs(wall_elapsed - elapsed) > .005 + drift:
        raise ValueError('Thor wall clock changed; remeasure')
    lower, upper = calibration['lower_s'], calibration['upper_s']
    if not math.isfinite(lower) or not math.isfinite(upper) or lower > upper:
        raise ValueError('Invalid source clock measurement; remeasure')
    return lower - drift, upper + drift


def check_remote_state_age(topic, receipt, age_limit, *, calibration=None):
    calibration_error = None
    if calibration is None:
        try:
            path = os.environ.get('RBY1_SOURCE_CLOCK_CALIBRATION')
            if not path:
                raise ValueError('Source clock has not been measured; remeasure')
            calibration = json.loads(Path(path).read_text())
        except (OSError, ValueError) as exc:
            calibration_error = exc
    lookup_wall, lookup_mono = time.time(), time.monotonic()
    source = receipt.get('source_wall_time_unix')
    received = receipt.get('received_monotonic_s')
    raw_age = None if source is None else lookup_wall - source
    receive_age = None if received is None else lookup_mono - received
    diagnostic = dict(receipt, topic=topic, reader_pid=os.getpid(),
                      lookup_wall_time_unix=lookup_wall, lookup_monotonic_s=lookup_mono,
                      stale_limit_s=age_limit, raw_source_age_s=raw_age,
                      elapsed_since_receive_s=receive_age)
    failure = None
    if receive_age is None or not 0 <= receive_age <= age_limit:
        failure = 'Remote simulator telemetry stale (receive clock)'
    else:
        try:
            if calibration_error is not None:
                raise calibration_error
            lower, upper = source_clock_bounds(calibration, lookup_wall, lookup_mono)
            if raw_age is None or not math.isfinite(raw_age):
                raise ValueError('Invalid source timestamp; remeasure')
            age_lower, age_upper = raw_age + lower, raw_age + upper
            diagnostic.update(source_clock_offset_lower_s=lower, source_clock_offset_upper_s=upper,
                              source_age_lower_s=age_lower, source_age_upper_s=age_upper)
            if age_upper < 0:
                raise ValueError('Source timestamp is ahead of the measured clock bounds; remeasure')
            if age_upper > age_limit:
                failure = 'Remote simulator telemetry stale (source clock)'
        except (OSError, KeyError, TypeError, ValueError) as exc:
            failure = 'Remote simulator clock mismatch'
            diagnostic['clock_error'] = str(exc)
    if failure:
        diagnostic.update(failure_wall_time_unix=time.time(),
                          source_wall_time_unix=source,
                          received_wall_time_unix=receipt.get('received_wall_time_unix'),
                          simulation_time_s=receipt.get('simulation_time_s'))
        raise RuntimeError(failure + ': ' + json.dumps(diagnostic, sort_keys=True))
    return diagnostic


def read_remote_state(topic, age_limit):
    from tools.sim_gateway_client import gateway_call

    sample = gateway_call('state_sample', name=topic)
    return sample['data'], check_remote_state_age(topic, sample['receipt'], age_limit)


def read_remote_state_at_sim(topic, simulation_time_s, *, max_delta_s=.04, timeout_s=.10):
    """Find a fresh measured QA sample for the scene used by the slip guard."""
    from tools.sim_gateway_client import gateway_call
    deadline = time.monotonic()+timeout_s
    while True:
        sample = gateway_call('state_sample_at_sim', name=topic,
            simulation_time_s=simulation_time_s, max_delta_s=max_delta_s)
        if sample is not None:
            data = sample['data']
            timing = check_remote_state_age(topic, sample['receipt'], .5)
            return dict(data, source_wall_time_unix=data['wall_time_unix'],
                        wall_time_unix=data['wall_time_unix']-timing['source_clock_offset_upper_s'],
                        coherence=dict(requested_simulation_time_s=simulation_time_s,
                                       sim_time_delta_s=sample['sim_time_delta_s'],
                                       source_receive_count=sample['receipt']['receive_count']))
        if time.monotonic() >= deadline:
            raise RuntimeError('No fresh QA sample within 40ms of the actual TCP scene')
        time.sleep(.005)


def read_sim_json(name,container,max_age_s=3.):
 if Path(name).name!=name:raise ValueError('Simulator state basename required')
 if os.environ.get('RBY1_GATEWAY_SOCKET'):
  topics={'rby1_frame_snapshot.json':'scene_state','rby1_gripper_state.json':'gripper_state',
          'rby1_pantry_state.json':'pantry_state', 'rby1_sink_station_state.json':'sink_station_state'}
  if name not in topics:raise ValueError('Unsupported gateway state: '+name)
  age_limit=min(max_age_s,.5) if topics[name]=='scene_state' else max_age_s
  data, timing = read_remote_state(topics[name], age_limit)
  # Keep the original publish time for trace correlation. Existing downstream
  # freshness checks use the earliest possible source time on Thor's clock.
  return dict(data, source_wall_time_unix=data['wall_time_unix'],
              wall_time_unix=data['wall_time_unix'] - timing['source_clock_offset_upper_s'])
 try:
  data=json.loads((Path('/dev/shm')/name).read_text())
  if not 0<=time.time()-data['wall_time_unix']<=max_age_s:raise ValueError('Shared simulator state stale')
 except (OSError,ValueError,KeyError):
  result=subprocess.run(['docker','exec',container,'cat','/tmp/'+name],check=True,capture_output=True,text=True,timeout=2.)
  data=json.loads(result.stdout)
 if not 0<=time.time()-data['wall_time_unix']<=max_age_s:raise RuntimeError('Simulator telemetry stale')
 return data
