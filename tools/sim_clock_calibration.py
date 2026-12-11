"""Session-local bounds on the simulator host clock from SDK time-only RPCs."""

from contextlib import contextmanager
from datetime import timezone
import os
from pathlib import Path
import threading
import time
from unittest.mock import patch
import zoneinfo

from rby1_mobile_manipulation.runtime import atomic_json


def measure_source_clock(robot, count=16):
    start_wall, start_mono = time.time(), time.monotonic()
    zone = zoneinfo.ZoneInfo
    samples = []
    # The simulator returns an empty timezone name alongside a UTC timestamp.
    with patch.object(zoneinfo, 'ZoneInfo', lambda name: zone(name) if name else timezone.utc):
        for _ in range(count):
            before = time.time()
            remote, _ = robot.get_system_time()
            after = time.time()
            remote = remote.replace(tzinfo=remote.tzinfo or timezone.utc).timestamp()
            samples.append((remote-after, remote-before, after-before))
    wall, mono = time.time(), time.monotonic()
    if abs((wall-start_wall)-(mono-start_mono)) > .005:
        raise RuntimeError('Thor clock changed during source clock measurement')
    lower = max(sample[0] for sample in samples)
    upper = min(sample[1] for sample in samples)
    if lower > upper:
        raise RuntimeError('Source clock changed during round-trip measurement')
    return dict(lower_s=lower, upper_s=upper, measured_wall_time_unix=wall,
                measured_monotonic_s=mono, samples=count, min_rtt_s=min(s[2] for s in samples))


@contextmanager
def source_clock_session(path, address):
    """Refresh the calibration periodically and invalidate it during a clock jump."""
    import rby1_sdk as rby

    robot = rby.create_robot(address, 'a')
    if not robot.connect():
        raise RuntimeError('Cannot connect to measure simulator source clock')
    path = Path(path)
    previous = measure_source_clock(robot)
    atomic_json(path, previous)
    original = os.environ.get('RBY1_SOURCE_CLOCK_CALIBRATION')
    os.environ['RBY1_SOURCE_CLOCK_CALIBRATION'] = str(path)
    stop = threading.Event()

    def refresh():
        nonlocal previous
        while not stop.wait(3.):
            try:
                sample = measure_source_clock(robot)
                dt = sample['measured_monotonic_s'] - previous['measured_monotonic_s']
                slack = .005 + .001 * dt
                wall_step = abs(sample['measured_wall_time_unix'] - previous['measured_wall_time_unix'] - dt)
                if (wall_step > slack or sample['lower_s'] > previous['upper_s'] + slack
                        or sample['upper_s'] < previous['lower_s'] - slack):
                    path.unlink(missing_ok=True)
                    previous = sample
                    continue
                atomic_json(path, sample)
                previous = sample
            except (OSError, RuntimeError, ValueError):
                path.unlink(missing_ok=True)

    worker = threading.Thread(target=refresh, daemon=True, name='simulator-clock-calibration')
    worker.start()
    try:
        yield previous
    finally:
        stop.set()
        worker.join(timeout=2.)
        if original is None:
            os.environ.pop('RBY1_SOURCE_CLOCK_CALIBRATION', None)
        else:
            os.environ['RBY1_SOURCE_CLOCK_CALIBRATION'] = original
