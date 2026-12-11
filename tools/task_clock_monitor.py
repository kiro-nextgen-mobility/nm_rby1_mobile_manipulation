"""Continuously measure source clocks using read-only SDK RPCs."""
import argparse,signal,threading
from pathlib import Path
from tools.sim_clock_calibration import source_clock_session
from tools.thor_wired_path import SDK_ADDRESS
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('output',type=Path);a=p.parse_args();stop=threading.Event()
    for sig in (signal.SIGTERM,signal.SIGINT):signal.signal(sig,lambda *_:stop.set())
    with source_clock_session(a.output,SDK_ADDRESS):stop.wait()
