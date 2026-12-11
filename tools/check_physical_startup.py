"""Read-only gate before any physical-gripper motion trial."""
import json,time,subprocess
from pathlib import Path
import numpy as np
import rby1_sdk as r
from tools.scene import snapshot
from tools.gripper import state

def main():
 end=time.monotonic()+100
 while time.monotonic()<end:
  try:
   b=r.create_robot('127.0.0.1:50051','a')
   if b.connect():
    s=snapshot();m=b.get_control_manager_state()
    if m.state==r.ControlManagerState.State.MajorFault:raise ValueError('Physical startup fault')
    if s['simulation_time_s']>8 and m.state==r.ControlManagerState.State.Enabled and m.control_state==r.ControlManagerState.ControlState.Idle:
     g=state();err=max(h['position_error_deg'] for h in g['hands']);base=np.array(s['world_transforms']['base'])
     if err>3 or abs(base[2,3])>.02 or base[2,2]<.99:raise ValueError('Physical pose unstable: '+str((err,base.tolist())))
     out=dict(mode=g['mode'],max_open_joint_error_deg=err,manager=str(m.state),control=str(m.control_state),base_world=base.tolist());Path('verification/physical_can_20261023/stable_startup.json').write_text(json.dumps(out,indent=2));print(out,flush=True);return
  except ValueError:
   subprocess.run(['docker','stop','rby1-research-isaac61']);raise
  except Exception:pass
  time.sleep(1)
 raise RuntimeError('Stable startup wait timeout')
if __name__=='__main__':main()
