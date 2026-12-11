"""Scene IO shared by operational tools and live verification scenarios."""
import json
import subprocess
import numpy as np
from .context import SIMULATOR_CONTAINER
from rby1_mobile_manipulation.adapters.isaac import IsaacScene


def snapshot():
    return IsaacScene(SIMULATOR_CONTAINER, max_age_s=3.).snapshot()


scene = snapshot


def place(point):
    point = np.asarray(point, dtype=float)
    if point.shape != (3,) or not np.all(np.isfinite(point)):
        raise ValueError('Scene goal must be three finite values')
    subprocess.run(
        ['docker', 'exec', '-i', SIMULATOR_CONTAINER, '/isaac-sim/python.sh', '-c',
         "import sys,os;p='/tmp/rby1_visual_goal_request.json';open(p+'.tmp','w').write(sys.stdin.read());os.replace(p+'.tmp',p)"],
        input=json.dumps({'position_m': point.tolist()}), text=True, check=True, timeout=5.)
