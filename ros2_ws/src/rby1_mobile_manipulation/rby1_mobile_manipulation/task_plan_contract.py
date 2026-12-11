"""Configuration identity shared by the task planner and the command owner."""
from hashlib import sha256
from pathlib import Path
import json
import math
FILES=('default_pose.json','task_speed_profile.json','short_can_motion.json',
       'live_blending_config.json','continuous_transport_profile.json','base_navigation.json')

def configuration_id(directory):
    root=Path(directory)
    hashes={name:sha256((root/name).read_bytes()).hexdigest() for name in FILES}
    return sha256(json.dumps(hashes,sort_keys=True).encode()).hexdigest()

def optional_metric(value):
    """Unknown diagnostics remain unknown; they cannot terminate a controller."""
    if isinstance(value,bool) or not isinstance(value,(int,float)):return math.nan
    return float(value) if math.isfinite(value) else math.nan
