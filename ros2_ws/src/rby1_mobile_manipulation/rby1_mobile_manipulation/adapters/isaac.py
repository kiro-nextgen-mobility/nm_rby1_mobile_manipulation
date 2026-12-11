"""Isaac telemetry transport. The controller does not import Docker or ROS."""
import time
import numpy as np


class IsaacScene:
    def __init__(self, container_name='rby1-research-isaac61', max_age_s=0.5):
        self.container_name = container_name
        self.max_age_s = max_age_s

    def snapshot(self):
        from .sim_json import read_sim_json
        data=read_sim_json('rby1_frame_snapshot.json',self.container_name,self.max_age_s)
        if not 0 <= time.time() - data['wall_time_unix'] <= self.max_age_s:
            raise RuntimeError('Scene telemetry stale')
        B = np.asarray(data['world_transforms']['base'], dtype=float)
        goal = np.asarray(data['visual_goal']['world_position_m'], dtype=float)
        if B.shape != (4, 4) or goal.shape != (3,) or not np.all(np.isfinite(B)) or not np.all(np.isfinite(goal)):
            raise ValueError('Invalid Isaac telemetry')
        return data
