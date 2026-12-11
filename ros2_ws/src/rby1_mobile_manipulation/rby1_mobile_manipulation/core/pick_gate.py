"""Measured-state settling gate before closing a simulated gripper."""
import math


class StationaryPickGate:
    def __init__(self,hold_s=1.0):
        self.hold_s=hold_s
        self.since=None

    def update(self,status,now):
        limits={'position_error_m':.005,'orientation_error_deg':1.,
                'raw_axle_v_m_s':.005,'raw_yaw_rate_rad_s':.01,
                'vx_command_m_s':.002,'wz_command_rad_s':.005}
        fresh=math.isfinite(status.get('wall_time_unix',float('nan'))) and 0<=now-status['wall_time_unix']<.5
        good=fresh and status.get('phase')=='REACHED_WAITING' and not status.get('base_active',True) and status.get('references_settled',False) and not status.get('torso_recovering',True)
        good=good and all(math.isfinite(status.get(k,float('nan'))) and abs(status[k])<v for k,v in limits.items())
        if not good:
            self.since=None
            return False
        if self.since is None:self.since=now
        return now-self.since>=self.hold_s
