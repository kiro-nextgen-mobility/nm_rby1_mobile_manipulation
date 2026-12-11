"""Opt-in fixed-base/fixed-torso linear tracking profile; baseline stays unchanged."""
import numpy as np
from rby1_mobile_manipulation.core.pose_controller import PoseController

class FastPregraspController(PoseController):
    linear_scale=2.5
    def __init__(self,*args,**kwargs):
        super().__init__(*args,**kwargs)
        if not self.args.fixed_base or self.args.torso_z or self.args.torso_yaw:
            raise ValueError('Fast pre-grasp profile requires fixed base and torso')
    def arm_task_twist(self,twist):
        result=np.array(super().arm_task_twist(twist),copy=True)
        linear=result[3:]*self.linear_scale
        speed=float(np.linalg.norm(linear));cap=self.cfg['max_ee_linear_speed_m_s']
        result[3:]=linear*min(1.,cap/max(speed,1e-12))
        return result
    def step(self,*args,**kwargs):
        command=super().step(*args,**kwargs)
        command.status['linear_tracking_speed_scale']=self.linear_scale
        command.status['tracking_profile']='fast_fixed_arm_pregrasp'
        return command
