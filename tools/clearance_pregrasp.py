"""Existing progressive blending with an elevated, box-clearing approach."""
import numpy as np
from tools.progressive_pregrasp import ProgressivePregraspController
from tools.run_frozen_blend import ease

class ClearancePregraspController(ProgressivePregraspController):
 def arm_position_target(self,world_point,base,tool_pose):
  target=super().arm_position_target(world_point,base,tool_pose)
  if self.handoff_progress<1.:
   local=np.linalg.inv(base)@np.r_[target,1.];goal=np.linalg.inv(base)@np.r_[world_point,1.];reserved=min(goal[0]-.04,self.ready_xy[0]+.15);local[0]+=max(0.,reserved-local[0])*self.progress(base);target=(base@local)[:3]
  # Lift while the base is approaching; reserve the final descent until the
  # existing stationary handoff has released it. Never sweep through the bin.
  clearance=max(1.10,float(self.terminal_target[2,3]))
  release=ease(self.handoff_progress)
  target[2]=(1-release)*clearance+release*world_point[2]
  return target
