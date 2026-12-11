"""Bounded, explicit speed factors for the existing integrated task."""
import json
from pathlib import Path
from tools.context import CONFIG_DIR
FACTORS=('base','reach','transport')

def load_profile(path=None):
 required=path is not None
 path=Path(path) if required else CONFIG_DIR/'task_speed_profile.json'
 data=json.loads(path.read_text()) if path.exists() else {}
 if required and not path.exists():raise FileNotFoundError(path)
 out={k:float(data.get(k,1.)) for k in FACTORS}
 if any(not 1.<=v<=2. for v in out.values()):raise ValueError('Speed factors must be in [1, 2]')
 out['return']=float(data.get('return',out['transport']));out['grip_confirm_s']=float(data.get('grip_confirm_s',.25))
 if not 1<=out['return']<=2 or not .25<=out['grip_confirm_s']<=.6:raise ValueError('Return speed or grasp confirmation outside study bounds')
 if 'execution_rate' in data:
  out['execution_rate']=float(data['execution_rate'])
  if not 1.<=out['execution_rate']<=1.35:raise ValueError('Execution-rate trial must be in [1, 1.35]')
 if 'motion_reserve' in data:
  out['motion_reserve']=float(data['motion_reserve'])
  if not 1.<=out['motion_reserve']<=1.5:raise ValueError('Motion reserve must be in [1, 1.5]')
 for key,default,bounds in [('post_motion_settle_s',.12,(.04,.4)),('descent_settle_s',0.,(0.,.12)),('contact_stable_s',.12,(.12,.35)),('handoff_capture_distance_m',.25,(.02,.3))]:
  out[key]=float(data.get(key,default))
  if not bounds[0]<=out[key]<=bounds[1]:raise ValueError('Invalid common timing policy: '+key)
 out['rgbd_render_mode']=str(data.get('rgbd_render_mode','pause'))
 if out['rgbd_render_mode'] not in ('pause','release'):raise ValueError('Unknown RGB-D resource policy')
 out['label']=str(data.get('label','verified_baseline'));return out

def apply_manipulation_policy(m):
 """One timing/SDK policy for short, remote, cart and sink execution."""
 profile=m.speed_profile
 apply_reach_config(m.sdk.config,profile)
 m.speed_scale=2.
 m.settle_time_s=profile.get('post_motion_settle_s',.12)
 m.minimum_grasp_confirmation_s=profile.get('grip_confirm_s',.3)
 m.fast_ready_return_search=True
 short_config=CONFIG_DIR/'short_can_motion.json'
 if short_config.exists():m.ready_return_schedule_candidates=json.loads(short_config.read_text()).get('ready_return_schedule_candidates',[])

def phase_settle_time(m,phase):
 # Closing holds the final descent target while contact becomes stable.
 # A separate stationary wait before issuing closure adds no evidence.
 profile=getattr(m,'speed_profile',{})
 if phase=='DESCEND' or phase.startswith('DESCEND_'):
  return profile.get('descent_settle_s',getattr(m,'settle_time_s',.12))
 return getattr(m,'settle_time_s',.12)

def apply_reach_config(cfg,profile):
 rate=profile.get('execution_rate',1.);b,r=profile['base'],profile['reach']*rate
 cfg.update(max_base_speed_m_s=.25*b*rate,base_command_acceleration_m_s2=.35*b*rate**2,base_command_yaw_acceleration_rad_s2=.7*b*rate**2,max_joint_speed_rad_s=1.*r,max_joint_acceleration_rad_s2=min(6.,2.*r*r),max_ee_linear_speed_m_s=.22*r,ee_reference_speed_m_s=.22*r,ee_reference_acceleration_m_s2=.4*r*r,orientation_reference_speed_rad_s=.5*r,orientation_reference_acceleration_rad_s2=.8*r*r,phase_execution_rate=rate)
 return cfg
