"""Explicit, bounded parameters for physical two-table ablation trials."""
import json
from tools.context import CONFIG_DIR
DEFAULTS=dict(carry_multiplier=.8,dock_speed_m_s=.12,departure_blend=False,actual_route_heading=False,place_rim_clearance_m=.13,torso_drop_m=.025,study_scope='two_commands',smooth_phase_clock=False,preplan_docking=False,force_computation_hz=500,unified_motion_speed=False,navigation_backend='custom',curved_departure=False,reject_extra_winding=False)
def load(path=None):
 d=dict(DEFAULTS)
 if path is None:
  configured=CONFIG_DIR/'remote_motion_profile.json'
  path=configured if configured.exists() else None
 if path is not None:d.update(json.loads(path.read_text()))
 for key,lo,hi in [('carry_multiplier',.6,2.),('dock_speed_m_s',.10,.24),('place_rim_clearance_m',.11,.18),('torso_drop_m',0.,.04)]:
  d[key]=float(d[key])
  if not lo<=d[key]<=hi:raise ValueError('Remote motion parameter outside study bounds: '+key)
 if d['force_computation_hz'] not in (200,500):raise ValueError('Force computation Hz must be 200 or 500')
 if d['study_scope'] not in ('two_commands','first_command'):raise ValueError('Unknown remote study scope')
 if d['navigation_backend'] not in ('custom','nav2'):raise ValueError('Unknown navigation backend')
 for key in ['departure_blend','actual_route_heading','smooth_phase_clock','preplan_docking','unified_motion_speed','curved_departure','reject_extra_winding']:
  if not isinstance(d[key],bool):raise ValueError('Expected boolean '+key)
 if d['curved_departure'] and (d['navigation_backend']!='nav2' or not d.get('forward_only_transit',True)):
  raise ValueError('Curved departure requires forward-only Nav2 transit')
 return d
