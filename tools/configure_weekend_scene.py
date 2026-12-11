"""Select an explicit initial mission pose for the NEXT launch, never move a live robot."""
import argparse,json,math
from tools.context import PROJECT_ROOT,CONFIG_DIR

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--mission',choices=['fruit','cart','baseline'],required=True)
    p.add_argument('--base',nargs=3,type=float,metavar=('X','Y','YAW_DEG'));a=p.parse_args()
    dest=PROJECT_ROOT/'vendor/rby1-sim-isaac/assets/research_environment/pantry/weekend_session.json'
    data=dict(enabled=a.mission!='baseline',mission=a.mission,scope='Explicit initial setup before an episode; no runtime base realignment')
    if a.mission=='fruit':
        x,y,heading=a.base or [6.75,-2.81,-90.];yaw=math.radians(heading)
        if not all(math.isfinite(v) for v in (x,y,yaw)) or not 5.5<x<8.5 or not -3.05<y<-2.3:raise ValueError('Fruit startup pose outside kitchen inspection region')
        data['fixed_work_start']=dict(position_m=[x,y,0.],orientation_wxyz=[math.cos(yaw/2),0,0,math.sin(yaw/2)])
        # Start in the preserved clear area. The explicit episode initializer
        # places the settled ready robot at fixed_work_start before the task.
        ready=json.loads((CONFIG_DIR/'default_pose.json').read_text())
        data['initial_ready_pose']={k:ready[k] for k in ('torso_deg','right_arm_deg','left_arm_deg','head_deg') if k in ready}
    if a.mission=='cart':
        ready=json.loads((CONFIG_DIR/'default_pose.json').read_text())
        data['initial_ready_pose']={k:ready[k] for k in ('torso_deg','right_arm_deg','left_arm_deg','head_deg') if k in ready}
    dest.write_text(json.dumps(data,indent=2)+'\n');print(json.dumps(data,indent=2))

if __name__=='__main__':main()
