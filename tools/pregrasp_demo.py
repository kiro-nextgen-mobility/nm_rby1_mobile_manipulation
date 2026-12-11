"""Enable the simulation-only object/pre-grasp markers; no robot movement."""
import argparse,json,subprocess
from tools.context import SIMULATOR_CONTAINER

def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--position',type=float,nargs=3,default=[.75,-.3,1.1]);parser.add_argument('--distance',type=float,default=.15);parser.add_argument('--status',action='store_true');args=parser.parse_args()
    if args.status:
        subprocess.run(['docker','exec',SIMULATOR_CONTAINER,'cat','/tmp/rby1_pregrasp_state.json'],check=True);return
    if not .05<=args.distance<=.4:raise ValueError('Distance must be 5–40cm')
    payload=json.dumps({'position_m':args.position,'approach_distance_m':args.distance})
    subprocess.run(['docker','exec','-i',SIMULATOR_CONTAINER,'/isaac-sim/python.sh','-c',"import sys,os; p='/tmp/rby1_pregrasp_enable.json'; open(p+'.tmp','w').write(sys.stdin.read()); os.replace(p+'.tmp',p)"],input=payload,text=True,check=True,timeout=8)
    print('Enabled /World/PreGraspDemo/Object (orange) and PreGrasp (cyan). Robot tracking is disabled.')

if __name__=='__main__':main()
