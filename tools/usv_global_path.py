"""Bridge the unchanged USV C++ global core to a metric pantry occupancy map.

Geographic metadata exists only to satisfy the historical loader. Geographic
outputs are never consumed: all path conversions use the ROS map origin.
"""
import argparse,json,subprocess,os
from pathlib import Path
import numpy as np
import yaml
from PIL import Image,ImageDraw
from scipy.ndimage import distance_transform_edt
from tools.context import PROJECT_ROOT,RUNTIME_DIR,CONFIG_DIR
MAP=PROJECT_ROOT/'assets/maps/pantry_20261023'
OUT=RUNTIME_DIR/'usv_global'
MAP_CONFIG=yaml.safe_load((MAP/'pantry_map.yaml').read_text())
RES=float(MAP_CONFIG['resolution']);ORIGIN=np.array(MAP_CONFIG['origin'][:2])
if MAP_CONFIG['origin'][2]!=0:raise ValueError('Rotated map origins require an explicit transform')

def grid(xy,height):
    col,row=np.floor((np.asarray(xy)-ORIGIN)/RES).astype(int)
    return [int(col),int(height-1-row)]

def world(cell,height):return (ORIGIN+RES*(np.array([cell[0],height-1-cell[1]])+.5)).tolist()

def plan(start,goal,clearance=None,inflation_radius=None,cost_weight=None,output_dir=None):
    cfg=json.loads((CONFIG_DIR/"base_navigation.json").read_text())
    clearance=float(cfg["minimum_clearance_m"] if clearance is None else clearance)
    inflation_radius=float(max(clearance,cfg["inflation_radius_m"]) if inflation_radius is None else inflation_radius)
    cost_weight=int(cfg["inflation_cost_weight"] if cost_weight is None else cost_weight)
    if not 0<=clearance<=inflation_radius or cost_weight<0:raise ValueError("Invalid hard/soft inflation settings")
    output=OUT if output_dir is None else Path(output_dir).resolve()
    output.mkdir(exist_ok=True,parents=True)
    a=np.array(Image.open(MAP/'pantry_map.png').convert('L'));h,w=a.shape
    # Preserve all non-free cells, including unknown, as blocked.
    Image.fromarray(a).save(output/'map.pgm')
    meta=json.loads((Path(os.environ.get('RBY1_USV_SOURCE',str(PROJECT_ROOT/'integrations/usv_global_planner/upstream'))).expanduser()/'src/map.json').read_text())
    meta.update(region_name='Pantry local metric map',resolution_m=RES,width_cells=w,height_cells=h,width_m=w*RES,height_m=h*RES,pixel_value_legend={'0':'OCCUPIED','254':'FREE','205':'UNKNOWN'},source='Isaac pantry occupancy; WGS84 fields are unused loader compatibility only')
    (output/'metadata.json').write_text(json.dumps(meta))
    req=dict(navigation_output=str(output/'navigation.png'),image=str(output/'map.pgm'),metadata=str(output/'metadata.json'),clearance_m=clearance,inflation_radius_m=inflation_radius,inflation_cost_weight=cost_weight,start=grid(start,h),goal=grid(goal,h))
    run=subprocess.run([str(OUT/'build/rby1_global')],input=json.dumps(req),text=True,capture_output=True,timeout=10)
    result=json.loads(run.stdout);result.update(start_world=list(start),goal_world=list(goal),required_clearance_m=clearance,inflation_radius_m=inflation_radius,inflation_cost_weight=cost_weight,navigation_image=str(output/'navigation.png'),source='unchanged USV GlobalPathPlanner C++ core',resolution_m=RES)
    if result['success']:
        pts=[world(p,h) for p in result['waypoints_grid']]
        # Preserve requested continuous endpoints, independently validate every segment.
        pts[0]=list(start)
        if len(pts)==1:pts.append(list(goal))
        else:pts[-1]=list(goal)
        clearance_grid=distance_transform_edt(a==254)*RES;minimum=float('inf')
        for x,y in zip(pts[:-1],pts[1:]):
            for p in np.linspace(x,y,max(2,int(np.linalg.norm(np.array(y)-x)/.005)+1)):
                c,r=grid(p,h)
                if not(0<=r<h and 0<=c<w):raise ValueError('Path outside map')
                minimum=min(minimum,float(clearance_grid[r,c]))
        result.update(waypoints_world=pts,independent_clearance_m=minimum)
        if minimum<clearance:raise ValueError('Independent continuous segment clearance check failed')
        im=Image.fromarray(a).convert('RGB').resize((w*5,h*5));d=ImageDraw.Draw(im)
        pp=[tuple(5*(np.array(grid(p,h))+.5)) for p in pts];d.line(pp,fill='cyan',width=4)
        for p,color in [(pp[0],'green'),(pp[-1],'red')]:d.ellipse((p[0]-6,p[1]-6,p[0]+6,p[1]+6),fill=color)
        im.save(output/'path.png')
    (output/'path.json').write_text(json.dumps(result,indent=2))
    return result

def main():
    p=argparse.ArgumentParser();p.add_argument('--start',nargs=2,type=float);p.add_argument('--goal',nargs=2,type=float,required=True);a=p.parse_args()
    if a.start is None:
        from tools.scene import snapshot
        a.start=np.array(snapshot()['world_transforms']['base'])[:2,3].tolist()
    r=plan(a.start,a.goal);print(json.dumps(r,indent=2));raise SystemExit(0 if r['success'] else 1)
if __name__=='__main__':main()
