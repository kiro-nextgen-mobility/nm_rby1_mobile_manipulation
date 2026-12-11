"""Offline convex-link/box SAT audit of release-to-approved-ready interpolation."""
import argparse,json,xml.etree.ElementTree as ET
from functools import lru_cache
from pathlib import Path
import numpy as np
from scipy.spatial import ConvexHull
from tools.context import CONFIG_DIR
from tools.build_gripper_model import ASSET_DIR,stl_points,origin
from tools.gripper_contact_geometry import ContactGeometry
from tools.physical_pick_place import Manipulator
from tools.scene import snapshot

@lru_cache(maxsize=1)
def open_link_hulls():
 geom=ContactGeometry();frames=geom.frames(geom.ready);links=[]
 for link in ET.parse(ASSET_DIR/'source/urdf/dg3f_b.urdf').getroot().findall('link'):
  parts=[]
  for visual in link.findall('visual'):
   mesh=visual.find('geometry/mesh')
   if mesh is None:continue
   p=stl_points(ASSET_DIR/'source'/mesh.get('filename').split('package://dg3f_b_description/')[1]);p*=np.array(list(map(float,mesh.get('scale','1 1 1').split())));H=np.linalg.inv(geom.tcp)@frames[link.get('name')]@origin(visual.find('origin'));parts.append(p@H[:3,:3].T+H[:3,3])
  if not parts:continue
  p=np.unique(np.concatenate(parts),axis=0);h=ConvexHull(p);edges=set()
  for face in h.simplices:
   for i,j in ((0,1),(1,2),(2,0)):edges.add(tuple(sorted((int(face[i]),int(face[j])))))
  vectors=np.array([p[j]-p[i] for i,j in edges]);vectors/=np.linalg.norm(vectors,axis=1)[:,None];vectors=np.unique(np.round(vectors,7),axis=0)
  links.append((link.get('name'),p[h.vertices],h.equations[:,:3],vectors))
 return links

def hull_box_separation(vertices,normals,edges,lo,hi):
 gap=float(np.max(np.maximum(vertices.min(0)-hi,lo-vertices.max(0))))
 if gap>.003:return gap
 axes=np.concatenate((np.eye(3),normals,np.cross(edges[:,None,:],np.eye(3)[None,:,:]).reshape(-1,3)));length=np.linalg.norm(axes,axis=1);axes=axes[length>1e-7]/length[length>1e-7,None];axes=np.unique(np.round(axes,7),axis=0);center=(lo+hi)/2;half=(hi-lo)/2;projection=vertices@axes.T;middle=center@axes.T;radius=half@abs(axes).T
 # Positive = separating-axis gap lower bound; negative means overlap.
 # Its magnitude is not an exact Euclidean penetration depth.
 return float(np.max(np.maximum(projection.min(0)-middle-radius,middle-radius-projection.max(0))))

def walls(box):
 corners=np.array(box['outer_rim_corners_xy_world_m']);lo=corners.min(0);hi=corners.max(0);bottom=.752;top=box['opening_height_world_m'];w=.012
 return [('bottom',np.r_[lo,bottom],np.r_[hi,bottom+.016]),('left',np.r_[lo,bottom],np.r_[lo[0]+w,hi[1],top]),('right',np.r_[hi[0]-w,lo[1],bottom],np.r_[hi,top]),('front',np.r_[lo,bottom],np.r_[hi[0],lo[1]+w,top]),('back',np.r_[lo[0],hi[1]-w,bottom],np.r_[hi,top])]

def audit(m,start,end,box,samples=201):
 links=open_link_hulls();boxes=walls(box);rows=[]
 for alpha in np.linspace(0,1,samples):
  q=start+(end-start)*alpha;m.ds.set_q(q);m.d.compute_forward_kinematics(m.ds);tcp=m.B@np.array(m.d.compute_transformation(m.ds,0,1))@m.tool;torso=np.array(m.d.compute_transformation(m.ds,0,2));minimum=(float('inf'),None,None);table=float('inf')
  for name,p,n,e in links:
   P=p@tcp[:3,:3].T+tcp[:3,3];N=n@tcp[:3,:3].T;E=e@tcp[:3,:3].T;table=min(table,float(P[:,2].min()-.75))
   for wall,lo,hi in boxes:
    gap=hull_box_separation(P,N,E,lo,hi)
    if gap<minimum[0]:minimum=(gap,name,wall)
  rows.append(dict(fraction=float(alpha),minimum_wall_sat_gap_m=minimum[0],link=minimum[1],wall=minimum[2],table_clearance_m=table,tcp_world_m=tcp[:3,3].tolist(),torso_xy_m=torso[:2,3].tolist()))
  if minimum[0]<-1e-5:break
 return dict(passed=all(r['minimum_wall_sat_gap_m']>.003 and r['table_clearance_m']>.003 for r in rows),minimum=min(rows,key=lambda r:r['minimum_wall_sat_gap_m']),sample_count=len(rows),requested_samples=samples,link_count=len(links),rows=rows,scope='Open-hand per-link convex hull against five physical box-wall dimensions and table plane; discrete path samples. SAT gap is a projection-based lower bound, not Euclidean clearance. Full arm/held-object collision not certified.')

def main():
 p=argparse.ArgumentParser();p.add_argument('--plan',type=Path,required=True);p.add_argument('--output',type=Path,required=True);args=p.parse_args();args.output.mkdir(parents=True,exist_ok=True);plan=json.load(open(args.plan));m=Manipulator(args.output,start_stream=False);m.B=np.array(snapshot()['world_transforms']['base']);start=np.array(plan['joint_paths']['LOWER'][-1]);end=start.copy();ready=json.load(open(CONFIG_DIR/'default_pose.json'));end[m.ti]=np.deg2rad(ready['torso_deg']);end[m.ai]=np.deg2rad(ready['right_arm_deg']);result=audit(m,start,end,plan['box']);result.update(start_q=start.tolist(),ready_q=end.tolist(),base_world=m.B.tolist());(args.output/'direct_audit.json').write_text(json.dumps(result,indent=2));print(json.dumps({k:v for k,v in result.items() if k!='rows'},indent=2));m.close()
if __name__=='__main__':main()
