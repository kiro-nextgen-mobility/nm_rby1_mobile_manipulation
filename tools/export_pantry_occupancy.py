"""Export native Isaac occupancy cell world positions to a ROS map, with no pixel-axis guess."""
import argparse,json
from pathlib import Path
import numpy as np
from PIL import Image,ImageDraw

def export(source,dest):
    info=json.loads((source/'result.json').read_text())
    if not info['ok']:raise RuntimeError(info)
    cells=np.load(source/'native_cells.npz');res=info['resolution_m'];lo=np.array(info['requested_world_bounds_m'][0][:2]);hi=np.array(info['requested_world_bounds_m'][1][:2]);size=np.rint((hi-lo)/res).astype(int)
    grid=np.full((size[1],size[0]),205,dtype=np.uint8)
    # Positions returned by the native API are explicitly documented as world coordinates.
    for key,value in [('free_world',254),('occupied_world',0)]:
        points=cells[key];ij=np.floor((points[:,:2]-lo)/res+1e-6).astype(int);valid=(ij>=0).all(1)&(ij<size).all(1);ij=ij[valid];grid[ij[:,1],ij[:,0]]=value
    image=np.flipud(grid);dest.mkdir(parents=True,exist_ok=True);Image.fromarray(image).save(dest/'pantry_map.png')
    (dest/'pantry_map.yaml').write_text(f'image: pantry_map.png\nmode: trinary\nresolution: {res}\norigin: [{lo[0]}, {lo[1]}, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')
    checks={}
    for name,xy,expected in [('user_table2_pink',[1.3,1.6],0),('user_table1_yellow',[5.3,1.65],0),('kitchen_wall',[4,-4],0),('tv_wall',[4,4],0),('lounge_wall',[-1,0],0),('closed_entry_door_0',[8.93,-1.1],0),('closed_entry_door_1',[8.93,2.1],0),('aisle',[4,0],254),('robot_start_excluded',[4.84675,-1.79312],254)]:
        ij=np.floor((np.array(xy)-lo)/res).astype(int);value=int(grid[ij[1],ij[0]]);checks[name]={'xy_world_m':xy,'value':value,'expected':expected,'passed':value==expected}
    # Map image has +X right and +Y up, same axes as Isaac World and map.
    preview=Image.fromarray(image).convert('RGB').resize((int(size[0]*5),int(size[1]*5)),Image.Resampling.NEAREST);draw=ImageDraw.Draw(preview)
    for label,xy,color in [('Table 1: red can / yellow box',[5.3,1.65],(200,50,0)),('Table 2: blue can / pink box',[1.3,1.6],(190,0,160)),('Camera 1',[5.3,1.65],(0,90,210)),('Camera 2',[1.3,1.6],(0,90,210))]:
        u=(xy[0]-lo[0])/res*5;v=(size[1]-1-(xy[1]-lo[1])/res)*5
        if label.startswith('Camera'):draw.ellipse((u-5,v-5,u+5,v+5),fill=color)
        else:draw.text((u-90,v+16),label,fill=color)
    draw.text((15,15),'Isaac native occupancy | 0.05 m/cell | +X right, +Y up',fill=(0,80,160));preview.save(dest/'preview.png')
    report={'engine':info['engine'],'resolution_m':res,'size_px':size.tolist(),'origin_world_m':lo.tolist(),'map_from_world':[0,0,0],'coordinate_basis':'Native occupied/free WORLD positions; image vertical flip for ROS image convention','unknown_cells':int((grid==205).sum()),'free_cells':int((grid==254).sum()),'occupied_cells':int((grid==0).sum()),'checks':checks,'all_checks_passed':all(x['passed'] for x in checks.values()),'scope':'Map generation and geometric checks only. No Nav2 or localization run.'}
    (dest/'validation.json').write_text(json.dumps(report,indent=2));print(json.dumps(report,indent=2))
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('source',type=Path);p.add_argument('dest',type=Path);a=p.parse_args();export(a.source,a.dest)
