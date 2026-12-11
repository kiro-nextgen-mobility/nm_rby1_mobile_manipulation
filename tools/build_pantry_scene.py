"""Build a separate deterministic pantry layout using local NVIDIA table geometry."""
import argparse,json
from pathlib import Path
import numpy as np
from pxr import Usd,UsdGeom,UsdPhysics,UsdShade,Gf,Sdf
from tools.context import PROJECT_ROOT
from tools import build_workcell_assets as table_asset

ROOT='/World/Pantry'
DEST=PROJECT_ROOT/'vendor/rby1-sim-isaac/assets/research_environment/pantry'

def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--layout',type=Path,default=PROJECT_ROOT/'assets/scenes/pantry/layout.json');args=parser.parse_args()
    layout=json.loads(args.layout.read_text());DEST.mkdir(exist_ok=True)
    if layout.get('layout_style')=='real_pantry_photos':
        from tools.photo_pantry_scene import build
        build(layout,DEST);return
    stage=Usd.Stage.CreateInMemory();UsdGeom.SetStageUpAxis(stage,'Z');UsdGeom.SetStageMetersPerUnit(stage,1.)
    objects=[]
    def cube(name,center,size,color,collision=False,visible=True):
        shape=UsdGeom.Cube.Define(stage,ROOT+'/'+name);shape.CreateSizeAttr(1.);api=UsdGeom.XformCommonAPI(shape);api.SetTranslate(Gf.Vec3d(*center));api.SetScale(Gf.Vec3f(*size));shape.CreateDisplayColorAttr([Gf.Vec3f(*color)])
        if not visible:shape.CreateVisibilityAttr(UsdGeom.Tokens.invisible)
        if collision:
            UsdPhysics.CollisionAPI.Apply(shape.GetPrim()).CreateCollisionEnabledAttr(True);t=np.eye(4);t[:3,3]=center;objects.append({'id':name.replace('/','_'),'prim_path':str(shape.GetPath()),'size_m':size,'world_pose':t.tolist(),'collision_enabled':True,'rigid_body_enabled':False})
    r=layout.get('reference_room',layout['room']);xmin,xmax,ymin,ymax=[r[k] for k in ('x_min','x_max','y_min','y_max')];h=r['wall_height_m'];w=r['wall_thickness_m'];door=r['entrance_width_m']
    cube('Floor',[(xmin+xmax)/2,0,-.021],[xmax-xmin,ymax-ymin,.04],(.50,.46,.37))
    walls=[('Back',[xmax,0,h/2],[w,ymax-ymin,h],False),('Right',[(xmin+xmax)/2,ymax,h/2],[xmax-xmin,w,h],False),('Left',[(xmin+xmax)/2,ymin,h/2],[xmax-xmin,w,h],True)]
    doorway=r.get('entrance_center_y_m',0.)
    for label,lo,hi in [('EntryLeft',ymin,doorway-door/2),('EntryRight',doorway+door/2,ymax)]:
        if hi>lo:walls.append((label,[xmin,(lo+hi)/2,h/2],[w,hi-lo,h],True))
    for name,center,size,cut in walls:
        cube('Collisions/Wall'+name,center,size,(.7,.65,.54),True,False)
        vsize=list(size);vcenter=list(center)
        if cut and (not layout.get('details') or name.startswith('Entry')):vsize[2]=.25;vcenter[2]=.125
        cube('Walls/'+name,vcenter,vsize,(.72,.68,.58))
    cube('EntranceThreshold',[xmin,r.get('entrance_center_y_m',0.),-.0005],[.22,door,.001],(.25,.43,.42))
    table_asset.ROOT=ROOT;table_asset.ASSETS=DEST.parent
    tables=[]
    for item in layout.get('reference_tables',layout['tables']):
        name=item['id'];x,y=item['center_xy_m'];sx,sy,sz=item['size_m']
        # Reuse the verified NVIDIA geometry loader and local table material.
        details=table_asset.asset(stage,'Table',Path('Office/SM_TableC.usd'),[sx,sy,sz],[x,y],0.)
        src=stage.GetPrimAtPath(ROOT+'/Table');layer=stage.GetRootLayer();Sdf.CopySpec(layer,str(src.GetPath()),layer,ROOT+'/'+name);stage.RemovePrim(src.GetPath());details['prim_path']=ROOT+'/'+name;tables.append(details)
        cube('Collisions/'+name+'_top',[x,y,sz-.03],[sx,sy,.06],(.5,.3,.15),True,False)
        for i,(dx,dy) in enumerate([(-1,-1),(-1,1),(1,-1),(1,1)]):cube('Collisions/'+name+'_leg'+str(i),[x+dx*(sx/2-.06),y+dy*(sy/2-.06),(sz-.06)/2],[.06,.06,sz-.06],(.3,.2,.1),True,False)
    if layout.get('details'):
        from tools.pantry_reference_details import add_details
        detail_layout=dict(layout,room=r,tables=layout.get('reference_tables',layout['tables']))
        add_details(stage,cube,DEST.parent,detail_layout)
    if layout.get('spatial_expansion'):
        from tools.pantry_scene_expansion import expand_scene
        expand_scene(stage,layout['spatial_expansion'])
        for o in objects:
            t=np.array(UsdGeom.Xformable(stage.GetPrimAtPath(o['prim_path'])).ComputeLocalToWorldTransform(0)).T
            scale=np.linalg.norm(t[:3,:3],axis=0);t[:3,:3]/=scale
            o.update(world_pose=t.tolist(),size_m=scale.tolist())
    fixtures=[]
    if layout.get('interactive_fridge'):
        from tools.pantry_interactive_assets import mount_fridge
        fixtures.append(mount_fridge(stage,DEST.parent,layout['interactive_fridge'],cube,objects))
    for table in tables:
        bounds=UsdGeom.BBoxCache(0,['default','render']).ComputeWorldBound(stage.GetPrimAtPath(table['prim_path'])).ComputeAlignedRange()
        table.update(min_m=list(bounds.GetMin()),max_m=list(bounds.GetMax()))
    # No collision floor is added: existing simulator ground provides the same Z=0 contact plane.
    text=stage.Flatten().ExportToString().replace(str(DEST.parent),'/opt/rby1-sim-isaac/assets/research_environment');out=Usd.Stage.CreateInMemory();out.GetRootLayer().ImportFromString(text);out.GetRootLayer().Export(str(DEST/'scene.usd'))
    manifest={'profile':'pantry','layout':layout,'obstacles':objects,'tables':tables,'interactive_fixtures':fixtures,'robot_commands_enabled':False,'scope':'Scene layout only; navigation and reachability unverified'};(DEST/'manifest.json').write_text(json.dumps(manifest,indent=2));print('Built pantry:',len(tables),'tables,',len(objects),'collision objects')
if __name__=='__main__':main()
