"""Photo-based pantry authoring. Legacy pantry stages and tabletop stay independent."""
import json,math
from pathlib import Path
import numpy as np
from pxr import Usd,UsdGeom,UsdShade,UsdPhysics,Sdf,Gf,Vt,UsdLux
ROOT='/World/Pantry'

def build(layout,dest):
    assets=dest.parent;stage=Usd.Stage.CreateInMemory();UsdGeom.SetStageUpAxis(stage,'Z');UsdGeom.SetStageMetersPerUnit(stage,1.)
    UsdGeom.Xform.Define(stage,ROOT);objects=[];furniture=[];tables=[]
    def material(name,color,texture=None):
        m=UsdShade.Material.Define(stage,ROOT+'/Materials/'+name);sh=UsdShade.Shader.Define(stage,str(m.GetPath())+'/Preview');sh.CreateIdAttr('UsdPreviewSurface');sh.CreateInput('roughness',Sdf.ValueTypeNames.Float).Set(.65)
        if texture:
            uv=UsdShade.Shader.Define(stage,str(m.GetPath())+'/UV');uv.CreateIdAttr('UsdPrimvarReader_float2');uv.CreateInput('varname',Sdf.ValueTypeNames.Token).Set('st')
            t=UsdShade.Shader.Define(stage,str(m.GetPath())+'/Texture');t.CreateIdAttr('UsdUVTexture');t.CreateInput('file',Sdf.ValueTypeNames.Asset).Set(str(dest/'textures'/texture));t.CreateInput('scale',Sdf.ValueTypeNames.Float4).Set(Gf.Vec4f(*color,1.));t.CreateInput('sourceColorSpace',Sdf.ValueTypeNames.Token).Set('sRGB');t.CreateInput('wrapS',Sdf.ValueTypeNames.Token).Set('repeat');t.CreateInput('wrapT',Sdf.ValueTypeNames.Token).Set('repeat');t.CreateInput('st',Sdf.ValueTypeNames.Float2).ConnectToSource(uv.ConnectableAPI(),'result');sh.CreateInput('diffuseColor',Sdf.ValueTypeNames.Color3f).ConnectToSource(t.ConnectableAPI(),'rgb')
        else:sh.CreateInput('diffuseColor',Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color))
        m.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(),'surface');return m
    mats={'wood':material('Oak',(.40,.23,.11),'photo_parquet.png'),'stone':material('Stone',(.66,.63,.56)),'gray':material('Upholstery',(.40,.39,.35)),'oak':material('OakFrame',(.42,.26,.12)),'black':material('BlackMetal',(.035,.035,.033)),'white':material('WarmWhite',(.77,.75,.68)),'steel':material('Steel',(.46,.49,.48)),'green':material('Leaves',(.10,.23,.08))}
    mats['walnut']=material('Walnut',(.20,.085,.028),'photo_parquet.png')
    mats['hidden']=material('HiddenTop',(0,0,0));hidden_shader=UsdShade.Shader(stage.GetPrimAtPath(str(mats['hidden'].GetPath())+'/Preview'));hidden_shader.CreateInput('opacity',Sdf.ValueTypeNames.Float).Set(0.);hidden_shader.CreateInput('opacityThreshold',Sdf.ValueTypeNames.Float).Set(.5)
    def box(name,center,size,color=(.5,.5,.5),collision=False,visible=True):
        name=name.replace('-','neg').replace('.','_');path=ROOT+'/'+name;g=UsdGeom.Cube.Define(stage,path);g.CreateSizeAttr(1.);a=UsdGeom.XformCommonAPI(g);a.SetTranslate(Gf.Vec3d(*center));a.SetScale(Gf.Vec3f(*size));g.CreateDisplayColorAttr([Gf.Vec3f(*color)])
        if not visible:g.MakeInvisible()
        if collision:
            UsdPhysics.CollisionAPI.Apply(g.GetPrim()).CreateCollisionEnabledAttr(True);t=np.eye(4);t[:3,3]=center;objects.append({'id':name.replace('/','_'),'prim_path':path,'size_m':list(size),'world_pose':t.tolist(),'collision_enabled':True,'rigid_body_enabled':False})
        return g.GetPrim()
    def proxy(name,center,size):return box('Collisions/'+name,center,size,collision=True,visible=False)
    def floor(name,x0,x1,y0,y1,z,mat,tile=1.):
        mesh=UsdGeom.Mesh.Define(stage,ROOT+'/'+name);mesh.CreatePointsAttr([(x0,y0,z),(x1,y0,z),(x1,y1,z),(x0,y1,z)]);mesh.CreateFaceVertexCountsAttr([4]);mesh.CreateFaceVertexIndicesAttr([0,1,2,3]);mesh.CreateSubdivisionSchemeAttr('none');UsdGeom.PrimvarsAPI(mesh).CreatePrimvar('st',Sdf.ValueTypeNames.TexCoord2fArray,UsdGeom.Tokens.vertex).Set([(0,0),((x1-x0)/tile,0),((x1-x0)/tile,(y1-y0)/tile),(0,(y1-y0)/tile)]);UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(mats[mat]);return mesh
    def asset(name,filename,center,size,yaw=0.,mat=None,collision=True,table=False,oval=False):
        path=ROOT+'/Furnishings/'+name;parent=UsdGeom.Xform.Define(stage,path);p=stage.DefinePrim(path+'/Asset');p.GetReferences().AddReference(str(assets/filename))
        src=Usd.Stage.Open(str(assets/filename));bounds=UsdGeom.BBoxCache(0,['default','render','proxy']).ComputeWorldBound(src.GetDefaultPrim()).ComputeAlignedRange();lo=np.array(bounds.GetMin());hi=np.array(bounds.GetMax());scale=np.array(size)/(hi-lo);a=math.radians(yaw);R=np.array([[math.cos(a),-math.sin(a),0],[math.sin(a),math.cos(a),0],[0,0,1]]);M=np.eye(4);M[:3,:3]=R@np.diag(scale);M[:3,3]=np.array(center)-M[:3,:3]@((lo+hi)/2);parent.MakeMatrixXform().Set(Gf.Matrix4d(M.T.tolist()))
        for child in list(Usd.PrimRange(p)):
            if child.HasAPI(UsdPhysics.RigidBodyAPI):UsdPhysics.RigidBodyAPI(child).CreateRigidBodyEnabledAttr(False)
            if child.HasAPI(UsdPhysics.ArticulationRootAPI):child.RemoveAPI(UsdPhysics.ArticulationRootAPI)
            if '/Collisions/' in str(child.GetPath()) and child.IsA(UsdGeom.Imageable):UsdGeom.Imageable(child).MakeInvisible()
            if child.HasAPI(UsdPhysics.CollisionAPI):UsdPhysics.CollisionAPI(child).CreateCollisionEnabledAttr(False)
            if child.IsA(UsdPhysics.Joint):child.SetActive(False)
            if mat:
                for rel in child.GetRelationships():
                    if rel.GetName().startswith('material:binding'):rel.SetTargets([])
        if mat:UsdShade.MaterialBindingAPI.Apply(p).Bind(mats[mat],UsdShade.Tokens.weakerThanDescendants if table else UsdShade.Tokens.strongerThanDescendants)
        bounds=UsdGeom.BBoxCache(0,['default','render']).ComputeWorldBound(parent.GetPrim()).ComputeAlignedRange();worldlo=np.array(bounds.GetMin());worldhi=np.array(bounds.GetMax())
        if collision:proxy(name,((worldlo+worldhi)/2).tolist(),(worldhi-worldlo).tolist())
        furniture.append({'name':name,'asset':filename,'prim_path':path,'center_xyz_m':list(center),'size_m':list(size),'yaw_deg':yaw})
        if table:
            # Preserve imported tabletop and leg geometry, with wood/black face materials.
            for child in Usd.PrimRange(p):
                if not child.IsA(UsdGeom.Mesh):continue
                mesh=UsdGeom.Mesh(child);pts=np.array(mesh.GetPointsAttr().Get());counts=list(mesh.GetFaceVertexCountsAttr().Get());indices=list(mesh.GetFaceVertexIndicesAttr().Get());T=np.array(UsdGeom.Xformable(child).ComputeLocalToWorldTransform(0)).T;worldpts=(T@np.c_[pts,np.ones(len(pts))].T).T[:,:3];top=[];lower=[];offset=0
                for i,n in enumerate(counts):
                    z=worldpts[indices[offset:offset+n],2];offset+=n
                    (top if float(np.min(z))>center[2]+size[2]/2-.09 else lower).append(i)
                for suffix,faces,matname in [('Top',top,'hidden' if oval else mat),('Legs',lower,'black')]:
                    if faces:
                        sub=UsdGeom.Subset.Define(stage,str(child.GetPath())+'/Photo'+suffix);sub.CreateElementTypeAttr('face');sub.CreateIndicesAttr(faces);sub.CreateFamilyNameAttr('materialBind');UsdShade.MaterialBindingAPI.Apply(sub.GetPrim()).Bind(mats[matname])
        if oval:oval_top(name,center,size)
        return parent.GetPrim()
    def oval_top(name,center,size):
        x,y,z=center;sx,sy,sz=size;n=64;points=[]
        for zz in (z+sz/2-.05,z+sz/2):
            points.extend([(x+sx/2*math.cos(i*2*math.pi/n),y+sy/2*math.sin(i*2*math.pi/n),zz) for i in range(n)])
        counts=[n,n]+[4]*n;indices=list(reversed(range(n)))+list(range(n,2*n))
        for i in range(n):j=(i+1)%n;indices.extend([i,j,n+j,n+i])
        mesh=UsdGeom.Mesh.Define(stage,ROOT+'/Furnishings/'+name+'_OvalTop');mesh.CreatePointsAttr(points);mesh.CreateFaceVertexCountsAttr(counts);mesh.CreateFaceVertexIndicesAttr(indices);mesh.CreateSubdivisionSchemeAttr('none');UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(mats['white'])
    # Actual room relationships: left dining/TV, right kitchen and screened lounge.
    r=layout['room'];xmin,xmax,ymin,ymax=[r[k] for k in ('x_min','x_max','y_min','y_max')];h=r['wall_height_m']
    floor('Floor/DiningTiles',xmin,xmax,-.7,ymax,.001,'stone',1.2)
    for i,x in enumerate(np.arange(-1,9.01,.60)):box('Floor/GroutX'+str(i),[float(x),1.65,.002],[.008,4.70,.001],(.38,.36,.31))
    for i,y in enumerate(np.arange(-.7,4.01,.60)):box('Floor/GroutY'+str(i),[4,float(y),.002],[10,.008,.001],(.38,.36,.31))
    floor('Floor/KitchenLoungeWood',xmin,xmax,ymin,-.7,.002,'wood',1.8)
    # Full physical and visible exterior walls; ceiling stays hidden for inspection.
    proxy('WallFront',[-1,0,h/2],[.12,8,h]);box('Walls/Front',[-1,0,h/2],[.12,8,h],(.68,.64,.56))
    proxy('WallTV',[4,4,h/2],[10,.12,h]);box('Walls/TV',[4,4,h/2],[10,.12,h],(.51,.46,.38))
    box('Walls/KitchenBase',[4,-4,.1],[10,.12,.20],(.48,.37,.25))
    ceiling=box('Ceiling',[4,0,2.68],[10,8,.06],(.72,.72,.69));UsdGeom.Imageable(ceiling).MakeInvisible()
    proxy('WallKitchen',[4,-4,h/2],[10,.12,h]);box('Walls/Kitchen',[4,-4,h/2],[10,.12,h],(.48,.37,.25))
    # Photo 3 has two glazed entrance openings, rather than a central wooden double door.
    openings=[(-1.65,-.55),(1.55,2.65)];segments=[(-4,-1.65),(-.55,1.55),(2.65,4)]
    for i,(a,b) in enumerate(segments):
        proxy('WallEntry'+str(i),[9,(a+b)/2,h/2],[.12,b-a,h]);box('Walls/Entry'+str(i),[9,(a+b)/2,h/2],[.12,b-a,h],(.52,.40,.27))
        # Horizontal blind slats echo the timber blinds visible in photo 3.
        for k in range(38):box(f'Blinds/Entry{i}_{k}',[8.91,(a+b)/2,.38+k*.058],[.035,max(.05,b-a-.12),.040],(.40,.27,.15))
    for i,(a,b) in enumerate(openings):
        for y in (a,b):box(f'Entrance/Frame{i}_{y}',[8.93,y,1.2],[.08,.055,2.4],(.24,.26,.24))
        box('Entrance/Top'+str(i),[8.93,(a+b)/2,2.4],[.08,b-a,.06],(.24,.26,.24));box('Entrance/Transom'+str(i),[8.93,(a+b)/2,2.53],[.035,b-a-.05,.18],(.18,.35,.37));box('Entrance/ExitSign'+str(i),[8.85,(a+b)/2,2.40],[.025,.24,.12],(.03,.44,.28))
        # Open glass leaves remain beside each opening; the passage stays clear.
        if layout.get('entrance_doors_state','open')=='closed':
            box('Entrance/GlassLeaf'+str(i),[8.93,(a+b)/2,1.18],[.035,b-a-.055,2.36],(.35,.48,.48),True)
            box('Entrance/Handle'+str(i),[8.895,b-.18,1.05],[.025,.16,.025],(.65,.68,.65))
        else:
            leaf=box('Entrance/GlassLeaf'+str(i),[8.45,a+.04,1.1],[.9,.035,2.2],(.35,.48,.48),True);box('Entrance/Handle'+str(i),[8.25,a+.005,1.05],[.26,.025,.025],(.65,.68,.65))
    # Opaque sliding partition with aluminium tracks, not a transparent divider.
    part=layout['partition'];box('Partition/Panel',part['center_xyz_m'],part['size_m'],(.72,.71,.65),True)
    for x in np.linspace(part['center_xyz_m'][0]-part['size_m'][0]/2+.05,part['center_xyz_m'][0]+part['size_m'][0]/2-.05,part.get('panel_count',4)+1):box('Partition/PanelJoint'+str(round(x,2)),[float(x),-.677,1.32],[.012,.015,2.6],(.42,.43,.40))
    for z in (.035,2.62):box('Partition/Track'+str(z),[part['center_xyz_m'][0],part['center_xyz_m'][1],z],[part['size_m'][0],.15,.035],(.24,.25,.23))
    # Wood-panelling seams on kitchen wall; stone joints on the TV wall.
    for x in np.arange(-.9,9,.85):box('Walls/WoodJoint'+str(round(x,2)),[float(x),-3.929,1.3],[.012,.018,2.6],(.29,.24,.18))
    for x in np.arange(-.9,9,.7):box('Walls/StoneJoint'+str(round(x,2)),[float(x),3.928,1.3],[.008,.018,2.6],(.43,.40,.34))
    for z in (.65,1.3,1.95):box('Walls/StoneRow'+str(z),[4,3.925,z],[9.9,.015,.007],(.43,.40,.34))
    # Tables: two timber rectangles, one pale oval near the kitchen.
    for item in layout['tables']:
        x,y=item['center_xy_m'];sx,sy,sz=item['size_m'];oval=item['shape']=='oval';filename='Office/SM_TableA.usd' if oval else 'Office/SM_TableC.usd';mat='white' if oval else 'walnut'
        p=asset(item['id'],filename,[x,y,sz/2],[sx,sy,sz],mat=mat,collision=False,table=True,oval=oval)
        if oval:
            proxy(item['id']+'_top',[x,y,sz-.025],[sx,sy,.05]);proxy(item['id']+'_pedestal',[x,y,(sz-.05)/2],[.48,.42,sz-.05])
        else:
            proxy(item['id']+'_top',[x,y,sz-.025],[sx,sy,.05])
            for i,(a,b) in enumerate([(-1,-1),(-1,1),(1,-1),(1,1)]):proxy(item['id']+'_leg'+str(i),[x+a*(sx/2-.08),y+b*(sy/2-.07),(sz-.05)/2],[.06,.06,sz-.05])
        tables.append({'id':item['id'],'prim_path':str(p.GetPath()),'asset':filename})
    # Lounge behind the partition, as explicitly confirmed by the user.
    lounge=layout['lounge']
    for key in ('sofa_window','sofa_partition'):
        v=lounge[key];asset(key,'Office/SM_Sofa.usd',v['center_xyz_m'],v['size_m'],v['yaw_deg'],mat='gray')
    v=lounge['coffee_table'];asset('CoffeeTable','Office/SM_TableA.usd',v['center_xyz_m'],v['size_m'],mat='white',table=True,oval=True)
    v=lounge['bench'];asset('BenchFrame','Office/SM_TableCoffee.usd',v['center_xyz_m'],v['size_m'],mat='oak');box('Furnishings/BenchCushion',[1.15,-3.68,.46],[1.47,.38,.08],(.43,.42,.38))
    asset('FloorLamp','Office/SM_Lamp02.usd',[.32,-1.2,.76],[.30,.30,1.52],mat='black')
    # Window behind the long sofa; inset tinted glass and Venetian blind geometry.
    box('Window/LoungeFrame',[-.917,-2.50,1.85],[.06,2.65,1.28],(.58,.58,.52));box('Window/LoungeGlass',[-.875,-2.50,1.85],[.015,2.48,1.13],(.31,.49,.53))
    for y in (-3.72,-2.50,-1.28):box('Window/Mullion'+str(y),[-.85,y,1.85],[.035,.035,1.15],(.52,.54,.50))
    asset('LoungeBlinds','Office/SM_BlindsHorizontal_1m.usd',[-.81,-2.50,2.08],[.035,2.50,.70],mat='oak',collision=False)
    # Main wall television, book/shoe cubby unit near the glass entrance and a plant.
    asset('Television','Office/SM_TV_for_wall.usd',[3.5,3.88,1.52],[.09,1.85,1.10],yaw=-90,mat='black')
    storage=layout.get('storage')
    if storage:
        shelf=asset('EntryShelves','Office/SM_BookcaseA.usd',storage['center_xyz_m'],storage['size_m'],yaw=storage['yaw_deg'],mat='oak',collision=False)
        from tools.pantry_storage_collisions import add_storage_boards
        storage_spaces=add_storage_boards(stage,shelf,proxy)
    else:
        asset('EntryShelves','Office/SM_BookcaseA.usd',[8.60,.35,.67],[.38,.95,1.34],yaw=180,mat='oak');storage_spaces=[]
    asset('EntryPlant','Office/SM_Plant02.usd',layout.get('entry_plant_center_xyz_m',[8.34,1.15,.75]),[.65,.65,1.5],mat='green')
    # Long kitchenette: five cabinet doors and an actual sink/faucet asset.
    kitchen=layout['kitchen'];cx,cy,cz=kitchen['counter_center_xyz_m'];sx,sy,sz=kitchen['counter_size_m']
    proxy('KitchenCabinet',[cx,cy,cz],[sx,sy,sz]);asset('KitchenCabinet','Office/SM_Cupboard.usd',[cx,cy,.42],[.68,sx,.84],yaw=90,mat='gray',collision=False)
    for i in range(5):
        x=cx-sx/2+(i+.5)*sx/5;box('Kitchen/CabinetDoor'+str(i),[x,cy+.36,.43],[sx/5-.012,.022,.76],(.39,.40,.35));box('Kitchen/Handle'+str(i),[x,cy+.378,.77],[.11,.018,.012],(.73,.73,.67))
    # Countertop segments leave a real opening for the sink basin.
    sinkx=kitchen['sink_center_xyz_m'][0];hole=.90
    for name,a,b in [('Left',cx-sx/2,sinkx-hole/2),('Right',sinkx+hole/2,cx+sx/2)]:
        if b>a:box('Kitchen/Counter'+name,[(a+b)/2,cy,.895],[b-a,sy+.04,.05],(.48,.48,.44),True)
    box('Kitchen/CounterBack',[sinkx,cy-.29,.895],[hole,.12,.05],(.48,.48,.44),True)
    asset('lightwheel_Sink054','Lightwheel/Sink054/Sink054.usd',kitchen['sink_center_xyz_m'],[.88,.54,.59],yaw=180,mat=None,collision=False)
    proxy('SinkFaucet',[sinkx,cy-.1,1.13],[.20,.32,.46])
    asset('lightwheel_Microwave031','Lightwheel/Microwave031/Microwave031.usd',kitchen['microwave_center_xyz_m'],[.57,.45,.37],yaw=180,mat=None)
    asset('lightwheel_ElectricKettle001','Lightwheel/ElectricKettle001/ElectricKettle001.usd',[8.15,-3.52,1.41],[.22,.17,.25],yaw=180,mat=None)
    asset('WaterCooler','Office/SM_WaterCooler.usd',kitchen['water_cooler_center_xyz_m'],[.55,.60,1.32],yaw=180,mat='white')
    # Shelf above the sink and recognisable cups on both shelf and counter.
    box('Kitchen/UpperShelf',[7.25,-3.78,1.86],[2.75,.30,.035],(.40,.41,.37),True)
    for i in range(7):asset('ShelfCup'+str(i),'Office/SM_Cup_empty.usd',[6.10+i*.21,-3.70,1.93],[.085,.11,.105],mat='white',collision=False)
    for i in range(3):asset('CounterCup'+str(i),'Office/SM_Cup_empty.usd',[6.10+i*.12,-3.42,.98],[.085,.11,.105],mat='white',collision=False)
    box('Kitchen/TissueDispenser',[7.25,-3.91,1.47],[.28,.09,.25],(.15,.11,.075))
    box('Kitchen/Tissue',[7.25,-3.84,1.32],[.20,.05,.06],(.82,.81,.75))
    # Small wall art and clock beside the window, on the lounge side of partition.
    art_x=min(2.15,part['opening_end_x_m']-.525)
    box('Lounge/ArtFrame',[art_x,-.84,1.65],[.95,.055,.60],(.16,.095,.045));box('Lounge/ArtMat',[art_x,-.88,1.65],[.85,.018,.5],(.71,.63,.45));box('Lounge/ArtImage',[art_x,-.895,1.65],[.70,.012,.37],(.31,.33,.23))
    asset('LoungeClock','Office/SM_Clock_A.usd',[art_x,-.86,2.2],[.045,.34,.34],yaw=-90,mat='black',collision=False)
    # Simplified pendant silhouettes matching the three black/gold dining lights.
    for i,x in enumerate((1.3,4.2,6.9)):
        box('Lights/Cord'+str(i),[x,1.35,2.40],[.012,.012,.45],(.025,.025,.025))
        cone=UsdGeom.Cone.Define(stage,ROOT+'/Lights/Pendant'+str(i));cone.CreateRadiusAttr(.19);cone.CreateHeightAttr(.25);cone.CreateDisplayColorAttr([Gf.Vec3f(.045,.04,.03)]);UsdGeom.XformCommonAPI(cone).SetTranslate(Gf.Vec3d(x,1.35,2.08))
    for i,(x,y) in enumerate([(1.5,1.5),(4.5,1.5),(7.5,1.0),(.5,-2.5),(2.4,-2.5),(6.7,-2.8)]):
        light=UsdLux.RectLight.Define(stage,ROOT+'/Lights/CeilingFill'+str(i));light.CreateIntensityAttr(650.);light.CreateWidthAttr(1.2);light.CreateHeightAttr(.7);light.CreateEnableColorTemperatureAttr(True);light.CreateColorTemperatureAttr(4000.);UsdGeom.XformCommonAPI(light).SetTranslate(Gf.Vec3d(x,y,2.53))
    from tools.pantry_interactive_assets import mount_fridge
    fixture=mount_fridge(stage,assets,layout['interactive_fridge'],box,objects)
    from tools.pantry_fixture_lighting import add_fixture_lighting
    add_fixture_lighting(stage)
    # Rotate each table and its collision proxies about the configured centre.
    for item in layout['tables']:
        yaw=item.get('yaw_deg',0.)
        if not yaw:continue
        x,y=item['center_xy_m'];a=math.radians(yaw);d=np.eye(4);d[:2,:2]=[[math.cos(a),-math.sin(a)],[math.sin(a),math.cos(a)]];d[:2,3]=np.array([x,y])-d[:2,:2]@np.array([x,y])
        paths=[ROOT+'/Furnishings/'+item['id']]+[obj['prim_path'] for obj in objects if obj['id'].startswith('Collisions_'+item['id']+'_')]
        for path in paths:
            xf=UsdGeom.Xformable(stage.GetPrimAtPath(path));m=np.array(xf.GetLocalTransformation()).T;xf.MakeMatrixXform().Set(Gf.Matrix4d((d@m).T.tolist()))
    # Snapshot all collision poses after any orientation changes.
    for obj in objects:
        t=np.array(UsdGeom.Xformable(stage.GetPrimAtPath(obj['prim_path'])).ComputeLocalToWorldTransform(0)).T;scale=np.linalg.norm(t[:3,:3],axis=0);t[:3,:3]/=scale;obj.update(world_pose=t.tolist(),size_m=scale.tolist())
    for item in tables:
        b=UsdGeom.BBoxCache(0,['default','render']).ComputeWorldBound(stage.GetPrimAtPath(item['prim_path'])).ComputeAlignedRange();item.update(min_m=list(b.GetMin()),max_m=list(b.GetMax()))
    from tools.pantry_navigation_obstacles import add as add_navigation_obstacles
    add_navigation_obstacles(stage,assets)
    text=stage.Flatten().ExportToString().replace(str(assets),'/opt/rby1-sim-isaac/assets/research_environment');out=Usd.Stage.CreateInMemory();out.GetRootLayer().ImportFromString(text);out.GetRootLayer().Export(str(dest/'scene.usd'))
    manifest={'profile':'pantry','layout':layout,'tables':tables,'furniture':furniture,'storage_compartments':storage_spaces,'interactive_fixtures':[fixture],'obstacles':objects,'robot_commands_enabled':False,'scope':'Photo-inspired estimated geometry; no navigation or manipulation execution validation'};(dest/'manifest.json').write_text(json.dumps(manifest,indent=2));print('Built photo pantry:',len(tables),'tables,',len(objects),'collision objects,',len(furniture),'asset instances')
