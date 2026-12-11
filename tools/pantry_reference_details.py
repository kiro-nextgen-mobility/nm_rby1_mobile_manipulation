"""Reference-image pantry furniture and floor graphics; static scene construction only."""
from pathlib import Path
import math
import numpy as np
from pxr import Usd,UsdGeom,UsdPhysics,UsdShade,Sdf,Gf,Vt
ROOT='/World/Pantry'

def add_details(stage,cube,assets,layout):
    def box(name,c,s,col,collision=False):cube('Furnishings/'+name.replace('-','neg').replace('.','_'),c,s,col,collision)
    wood=(.40,.22,.10);dark=(.055,.055,.045);metal=(.40,.43,.42);green=(.28,.44,.29)
    # Main green circulation area and local medium/restricted zones (visual annotation only).
    cube('Zones/Main',[2.85,.6,.001],[7.4,3.5,.002],(.40,.65,.43))
    cube('Zones/Table2',[5.25,-1.9,.0025],[2.2,1.8,.002],(.44,.65,.43))
    cube('Zones/Table3',[2.55,-1.9,.0025],[2.5,1.8,.002],(.75,.53,.23))
    # Thin wood boards remain visible around the coloured areas.
    for j,y in enumerate(np.arange(-2.9,3,.20)):
        cube('FloorBoards/B'+str(j),[3.,float(y),-.0005],[7.9,.19,.001],(.43+.025*(j%3),.28+.015*(j%3),.16))
    # Wood wall panelling, a rear window and brick columns, following the reference view.
    for i,y in enumerate(np.arange(-2.85,3,.22)):
        box('RearPanel'+str(i),[6.925,float(y),1.25],[.018,.208,2.5],(.30+.02*(i%3),.17+.015*(i%3),.08))
    for ysign in (-1,1):
        for i,x in enumerate(np.arange(-.8,7,.24)):
            box(('Left' if ysign>0 else 'Right')+'Panel'+str(i),[float(x),ysign*2.925,1.25],[.23,.018,2.5],(.50,.34,.19))
    box('WindowFrame',[6.89,-1.45,1.98],[.08,2.55,.98],(.15,.09,.045))
    box('WindowGlass',[6.835,-1.45,1.98],[.018,2.38,.81],(.82,.88,.86))
    box('WindowDivider',[6.81,-1.45,1.98],[.035,.045,.83],wood)
    for ci,cy in enumerate((2.88,-.15,-2.88)):
        for row in range(13):
            for col in range(2):
                box(f'Brick{ci}_{row}_{col}',[6.86,cy+(col-.5)*.13+(row%2)*.025,.095+row*.19],[.12,.124,.18],(.40+.035*(row%3),.20,.12))
    # Fridge at upper-left; dispenser immediately below it and another near the entrance.
    def fridge(name,x,y,sx=.80,sy=.70,sz=1.85):
        box(name+'/Body',[x,y,sz/2],[sx,sy,sz],dark,True)
        box(name+'/UpperDoor',[x,y-sy/2-.012,sz*.75],[sx*.95,.024,sz*.47],(.075,.075,.065))
        box(name+'/LowerDoor',[x,y-sy/2-.012,sz*.25],[sx*.95,.024,sz*.47],(.09,.09,.075))
        box(name+'/Handle',[x+.29,y-sy/2-.035,sz*.68],[.025,.035,.28],metal)
    if not layout.get('interactive_fridge'):fridge('Fridge',6.18,2.54)
    def dispenser(name,x,y):
        box(name+'/Body',[x,y,.64],[.63,.58,1.28],(.065,.075,.075),True)
        box(name+'/Panel',[x,y-.303,.91],[.45,.025,.39],(.31,.38,.37))
        box(name+'/TapA',[x-.11,y-.34,.82],[.045,.07,.06],(.1,.4,.7))
        box(name+'/TapB',[x+.11,y-.34,.82],[.045,.07,.06],(.7,.15,.12))
        box(name+'/Tray',[x,y-.36,.65],[.42,.15,.025],metal)
    dispenser('DispenserBack',4.77,2.58);dispenser('DispenserEntry',.37,2.58)
    # Sink cabinet along the left wall, with a shallow open basin and a faucet.
    box('Sink/Cabinet',[2.56,2.58,.43],[1.65,.68,.86],(.25,.27,.25),True)
    box('Sink/Top',[2.56,2.58,.88],[1.73,.74,.05],metal)
    box('Sink/Basin',[2.58,2.50,.909],[.68,.42,.012],(.12,.17,.18))
    for i,(c,s) in enumerate([([2.58,2.27,.93],[.72,.025,.05]),([2.58,2.73,.93],[.72,.025,.05]),([2.225,2.50,.93],[.025,.46,.05]),([2.935,2.50,.93],[.025,.46,.05])]):box('Sink/Rim'+str(i),c,s,(.62,.66,.65))
    box('Sink/TapStem',[2.65,2.79,1.065],[.035,.035,.30],(.65,.68,.67));box('Sink/TapSpout',[2.65,2.68,1.20],[.035,.25,.035],(.65,.68,.67))
    box('Sink/DoorLine',[2.56,2.225,.43],[.012,.018,.70],(.10,.11,.10))
    for x in (2.45,2.68):box('Sink/Handle'+str(x),[x,2.20,.62],[.035,.03,.15],metal)
    # Asset geometry with a local preview material, avoiding dependence on the source MDL library.
    def furniture_asset(name,filename,center,size,color,yaw=0.):
        name=name.replace('-','neg').replace('.','_')
        parent=UsdGeom.Xform.Define(stage,ROOT+'/Furnishings/'+name);prim=stage.DefinePrim(str(parent.GetPath())+'/Asset');prim.GetReferences().AddReference(str(assets/'Office'/filename))
        src=Usd.Stage.Open(str(assets/'Office'/filename));b=UsdGeom.BBoxCache(0,['default','render','proxy']).ComputeWorldBound(src.GetDefaultPrim()).ComputeAlignedRange();lo=np.array(b.GetMin());hi=np.array(b.GetMax());scale=np.array(size)/(hi-lo)
        a=yaw;R=np.array([[math.cos(a),-math.sin(a),0],[math.sin(a),math.cos(a),0],[0,0,1]]);M=np.eye(4);M[:3,:3]=R@np.diag(scale);M[:3,3]=np.array(center)-M[:3,:3]@((hi+lo)/2);parent.MakeMatrixXform().Set(Gf.Matrix4d(M.T.tolist()))
        mat=UsdShade.Material.Define(stage,ROOT+'/Materials/'+name);shader=UsdShade.Shader.Define(stage,str(mat.GetPath())+'/Preview');shader.CreateIdAttr('UsdPreviewSurface');shader.CreateInput('diffuseColor',Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color));shader.CreateInput('roughness',Sdf.ValueTypeNames.Float).Set(.78);mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(),'surface');UsdShade.MaterialBindingAPI.Apply(prim).Bind(mat,UsdShade.Tokens.strongerThanDescendants)
        for child in Usd.PrimRange(prim):
            if child.IsA(UsdGeom.Mesh):UsdPhysics.CollisionAPI.Apply(child).CreateCollisionEnabledAttr(False)
            if child.HasAPI(UsdPhysics.RigidBodyAPI):UsdPhysics.RigidBodyAPI(child).CreateRigidBodyEnabledAttr(False)
        return parent
    # Sofa faces toward the entrance. Chairs face inward across the tables.
    furniture_asset('Sofa','SM_Sofa.usd',[6.25,1.02,.47],[.90,2.18,.94],(.43,.22,.14),math.pi)
    box('SofaProxy',[6.25,1.02,.47],[.90,2.18,.94],dark,True)
    stool=UsdGeom.Cylinder.Define(stage,ROOT+'/Furnishings/Stool');stool.CreateRadiusAttr(.23);stool.CreateHeightAttr(.45);stool.CreateDisplayColorAttr([Gf.Vec3f(.43,.27,.13)]);UsdGeom.XformCommonAPI(stool).SetTranslate(Gf.Vec3d(6.08,-.55,.225));UsdPhysics.CollisionAPI.Apply(stool.GetPrim());box('StoolProxy',[6.08,-.55,.225],[.46,.46,.45],wood,True)
    if layout.get('chairs_enabled',True):
        for table in layout['tables']:
            x,y=table['center_xy_m'];sx,sy,_=table['size_m']
            for side in (-1,1):
                for k,dx in enumerate((-.48,.48)):
                    name=table['id']+f'_Chair_{side}_{k}';cy=y+side*(sy/2+.28);cx=x+dx
                    furniture_asset(name,'SM_Chair.usd',[cx,cy,.44],[.43,.43,.88],green,math.pi/2 if side<0 else -math.pi/2)
                    # AABB proxy includes the full chair, intentionally representing occupied seating space.
                    box(name+'_Proxy',[cx,cy,.44],[.43,.43,.88],green,True)
    # Wall TV on the right side, without a floor-blocking media console.
    box('TV/Frame',[4.02,-2.89,1.52],[2.03,.10,1.18],(.025,.025,.023),True)
    box('TV/Screen',[4.02,-2.825,1.52],[1.91,.018,1.05],(.045,.055,.062))
    # Low bookshelf on the front wall, as shown in the lower middle of the image.
    box('Bookshelf/Body',[-.69,-.18,.41],[.35,1.62,.82],wood,True)
    UsdGeom.Imageable(stage.GetPrimAtPath(ROOT+'/Furnishings/Bookshelf/Body')).MakeInvisible()
    box('Bookshelf/Back',[-.53,-.18,.41],[.04,1.62,.82],wood)
    for sy in (-.97,.61):box('Bookshelf/Side'+str(sy),[-.69,sy,.41],[.35,.04,.82],wood)
    for shelfz in (.08,.43,.80):box('Bookshelf/Shelf'+str(shelfz),[-.69,-.18,shelfz],[.35,1.53,.035],(.57,.37,.18))
    colors=[(.18,.34,.37),(.65,.24,.13),(.62,.53,.26),(.20,.28,.47),(.39,.21,.18)]
    for i,y in enumerate(np.linspace(-.86,.5,18)):
        for z in (.26,.60):box(f'Bookshelf/Book{i}_{z}',[-.74,float(y),z],[.20,.045,.23+.03*(i%3)],colors[i%len(colors)])
    # Two open door leaves on the lower-left entrance. Collision boxes keep an open doorway.
    cy=layout['room'].get('entrance_center_y_m',0.);door=layout['room']['entrance_width_m']
    for side in (-1,1):
        angle=side*math.radians(80);length=door/2-.02;hinge=np.array([-1.,cy+side*door/2,.95]);vec=np.array([math.sin(abs(angle))*length/2,-side*math.cos(angle)*length/2,0.]);c=hinge+vec
        box('DoorLeaf'+str(side),c.tolist(),[length,.055,1.9],wood,True)
        prim=stage.GetPrimAtPath(ROOT+'/Furnishings/DoorLeaf'+str(side).replace('-','neg'));UsdGeom.XformCommonAPI(prim).SetRotate(Gf.Vec3f(0,0,-side*10))
    for prim in list(stage.Traverse()):
        if str(prim.GetPath()).startswith(ROOT+'/Furnishings/') and prim.GetName().endswith('Proxy'):
            UsdGeom.Imageable(prim).MakeInvisible()
    if layout.get('asset_furniture'):
        # Keep simple conservative collision proxies hidden, replace visible mock-ups.
        def hide_group(path):
            prim=stage.GetPrimAtPath(ROOT+'/Furnishings/'+path)
            if prim:
                if not prim.GetTypeName(): prim.SetTypeName('Xform')
                UsdGeom.Imageable(prim).MakeInvisible()
        hide_group('DispenserBack');hide_group('DispenserEntry')
        for name,x in [('WaterCoolerBack',4.77),('WaterCoolerEntry',.37)]:
            furniture_asset(name,'SM_WaterCooler.usd',[x,2.58,.64],[.55,.55,1.28],(.67,.72,.75))
        hide_group('TV')
        furniture_asset('TelevisionAsset','SM_TV_for_wall.usd',[4.02,-2.89,1.52],[.10,2.03,1.18],(.035,.04,.045),math.pi/2)
        hide_group('Bookshelf')
        furniture_asset('BookcaseAsset','SM_BookcaseA.usd',[-.69,-.18,.41],[.35,1.62,.82],(.49,.31,.15))
        hide_group('Sink/Cabinet');hide_group('Sink/DoorLine')
        for name in ['Handle2_45','Handle2_68']:hide_group('Sink/'+name)
        furniture_asset('SinkCabinetAsset','SM_Cupboard.usd',[2.56,2.58,.43],[.68,1.65,.86],(.57,.55,.49),math.pi/2)
        for side in (-1,1):
            name='DoorLeaf'+str(side).replace('-','neg');prim=stage.GetPrimAtPath(ROOT+'/Furnishings/'+name)
            center=UsdGeom.XformCommonAPI(prim).GetXformVectors(0)[0];hide_group(name)
            furniture_asset(name+'Asset','SM_DoorB_Door.usd',list(center),[.055,layout['room']['entrance_width_m']/2-.02,1.9],(.40,.24,.12),math.radians(90-side*10))
    for group in stage.GetPrimAtPath(ROOT+'/Furnishings').GetChildren():
        if not group.GetTypeName():group.SetTypeName('Xform')
    # Korean labels on floor/tabletops, with actual UV textures (no GUI overlay).
    from PIL import Image,ImageDraw,ImageFont
    texture_dir=assets/'pantry'/'textures';texture_dir.mkdir(exist_ok=True);font=ImageFont.truetype('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc',88)
    def label(name,text,center,width,height):
        image=Image.new('RGBA',(512,128),(0,0,0,0));draw=ImageDraw.Draw(image);draw.text((256,64),text,font=font,fill=(20,35,25,255),anchor='mm');path=texture_dir/(name+'.png');image.save(path)
        x,y,z=center;mesh=UsdGeom.Mesh.Define(stage,ROOT+'/Labels/'+name);mesh.CreatePointsAttr([Gf.Vec3f(x-height/2,y+width/2,z),Gf.Vec3f(x-height/2,y-width/2,z),Gf.Vec3f(x+height/2,y-width/2,z),Gf.Vec3f(x+height/2,y+width/2,z)]);mesh.CreateFaceVertexCountsAttr([4]);mesh.CreateFaceVertexIndicesAttr([0,1,2,3]);mesh.CreateSubdivisionSchemeAttr('none');UsdGeom.PrimvarsAPI(mesh).CreatePrimvar('st',Sdf.ValueTypeNames.TexCoord2fArray,UsdGeom.Tokens.vertex).Set([(0,0),(1,0),(1,1),(0,1)])
        mat=UsdShade.Material.Define(stage,ROOT+'/Materials/Label'+name);tex=UsdShade.Shader.Define(stage,str(mat.GetPath())+'/Texture');tex.CreateIdAttr('UsdUVTexture');tex.CreateInput('file',Sdf.ValueTypeNames.Asset).Set(str(path));tex.CreateInput('st',Sdf.ValueTypeNames.Float2).ConnectToSource(UsdShade.Shader.Define(stage,str(mat.GetPath())+'/UV').ConnectableAPI(),'result')
        uv=UsdShade.Shader(stage.GetPrimAtPath(str(mat.GetPath())+'/UV'));uv.CreateIdAttr('UsdPrimvarReader_float2');uv.CreateInput('varname',Sdf.ValueTypeNames.Token).Set('st')
        shader=UsdShade.Shader.Define(stage,str(mat.GetPath())+'/Preview');shader.CreateIdAttr('UsdPreviewSurface');shader.CreateInput('diffuseColor',Sdf.ValueTypeNames.Color3f).ConnectToSource(tex.ConnectableAPI(),'rgb');shader.CreateInput('opacity',Sdf.ValueTypeNames.Float).ConnectToSource(tex.ConnectableAPI(),'a');shader.CreateInput('opacityThreshold',Sdf.ValueTypeNames.Float).Set(.05);mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(),'surface');UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(mat)
    for item in layout['tables']:label(item['id'],item['id'].replace('table','테이블'),[*item['center_xy_m'],.785],.69,.22)
    label('Kitchen','주방',[2.1,1.72,.005],.85,.32);label('Lounge','소파',[5.45,1.0,.005],.85,.30);label('Room','탕비실',[3.9,.0,.005],1.5,.40)
    label('Bookshelf','책장',[-.69,-.18,.83],1.1,.20)
    # Small cups make the tables recognisable as pantry work surfaces.
    for i,item in enumerate(layout['tables']):
        x,y=item['center_xy_m']
        if layout.get('asset_furniture'):
            furniture_asset('CupAsset'+str(i),'SM_Cup_empty.usd',[x-.4,y,.83],[.09,.12,.10],(.82,.82,.75))
            continue
        cup=UsdGeom.Cylinder.Define(stage,ROOT+'/Furnishings/Cup'+str(i));cup.CreateRadiusAttr(.045);cup.CreateHeightAttr(.07);cup.CreateDisplayColorAttr([Gf.Vec3f(.72,.65,.48)]);UsdGeom.XformCommonAPI(cup).SetTranslate(Gf.Vec3d(x-.4,y,.815))
