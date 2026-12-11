"""Map overlay from camera estimates only (no simulator object poses)."""
import json,os
from pathlib import Path
import numpy as np
from PIL import Image,ImageDraw

def render(record,map_dir,destination):
    config=json.loads((map_dir/'validation.json').read_text());res=config['resolution_m'];origin=np.asarray(config['origin_world_m']);scale=5
    image=Image.open(map_dir/'pantry_map.png').convert('RGB');w,h=image.size;image=image.resize((w*scale,h*scale),Image.Resampling.NEAREST)
    canvas=Image.new('RGB',(w*scale,h*scale+100),'white');canvas.paste(image);draw=ImageDraw.Draw(canvas)
    row=0
    for role,color in [('pick',(230,30,30)),('place',(0,90,220))]:
        for item in record['matches'][role]:
            loc=item.get('container_geometry',{}) if item.get('container_geometry',{}).get('ok') else item.get('localization',{})
            if not loc.get('ok'):continue
            xyz=loc['position_world_m'];u=(xyz[0]-origin[0])/res*scale;v=(h-1-(xyz[1]-origin[1])/res)*scale
            draw.ellipse((u-7,v-7,u+7,v+7),outline='white',width=3);draw.line((u-11,v,u+11,v),fill=color,width=3);draw.line((u,v-11,u,v+11),fill=color,width=3)
            draw.text((u+14,v-12),role+': '+item['label'],fill=color,stroke_width=1,stroke_fill='white')
            draw.text((15,h*scale+12+row*22),f"{role}: {item['label']} | {item['camera_id']} | {'rim centre' if loc.get('opening_height_world_m') is not None else 'visible surface'} xyz = ({xyz[0]:.3f}, {xyz[1]:.3f}, {xyz[2]:.3f}) m",fill=color);row+=1
    draw.text((15,h*scale+75),'RGB-D estimates only | map frame = Isaac World | no robot execution',fill=(40,40,40))
    tmp=destination.with_name(destination.stem+'.tmp.png');canvas.save(tmp);os.replace(tmp,destination)
