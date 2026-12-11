"""Extend the existing local language parser / SemanticMapDB to the two new missions."""
import argparse,json,time
from datetime import datetime,timezone
from pathlib import Path
import numpy as np
from tools.demo_command_session import parse_existing,semantic_db_class


def sink_resolution(text,frozen,out,approach,database_path=None):
    out=Path(out);out.mkdir(parents=True,exist_ok=True);parsed=parse_existing(text,out/'parsed.json')
    if not parsed.get('ok'):raise ValueError('Existing language parser rejected command')
    stamp=frozen['frozen_wall_time_unix'];items=[]
    def item(identifier,label,aliases,kind,roles,point,observation):
        return dict(object_id=identifier,canonical_name=label,aliases=aliases,semantic_class=kind,capabilities=roles,
            zone='sink_station',source_sensor='sink',status='AVAILABLE',object_pose=dict(zip(('x','y','z'),map(float,point))),
            approach_pose=dict(zip(('x','y','yaw'),map(float,approach))),approach_clearance_m=.008,
            observation=dict(observation,uses_simulator_object_poses=False,position_source='shelf_camera_rgbd'),
            location_reference='camera:sink',updated_at=datetime.fromtimestamp(stamp,timezone.utc).isoformat())
    centers=[]
    for name in ('apple','orange','lime'):
        hit=frozen['objects'][name];point=hit['fruit_geometry']['center_world_m'];centers.append(point)
        items.append(item(name,name,[name], 'fruit',['pick'],point,hit))
    items.append(item('fruits','fruits',['fruit','과일들','과일'],'collection',['pick'],np.mean(centers,axis=0),
        dict(member_ids=['apple','orange','lime'],membership_source='three currently detected camera objects')))
    box=frozen['objects']['sink basket'];items.append(item('sink_basket','sink basket',
        ['sink basin basket','wash basket','basket in sink','싱크대 바구니'],'basket',['place'],box['container_geometry']['position_world_m'],box))
    seed=out/'camera_seed.json';seed.write_text(json.dumps(dict(frame_id='world',objects=items),ensure_ascii=False,indent=2))
    database_path=Path(database_path) if database_path is not None else out/'semantic_map.sqlite3'
    db=semantic_db_class()(database_path)
    try:
        count=db.load_seed(seed);resolved={role:db.find(parsed[role]) for role in ('pick','place')}
        if any(resolved[r] is None or r not in resolved[r]['capabilities'] for r in resolved):raise ValueError('Command has no executable current camera/DB match')
        pick=resolved['pick'];ids=pick['observation'].get('member_ids',[pick['object_id']])
        selected={name:db.find(name)['observation'] for name in ids}
        if set(ids)-{'apple','orange','lime'} or resolved['place']['object_id']!='sink_basket':raise ValueError('Command outside fixed-base sink mission')
        dispatch=dict(frozen,objects={**selected,'sink basket':resolved['place']['observation']})
    finally:db.close()
    result=dict(input=text,parsed=parsed,objects_ingested=count,resolved=resolved,selected_object_ids=ids,
        database=str(database_path.resolve()),base_policy='fixed during manipulation; torso yaw and height allowed',uses_simulator_object_poses=False)
    (out/'resolution.json').write_text(json.dumps(result,ensure_ascii=False,indent=2));(out/'dispatch.json').write_text(json.dumps(dispatch,indent=2))
    return result,dispatch


def main():
    p=argparse.ArgumentParser();p.add_argument('text');p.add_argument('--frozen',type=Path,required=True);p.add_argument('--output',type=Path,required=True)
    p.add_argument('--approach',type=float,nargs=3,required=True);a=p.parse_args()
    print(json.dumps(sink_resolution(a.text,json.loads(a.frozen.read_text()),a.output,a.approach)[0],ensure_ascii=False,indent=2))

if __name__=='__main__':main()
