"""Bounded demo dispatch through the existing language parser and SemanticMapDB.

No robot/SDK imports or simulator object poses. The verified two-command task
remains the executor; this adapter supplies its actual inputs and DB resolutions.
"""
import json
import os
import subprocess
import sys
import time
from datetime import datetime,timezone
from pathlib import Path
import numpy as np
from tools.context import PROJECT_ROOT as ROOT,CONFIG_DIR

SUPPORTED=(('red can','pink box'),('blue can','yellow box'))
SCENARIOS={'two_table':SUPPORTED,'short':(('red can','yellow box'),)}
CAMERAS={'table1':('first_table','table1'),'table2':('second_table','table2')}


def parse_existing(text,output):
    if os.environ.get('RBY1_ROS_ENV_FILE'):
        from tools.ros_process import run
        run('tools.parse_natural_language', text, '--output', output, timeout=90.)
        return json.loads(output.read_text())
    subprocess.run(['bash','-c','source /opt/ros/humble/setup.bash\nexec /usr/bin/python3 "$@"',
        'parse',str(ROOT/'tools/parse_natural_language.py'),text,'--output',str(output)],
        cwd=ROOT,check=True,stdout=subprocess.DEVNULL)
    return json.loads(output.read_text())


def create_session(commands_file,out,parser=None,scenario='two_table'):
    """Validate both real inputs before perception, planning, or robot movement."""
    payload=json.loads(Path(commands_file).read_text())
    commands=payload.get('commands') if isinstance(payload,dict) else payload
    pairs=SCENARIOS[scenario]
    if not isinstance(commands,list) or len(commands)!=len(pairs):
        raise ValueError('Demo command count does not match the selected scenario')
    out=Path(out);out.mkdir(parents=True,exist_ok=True)
    manifest=dict(schema=1,scenario=scenario,commands_file=str(Path(commands_file).resolve()),
        created_wall_time_unix=time.time(),commands=[],database=str((out/'pantry_demo.sqlite3').resolve()),
        events_file=str((out/'demo_events.jsonl').resolve()),uses_simulator_object_poses=False,
        parser_source=str(ROOT/'tools/parse_natural_language.py'),validated=False)
    path=out/'demo_session.json';path.write_text(json.dumps(manifest,ensure_ascii=False,indent=2))
    session=DemoCommandSession(path)
    for index,item in enumerate(commands):
        text=item.get('text') if isinstance(item,dict) else item
        if not isinstance(text,str) or not text.strip():raise ValueError('Demo command must be nonempty text')
        received=item.get('submitted_wall_time_unix',time.time()) if isinstance(item,dict) else time.time()
        session.event('USER_COMMAND',command_index=index,text=text,submitted_wall_time_unix=received)
        session.event('LLM_PARSE_STARTED',command_index=index,text=text)
        parsed=(parser or parse_existing)(text,out/f'parsed_command_{index+1}.json')
        session.event('LLM_PARSE_FINISHED',command_index=index,result=parsed)
        if not parsed.get('ok') or (parsed.get('pick'),parsed.get('place'))!=pairs[index]:
            session.event('COMMAND_REJECTED',command_index=index,reason='Outside verified two-command demo scope')
            raise ValueError('Unsupported demo command/order; verified scope is red→pink then blue→yellow')
        manifest['commands'].append(dict(index=index,text=text,parsed=parsed))
    manifest['validated']=True;path.write_text(json.dumps(manifest,ensure_ascii=False,indent=2))
    return DemoCommandSession(path)


def semantic_db_class():
    source=Path(os.environ.get('RBY1_SEMANTIC_MAP_SOURCE',
        ROOT/'integrations/legacy_ros2/sm_semantic_map')).expanduser().resolve()
    if not (source/'sm_semantic_map/semantic_db.py').is_file():
        raise FileNotFoundError('Semantic DB package missing; restore integrations/legacy_ros2 or set RBY1_SEMANTIC_MAP_SOURCE: '+str(source))
    if str(source) not in sys.path:sys.path.insert(0,str(source))
    from sm_semantic_map.semantic_db import SemanticMapDB
    return SemanticMapDB


def ingest_camera_observations(rows, history_source, required, database_path, seed, on_ingest=None):
    """Persist camera-derived world geometry and read both requested labels back."""
    stations=json.loads((CONFIG_DIR/'base_navigation.json').read_text())['stations']
    observed={}
    for row in rows:
        for camera in row['cameras']:
            camera_id=camera['camera_id']
            if camera_id not in CAMERAS:continue
            for hit in camera['detections']:
                label=hit['label']
                geometry=hit.get('cylinder_geometry' if label.endswith(' can') else 'container_geometry',{})
                if label not in sum((list(pair) for pair in SUPPORTED),[]) or not geometry.get('ok'):continue
                observed[(label,camera_id)]=(camera,hit,geometry)
    items=[]
    for (label,camera_id),(camera,hit,geometry) in observed.items():
        zone,station=CAMERAS[camera_id]
        point=geometry['center_world_m'] if label.endswith(' can') else geometry['position_world_m']
        if np.asarray(point).shape!=(3,) or not np.all(np.isfinite(point)):raise ValueError('Invalid camera object position')
        stamp=float(camera['frame_time_unix']);approach=stations[station]['work_pose']
        observation=dict(hit,camera_id=camera_id,camera_path=camera.get('camera_path'),
            frame_time_unix=stamp,history_source=str(Path(history_source).resolve()),
            source_system_time_s=camera.get('source_system_time_s'),
            session=camera.get('session'),frame_key=camera.get('frame_key'),
            capture_sim_time_s=camera.get('capture_sim_time_s'),
            position_source='fixed_camera_rgbd_geometry',
            approach_pose_source='validated_station_configuration',uses_simulator_object_poses=False)
        items.append(dict(object_id=label.replace(' ','_'),canonical_name=label,aliases=[label],
            semantic_class='can' if label.endswith(' can') else 'box',
            capabilities=['pick'] if label.endswith(' can') else ['place'],zone=zone,
            source_sensor=camera_id,status='AVAILABLE',object_pose=dict(zip(('x','y','z'),map(float,point))),
            approach_pose=dict(zip(('x','y','yaw'),map(float,approach))),approach_clearance_m=.33,
            observation=observation,location_reference=f'camera:{camera_id}',
            updated_at=datetime.fromtimestamp(stamp,timezone.utc).isoformat()))
    for query in required:
        if sum(item['canonical_name']==query for item in items)!=1:
            raise ValueError('Exactly one current camera-derived semantic object required: '+query)
    seed.write_text(json.dumps(dict(frame_id='world', objects=items), ensure_ascii=False, indent=2))
    database = semantic_db_class()(database_path)
    try:
        count = database.load_seed(seed)
        resolved = dict(zip(('pick', 'place'), (database.find(query) for query in required)))
    finally:
        database.close()
    if on_ingest is not None:
        on_ingest(count)
    return resolved


class DemoCommandSession:
    def __init__(self,path):
        self.path=Path(path).resolve();self.data=json.loads(self.path.read_text())

    def event(self,event,**details):
        record=dict(event=event,wall_time_unix=time.time(),**details)
        with Path(self.data['events_file']).open('a') as log:
            log.write(json.dumps(record,ensure_ascii=False)+'\n')
        return record

    def command(self,index):
        if not self.data.get('validated'):raise ValueError('Demo commands have not passed pre-motion validation')
        item=self.data['commands'][index]
        pairs=SCENARIOS[self.data.get('scenario','two_table')]
        if not item['parsed'].get('ok') or (item['parsed'].get('pick'),item['parsed'].get('place'))!=pairs[index]:
            raise ValueError('Demo command manifest was changed outside the verified scope')
        return item

    def resolve(self,index,rows,history_source):
        """Ingest current camera evidence, then genuinely look up both queries."""
        command=self.command(index)
        seed=self.path.parent/f'camera_semantic_seed_{index+1}.json'
        def on_ingest(count):
            self.event('SEMANTIC_DB_INGEST',command_index=index,objects=count,database=self.data['database'],source=str(seed))

        required = SCENARIOS[self.data.get('scenario','two_table')][index]
        resolved = ingest_camera_observations(rows, history_source, required, self.data['database'], seed, on_ingest)
        for role,item in resolved.items():
            if item is None or role not in item['capabilities'] or item['status']!='AVAILABLE' or item['frame_id']!='world':
                raise ValueError('Semantic DB lookup is not executable: '+role)
            camera=item['source_sensor']
            if camera not in CAMERAS or CAMERAS[camera][0]!=item['zone']:raise ValueError('Semantic DB camera/zone mismatch')
        route=dict(source_station=CAMERAS[resolved['pick']['source_sensor']][1],
                   destination_station=CAMERAS[resolved['place']['source_sensor']][1])
        expected=('table1','table1') if self.data.get('scenario')=='short' else ('table1','table2') if index==0 else ('table2','table1')
        if (route['source_station'],route['destination_station'])!=expected:
            raise ValueError('Camera-derived semantic route lies outside verified demo stations')
        result=dict(command_index=index,input=command['text'],parsed=command['parsed'],
            **resolved,**route,database=self.data['database'],uses_simulator_object_poses=False)
        target=self.path.parent/f'semantic_resolution_{index+1}.json'
        target.write_text(json.dumps(result,ensure_ascii=False,indent=2))
        self.event('SEMANTIC_DB_RESOLVED',**result)
        return result

    def check_frozen_pick(self,resolution,candidate):
        item=resolution['pick'];observed=np.array([item['object_x'],item['object_y'],item['object_z']])
        frozen=np.asarray(candidate['grasp_pose_world'],dtype=float)[:3,3]
        if (candidate.get('source_camera')!=item['source_sensor']
                or candidate.get('object_id')!=item['object_id']
                or np.linalg.norm(frozen-observed)>.005):
            raise ValueError('Frozen camera grasp does not match the semantic DB selection')
        self.event('FROZEN_TARGET_SELECTED',command_index=resolution['command_index'],
                   object_id=item['object_id'],candidate_id=candidate.get('id'),
                   camera_id=item['source_sensor'],center_error_m=float(np.linalg.norm(frozen-observed)))


def session_from_profile(profile):
    path=profile.get('demo_session_file')
    return DemoCommandSession(path) if path else None
