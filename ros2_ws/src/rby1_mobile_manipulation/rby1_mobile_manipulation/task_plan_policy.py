"""Bounded capability planning. Contains no SDK, simulator or target coordinates."""
from hashlib import sha256
import json
import re

CATALOG = {
    'red_can': ('red can', 'table1', 'can'),
    'blue_can': ('blue can', 'table2', 'can'),
    'yellow_box': ('yellow box', 'table1', 'container'),
    'pink_box': ('pink box', 'table2', 'container'),
    'cart_left_bin': ('left cart trash bin', 'cart', 'container'),
    'sink_basket': ('sink basket', 'sink', 'container'),
    'apple': ('apple', 'sink', 'fruit'),
    'orange': ('orange', 'sink', 'fruit'),
    'lime': ('lime', 'sink', 'fruit'),
}
ALIASES = {
    'red can':'red_can', 'red soda can':'red_can', 'blue can':'blue_can',
    'yellow box':'yellow_box', 'pink box':'pink_box',
    'left cart trash bin':'cart_left_bin', 'cart left bin':'cart_left_bin',
    'trash bin':'cart_left_bin', 'trash can':'cart_left_bin', 'cart trash bin':'cart_left_bin',
    'left trash can of cleaning cart':'cart_left_bin', 'left trash bin of cleaning cart':'cart_left_bin',
    'left trash can on cleaning cart':'cart_left_bin', 'left trash bin on cleaning cart':'cart_left_bin',
    'sink basket':'sink_basket', 'basket in sink':'sink_basket',
    'basket inside sink':'sink_basket', 'basket in the sink':'sink_basket',
    'apple':'apple', 'orange':'orange', 'lime':'lime',
}

def split_instructions(text):
    if not isinstance(text, str) or not text.strip() or len(text)>4000:
        raise ValueError('Provide a nonempty instruction of at most 4000 characters')
    # A newline or semicolon is an explicit task boundary, never infer one
    # from object descriptions or silently reorder LLM output.
    parts=[part.strip() for part in re.split(r'[\n;]+',text) if part.strip()]
    if not 1<=len(parts)<=8:raise ValueError('One to eight explicit instructions are supported')
    return parts

def object_ids(query):
    text=' '.join(query.lower().strip().split())
    if text in ('fruits','fruit','all fruits','three fruits','all the fruits'):
        return ['apple','orange','lime']
    key=ALIASES.get(text, text if text in CATALOG else None)
    if key is None:raise ValueError('Unresolved semantic query: '+query)
    return [key]

def resolve_step(index,instruction,pick_query,place_query,observed):
    picks,places=object_ids(pick_query),object_ids(place_query)
    if len(places)!=1:raise ValueError('Exactly one destination is required')
    destination=places[0]
    if destination not in observed or any(p not in observed for p in picks):
        raise ValueError('Task object is not in the camera-observed Semantic DB')
    for key in [*picks,destination]:
        obj=observed[key]
        if not obj['pose_valid'] or obj['frame_id']!='world' or not obj['source_session_id']:
            raise ValueError('Unqualified semantic observation: '+key)
    source_cameras={observed[p]['camera_id'] for p in picks}
    if len(source_cameras)!=1:raise ValueError('A collection must share one observed work station')
    source=next(iter(source_cameras));dest=observed[destination]['camera_id']
    if source not in ('table1','table2','sink') or dest not in ('table1','table2','cart','sink'):
        raise ValueError('No validated station policy for the observed camera')
    kinds={CATALOG[p][2] for p in picks}
    if kinds=={'can'} and len(picks)==1 and CATALOG[destination][2]=='container':operation=1
    elif kinds=={'fruit'} and picks==['apple','orange','lime'] and destination=='sink_basket':operation=2
    else:raise ValueError('No existing grasp/place capability for this object combination')
    return dict(step_id=str(index),instruction=instruction,operation=operation,pick_object_ids=picks,
                place_object_id=destination,source_station_id=source,destination_station_id=dest)

def execution_policy(steps):
    if not 1<=len(steps)<=8:raise ValueError('One to eight steps are required')
    for step in steps:
        picks=step['pick_object_ids'];destination=step['place_object_id']
        if not picks or len(set(picks))!=len(picks) or any(p not in CATALOG for p in [*picks,destination]):
            raise ValueError('Invalid semantic object identities')
        if step['source_station_id'] not in ('table1','table2','sink') or step['destination_station_id'] not in ('table1','table2','cart','sink'):
            raise ValueError('Unknown station')
        if step['operation']==1:
            if len(picks)!=1 or CATALOG[picks[0]][2]!='can' or CATALOG[destination][2]!='container' or step['source_station_id'] not in ('table1','table2'):
                raise ValueError('Invalid can transfer capability')
        elif step['operation']==2:
            if picks!=['apple','orange','lime'] or destination!='sink_basket' or step['source_station_id']!='sink' or step['destination_station_id']!='sink':
                raise ValueError('Invalid fruit collection capability')
        else:raise ValueError('Unknown operation')
    pairs=[(tuple(s['pick_object_ids']),s['place_object_id']) for s in steps]
    stations=[(s['source_station_id'],s['destination_station_id']) for s in steps]
    if pairs==[(('red_can',),'pink_box'),(('blue_can',),'yellow_box')] and stations==[('table1','table2'),('table2','table1')]:return 'two_table_continuous'
    if pairs==[(('red_can',),'cart_left_bin'),(('apple','orange','lime'),'sink_basket')] and stations==[('table1','cart'),('sink','sink')]:return 'cart_sink_continuous'
    if len(steps)==1 and steps[0]['operation']==1:return 'can_transfer'
    raise ValueError('No validated continuous handoff composition for this task order')

def make_plan(steps,configuration_id):
    if not configuration_id:raise ValueError('Common control configuration identity is required')
    payload=dict(configuration_id=configuration_id,execution_policy=execution_policy(steps),steps=steps)
    payload['plan_id']=sha256(json.dumps(payload,sort_keys=True,ensure_ascii=False).encode()).hexdigest()
    return payload

def validate_plan(plan,configuration_id):
    expected=make_plan(plan['steps'],configuration_id)
    if plan!=expected:raise ValueError('Plan identity, policy or common configuration differs')
    return expected
