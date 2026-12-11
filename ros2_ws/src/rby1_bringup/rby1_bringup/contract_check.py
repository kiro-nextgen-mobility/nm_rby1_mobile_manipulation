"""Static deployment contract inspection; does not contact or move a robot."""
import argparse
import json
from pathlib import Path
from ament_index_python.packages import get_package_share_directory


def validate(contract):
    modules={m['package'] for m in contract['modules']}
    names=set()
    for e in contract['endpoints']:
        if e['name'] in names:raise ValueError('Duplicate endpoint: '+e['name'])
        names.add(e['name'])
        if e['owner'] not in modules:raise ValueError('Unknown owner: '+e['owner'])
        if e['kind'] not in ('topic','service','action'):raise ValueError('Unknown endpoint kind')
        category={'topic':'msg','service':'srv','action':'action'}[e['kind']]
        if '/'+category+'/' not in e['type']:raise ValueError('Endpoint kind/type mismatch: '+e['name'])
        if e['kind']=='topic' and not e.get('qos'):raise ValueError('Topic QoS missing: '+e['name'])
    return len(names)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--contract',type=Path)
    a=p.parse_args()
    path=a.contract or Path(get_package_share_directory('rby1_bringup'))/'config/module_contract.json'
    c=json.loads(path.read_text());count=validate(c)
    print(json.dumps({'contract':str(path),'version':c['version'],'declared_endpoints':count,
        'status':'static contract only; NOT running server discovery',
        'modules':[{k:m[k] for k in ('package','host','status')} for m in c['modules']]},indent=2))


if __name__=='__main__':main()
