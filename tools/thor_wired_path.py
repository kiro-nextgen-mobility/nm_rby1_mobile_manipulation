"""Fail-closed network checks for the verified Thor simulator connection."""

from ipaddress import IPv4Address, IPv6Address
import json
import os
from pathlib import Path
import re
import subprocess
import time

from tools.context import PROJECT_ROOT
from rby1_mobile_manipulation.runtime import atomic_json


INTERFACE = os.environ.get('RBY1_THOR_INTERFACE', 'enP2p1s0')
DDS_PEER = os.environ.get('RBY1_THOR_DDS_PEER', '')
SDK_ADDRESS = os.environ.get('RBY1_SDK_ADDRESS', '')
DDS_PROFILE = Path(os.environ.get(
    'RBY1_THOR_DDS_PROFILE',
    PROJECT_ROOT / 'ros2_ws/src/rby1_mobile_manipulation/config/thor_wired_cyclonedds.xml',
)).expanduser().resolve()


def wired_ros_environment():
    env = os.environ.copy()
    try:
        domain_id = int(env.get('RBY1_THOR_ROS_DOMAIN_ID', '1'))
    except ValueError as exc:
        raise ValueError('RBY1_THOR_ROS_DOMAIN_ID must be an integer from 0 to 232') from exc
    if not 0 <= domain_id <= 232:
        raise ValueError('RBY1_THOR_ROS_DOMAIN_ID must be an integer from 0 to 232')
    for key in ('ROS_DISCOVERY_SERVER', 'ROS_STATIC_PEERS', 'ROS_AUTOMATIC_DISCOVERY_RANGE'):
        env.pop(key, None)
    env.update(ROS_DOMAIN_ID=str(domain_id), ROS_LOCALHOST_ONLY='0', RMW_IMPLEMENTATION='rmw_cyclonedds_cpp',
               CYCLONEDDS_URI=DDS_PROFILE.as_uri())
    return env


def check_wired_path(log_path, address, *, require_sdk_socket=False):
    report = dict(passed=False, interface=INTERFACE, sdk_address=address, dds_peer=DDS_PEER,
                  dds_profile=str(DDS_PROFILE), checked_wall_time_unix=time.time())
    try:
        missing = [name for name, value in (
            ('RBY1_THOR_DDS_PEER', DDS_PEER), ('RBY1_SDK_ADDRESS', SDK_ADDRESS)) if not value]
        if missing:
            raise RuntimeError('Configure '+', '.join(missing)+' in the local Thor environment before execution')
        if address != SDK_ADDRESS:
            raise RuntimeError(f'Thor requires wired SDK address {SDK_ADDRESS}, got {address!r}')
        match = re.fullmatch(r'\[([^%\]]+)%([^\]]+)\]:([0-9]{1,5})', address)
        if match is None or match[2] != INTERFACE:
            raise RuntimeError(f'Thor SDK address must be scoped to {INTERFACE}')
        sdk_peer = IPv6Address(match[1])
        sdk_port = int(match[3])
        if not sdk_peer.is_link_local or not 1 <= sdk_port <= 65535:
            raise RuntimeError('Thor SDK address requires link-local IPv6 and a valid TCP port')
        dds_peer = IPv4Address(DDS_PEER)
        for name, args in (
            ('link', ['ip', '-j', 'link', 'show', 'dev', INTERFACE]),
            ('dds_route', ['ip', '-4', '-j', 'route', 'get', str(dds_peer), 'ipproto', 'udp']),
            ('sdk_route', ['ip', '-6', '-j', 'route', 'get', str(sdk_peer), 'oif', INTERFACE]),
        ):
            report[name], = json.loads(subprocess.check_output(args, text=True, timeout=3))
        if 'LOWER_UP' not in report['link']['flags']:
            raise RuntimeError(f'Thor wired link {INTERFACE} has no carrier')
        for name in ('dds_route', 'sdk_route'):
            route = report[name]
            if route['dev'] != INTERFACE or route.get('gateway'):
                raise RuntimeError(f'{name} must use the direct wired link, got {route}')
        if require_sdk_socket:
            rows = subprocess.check_output(['ss', '-6Htnp', f'( dport = :{sdk_port} )'],
                                           text=True, timeout=3).splitlines()
            owner = re.compile(rf'\bpid={os.getpid()},')
            expected_peers = {
                f'[{sdk_peer}]:{sdk_port}',
                f'[{sdk_peer}%{INTERFACE}]:{sdk_port}',
                f'[{sdk_peer}]%{INTERFACE}:{sdk_port}',
            }
            local_scope = re.compile(rf'%{re.escape(INTERFACE)}\]?:[0-9]+$')
            report['sdk_sockets'] = [row for row in rows if owner.search(row)]
            sockets = [row.split() for row in report['sdk_sockets']]
            if not any(len(row) >= 5 and row[0] == 'ESTAB' and row[4] in expected_peers
                       and local_scope.search(row[3]) for row in sockets):
                raise RuntimeError(f'No established scoped SDK TCP socket on {INTERFACE}')
        report['passed'] = True
    except (OSError, ValueError, RuntimeError, subprocess.SubprocessError) as exc:
        report['error'] = str(exc)
        raise
    finally:
        atomic_json(log_path, report)
