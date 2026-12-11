"""Store qualified camera observations in the existing SemanticMapDB schema."""

from collections import Counter
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import sqlite3
import tempfile

from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Time
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rby1_interfaces.msg import ObjectObservation, ObservationBatch, SourceStamp
from rby1_interfaces.srv import QuerySemantic

from .backend.semantic_db import SemanticMapDB


LABELS = {'red can', 'blue can', 'pink box', 'yellow box','left cart trash bin','sink basket','apple','orange','lime'}
OBJECT_IDS={'left cart trash bin':'cart_left_bin','sink basket':'sink_basket'}
ALIASES={'left cart trash bin':['cart left bin','cart trash bin','trash bin','trash can',
         'left trash can of cleaning cart','left trash bin of cleaning cart','left trash can on cleaning cart','left trash bin on cleaning cart'],
         'sink basket':['basket in sink','basket inside sink','basket in the sink']}

def fitted_geometry(payload):
    if 'cylinder_geometry' in payload:return payload['cylinder_geometry'],'center_world_m'
    if 'fruit_geometry' in payload:return payload['fruit_geometry'],'center_world_m'
    if payload.get('label')=='left cart trash bin':return payload,'position_world_m'
    return payload.get('container_geometry',{}),'position_world_m'


def time_value(value):
    return dict(sec=value.sec, nanosec=value.nanosec)


def source_value(value):
    return dict(session_id=value.session_id, sequence=value.sequence, clock_domain=value.clock_domain,
                source_wall_time=time_value(value.source_wall_time),
                simulation_time=time_value(value.simulation_time),
                simulation_time_valid=value.simulation_time_valid)


def finite_or_none(value):
    return value if math.isfinite(value) else None


def output_number(value):
    return math.nan if value is None else float(value)


def object_message(item):
    payload = item['observation']
    label = item['canonical_name']
    can = label.endswith(' can')
    geometry,_ = fitted_geometry(payload)
    saved = payload.get('ros_observation', {})
    src = dict(saved.get('source', {}))
    if src:
        src['source_wall_time'] = Time(**src['source_wall_time'])
        src['simulation_time'] = Time(**src['simulation_time'])
    msg = ObjectObservation(object_id=item['object_id'], label=label, camera_id=item['source_sensor'],
                            source=SourceStamp(**src), pose_valid=bool(geometry.get('ok')),
                            confidence=output_number(payload.get('confidence')),
                            geometry_schema=saved.get('geometry_schema', 'rby1/cylinder/v1' if can else 'rby1/open_rim/v1'),
                            geometry_json=json.dumps({k:v for k,v in payload.items() if k != 'ros_observation'},
                                                     ensure_ascii=False, allow_nan=False))
    msg.pose.header.frame_id = item['frame_id']
    if 'header_stamp' in saved:
        msg.pose.header.stamp = Time(**saved['header_stamp'])
    msg.pose.pose.position.x, msg.pose.pose.position.y, msg.pose.pose.position.z = (
        float(item[k]) for k in ('object_x', 'object_y', 'object_z'))
    orientation = saved.get('orientation', [0., 0., 0., 1.])
    (msg.pose.pose.orientation.x, msg.pose.pose.orientation.y,
     msg.pose.pose.orientation.z, msg.pose.pose.orientation.w) = map(float, orientation)
    dimensions = saved.get('dimensions_m', [None, None, None])
    msg.dimensions_m.x, msg.dimensions_m.y, msg.dimensions_m.z = map(output_number, dimensions)
    return msg


class SemanticMemory(Node):
    def __init__(self):
        super().__init__('rby1_semantic_memory')
        runtime = Path(self.declare_parameter('runtime_dir', '').value)
        if not runtime.is_absolute():
            raise ValueError('Set an absolute runtime_dir')
        runtime.mkdir(parents=True, exist_ok=True)
        db = self.declare_parameter('database_path', str(runtime/'semantic_map.sqlite3')).value
        if not Path(db).is_absolute():
            raise ValueError('Set an absolute database_path')
        share = Path(get_package_share_directory('rby1_semantic_memory'))
        self.stations = json.loads((share/'config/base_navigation.json').read_text())['stations']
        self.stations.update(cart=dict(work_pose=[4.64,.04,-math.pi/2]),sink=dict(work_pose=[6.75,-2.81,-math.pi/2]))
        self.runtime = runtime
        self.db = SemanticMapDB(db)
        self.create_subscription(ObservationBatch, '/rby1/perception/observations', self.ingest, 10)
        self.create_service(QuerySemantic, '/rby1/semantic/query', self.query)

    def ingest(self, batch):
        if batch.camera_id not in self.stations or batch.header.frame_id != 'world' or not batch.source.session_id:
            return
        counts = Counter(o.label for o in batch.objects if o.pose_valid)
        try:
            items = [self.seed_item(o, batch) for o in batch.objects if o.pose_valid and
                     counts[o.label] == 1 and o.label in LABELS]
            items = [item for item in items if item is not None]
            if not items:
                return
            with tempfile.NamedTemporaryFile('w', suffix='.json', dir=self.runtime) as seed:
                json.dump(dict(frame_id='world', objects=items), seed, ensure_ascii=False, allow_nan=False)
                seed.flush()
                self.db.load_seed(seed.name)
        except (ValueError, TypeError, KeyError, OSError, sqlite3.Error) as exc:
            self.get_logger().error(f'Camera observation not stored: {exc}')

    def seed_item(self, obs, batch):
        label = obs.label
        object_id = OBJECT_IDS.get(label,label.replace(' ', '_'))
        if (obs.object_id != object_id or obs.camera_id != batch.camera_id or
                obs.pose.header.frame_id != 'world' or obs.source != batch.source):
            raise ValueError('Observation identity or world frame mismatch')
        payload = json.loads(obs.geometry_json)
        can = label.endswith(' can')
        geometry,point_key = fitted_geometry(payload)
        point = geometry.get(point_key, ())
        pose = obs.pose.pose.position
        if (not geometry.get('ok') or len(point) != 3 or not all(map(math.isfinite, point))
                or list(point) != [pose.x, pose.y, pose.z]):
            raise ValueError('Observation does not contain a qualified camera fit')
        source = source_value(obs.source)
        wall = source['source_wall_time']
        if wall['sec'] <= 0:
            raise ValueError('Invalid original camera time')
        existing = self.db.find(object_id)
        if existing is not None:
            prior = existing['observation'].get('ros_observation', {}).get('source', {}).get('source_wall_time')
            if prior and (wall['sec'], wall['nanosec']) <= (prior['sec'], prior['nanosec']):
                return None
            if not prior and existing.get('updated_at'):
                previous = datetime.fromisoformat(existing['updated_at'])
                if previous.tzinfo is None:
                    previous = previous.replace(tzinfo=timezone.utc)
                if previous.timestamp() > wall['sec'] + wall['nanosec'] * 1e-9:
                    return None
        orientation = obs.pose.pose.orientation
        dimensions = obs.dimensions_m
        payload.update(camera_id=batch.camera_id, observation_id=batch.observation_id,
                       position_source='fixed_camera_rgbd_geometry',
                       approach_pose_source='validated_station_configuration',
                       uses_simulator_object_poses=False, confidence=finite_or_none(obs.confidence),
                       ros_observation=dict(source=source, header_stamp=time_value(obs.pose.header.stamp),
                           geometry_schema=obs.geometry_schema,
                           orientation=[orientation.x, orientation.y, orientation.z, orientation.w],
                           dimensions_m=[finite_or_none(v) for v in (dimensions.x, dimensions.y, dimensions.z)]))
        fruit=label in ('apple','orange','lime')
        return dict(object_id=object_id, canonical_name=label, aliases=[label,*ALIASES.get(label,[])],
                    semantic_class='can' if can else 'fruit' if fruit else 'box' if label.endswith(' box') else 'container', capabilities=['pick' if can or fruit else 'place'],
                    zone=batch.camera_id, source_sensor=batch.camera_id, status='AVAILABLE',
                    object_pose=dict(zip(('x', 'y', 'z'), point)),
                    approach_pose=dict(zip(('x', 'y', 'yaw'), self.stations[batch.camera_id]['work_pose'])),
                    approach_clearance_m=.33, observation=payload,
                    location_reference='camera:'+batch.camera_id,
                    updated_at=datetime.fromtimestamp(wall['sec']+wall['nanosec']*1e-9, timezone.utc).isoformat())

    def query(self, request, response):
        if request.frame_id not in ('', 'world'):
            response.error_code = 'INVALID_GOAL'
            response.message = 'Only the stored world frame is supported'
            return response
        try:
            ids = set(request.object_ids)
            labels = set(request.labels)
            selected_ids = set(ids)
            for label in labels:
                item = self.db.find(label)
                if item is None:
                    response.error_code = 'NOT_READY'
                    response.message = f'No object for label {label!r}'
                    return response
                selected_ids.add(item['object_id'])
            items = {item['object_id']:item for item in self.db.list_objects() if item is not None}
            if any(key not in items or items[key]['frame_id'] != 'world' for key in selected_ids):
                response.error_code = 'NOT_READY'
                response.message = 'Requested object is not in the world-frame DB'
                return response
            if not selected_ids:
                selected_ids = {key for key,item in items.items() if item['frame_id']=='world'}
            response.objects = [object_message(items[key]) for key in sorted(selected_ids)]
            response.success = True
        except (sqlite3.Error, ValueError, TypeError, KeyError) as exc:
            response.error_code = 'NOT_READY'
            response.message = str(exc)
        return response


def main():
    rclpy.init()
    node = SemanticMemory()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.db.close()
        node.destroy_node()
        rclpy.try_shutdown()
