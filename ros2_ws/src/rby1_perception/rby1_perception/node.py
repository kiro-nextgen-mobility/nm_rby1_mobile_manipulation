"""Publish typed table1 observations and freeze a checked camera-only target pair."""

from collections import Counter, deque
from copy import deepcopy
from hashlib import sha256
import json
import math
from pathlib import Path
from threading import Event, Lock, Thread
import time
from types import SimpleNamespace

import numpy as np
import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from scipy.spatial.transform import Rotation

from builtin_interfaces.msg import Time
from rby1_interfaces.msg import ObjectObservation, ObservationBatch, SourceStamp
from rby1_interfaces.srv import FreezeTargets, QuerySemantic

from .backend.freeze_topdown_candidate import build
from .backend.two_camera_detection import run
from .clock_backend.sim_json import source_clock_bounds


def stamp(seconds):
    sec, nsec = divmod(round(float(seconds) * 1e9), 1_000_000_000)
    return Time(sec=sec, nanosec=nsec)


def source_stamp(meta):
    session = meta['session']
    key = meta['frame_key']
    wall = float(meta['source_system_time_s'])
    if not session or not math.isfinite(wall) or wall <= 0 or len(key) != 2 or key[0] < 0 or key[1] <= 0:
        raise ValueError('Invalid original camera source metadata')
    source = SourceStamp(session_id=session, sequence=int(key[0]), source_wall_time=stamp(wall),
                         clock_domain='3090ti_capture_wall')
    sim = meta.get('capture_sim_time_s')
    if sim is not None and math.isfinite(sim) and sim >= 0:
        source.simulation_time = stamp(sim)
        source.simulation_time_valid = True
    return source


def set_pose(msg, xyz, rotation=None):
    position = msg.pose.pose.position
    position.x, position.y, position.z = map(float, xyz)
    orientation = msg.pose.pose.orientation
    if rotation is None:
        orientation.w = 1.
    else:
        orientation.x, orientation.y, orientation.z, orientation.w = map(
            float, Rotation.from_matrix(rotation).as_quat())


def observation(hit, source, header, unique):
    label = hit['label']
    can = label.endswith(' can')
    geometry = hit.get('cylinder_geometry' if can else 'container_geometry', {})
    confidence = hit.get('confidence')
    msg = ObjectObservation(object_id=label.replace(' ', '_') if unique else '',
                            label=label, camera_id='table1', source=source,
                            confidence=float(confidence) if confidence is not None else math.nan)
    msg.pose.header = header
    msg.geometry_schema = 'rby1/cylinder/v1' if can else 'rby1/open_rim/v1'
    msg.dimensions_m.x = msg.dimensions_m.y = msg.dimensions_m.z = math.nan
    payload = dict(hit, orientation_valid=False, dimension_semantics='unavailable')
    if geometry.get('ok'):
        xyz = geometry['center_world_m' if can else 'position_world_m']
        if len(xyz) != 3 or not all(map(math.isfinite, xyz)):
            raise ValueError('Invalid fitted world position')
        msg.pose_valid = True
        set_pose(msg, xyz)
        if can:
            msg.dimensions_m.x = float(geometry['observed_length_m'])
            msg.dimensions_m.y = msg.dimensions_m.z = 2. * float(geometry['radius_m'])
            payload['dimension_semantics'] = 'observed_length_and_fitted_diameter'
        else:
            msg.dimensions_m.x, msg.dimensions_m.y = map(float, geometry['outer_rim_size_m'])
            payload['dimension_semantics'] = 'outer_rim_lengths_height_unavailable'
    msg.geometry_json = json.dumps(payload, ensure_ascii=False, allow_nan=False)
    return msg


class Perception(Node):
    def __init__(self):
        super().__init__('rby1_perception')

        def parameter(name, default):
            return self.declare_parameter(name, default, ParameterDescriptor(read_only=True)).value

        runtime = Path(parameter('runtime_dir', ''))
        model = Path(parameter('model_dir', ''))
        self.calibration = Path(parameter('source_clock_calibration', ''))
        if not all(p.is_absolute() for p in (runtime, model, self.calibration)):
            raise ValueError('Set absolute runtime_dir, model_dir and source_clock_calibration')
        if not all((model/f).is_file() for f in ('yoloe-11s-seg.pt', 'mobileclip_blt.ts')):
            raise FileNotFoundError('The existing YOLOE and MobileCLIP weights are required')
        self.runtime = runtime
        self.runtime.mkdir(parents=True, exist_ok=True)
        self.queries = dict(pick=parameter('pick_label', 'red can'),
                            place=parameter('place_label', 'yellow box'))
        if self.queries['pick'] not in ('red can', 'blue can') or self.queries['place'] not in ('yellow box', 'pink box'):
            raise ValueError('This detector accepts the existing can and open-box labels')
        device = parameter('device', 'cpu')
        updates = parameter('max_updates', 0)
        if updates < 0:
            raise ValueError('max_updates must be non-negative')
        weight_sha = sha256((model/'yoloe-11s-seg.pt').read_bytes()).hexdigest()
        self.configuration_id = sha256(json.dumps(
            dict(queries=self.queries, confidence=.15, camera='table1', device=device, yoloe_sha256=weight_sha),
            sort_keys=True).encode()).hexdigest()
        self.latest = deque(maxlen=10)
        self.frozen = {}
        self.lock = Lock()
        self.stop = Event()
        self.error = None
        self.publisher = self.create_publisher(ObservationBatch, '/rby1/perception/observations', 10)
        self.query = self.create_client(QuerySemantic, '/rby1/semantic/query', callback_group=ReentrantCallbackGroup())
        self.create_service(FreezeTargets, '/rby1/perception/freeze_targets', self.freeze)
        args = SimpleNamespace(output=runtime/f'frames-{time.time_ns()}', ros_table1=True,
                               semantic_db=False, no_debug_images=True, include_box_context=False,
                               max_updates=updates, device=device, confidence=.15, command='')
        self.worker = Thread(target=self.detect, args=(args, model), daemon=True)
        self.worker.start()

    def detect(self, args, model):
        try:
            run(args, model_dir=model, queries=self.queries, on_observation=self.observe,
                stop_requested=self.stop.is_set)
        except Exception as exc:
            self.error = str(exc)
            self.get_logger().error(self.error)

    def observe(self, record, meta):
        source = source_stamp(meta)
        batch = ObservationBatch(camera_id='table1', source=source)
        identity = [source.session_id, 'table1', meta['frame_key']]
        batch.observation_id = sha256(json.dumps(identity).encode()).hexdigest()
        batch.header.frame_id = 'world'
        batch.header.stamp = self.get_clock().now().to_msg()
        detections = record['cameras'][0]['detections']
        counts = Counter(hit['label'] for hit in detections if
                         hit.get('cylinder_geometry' if hit['label'].endswith(' can') else 'container_geometry', {}).get('ok'))
        batch.objects = [observation(hit, source, batch.header, counts[hit['label']]==1) for hit in detections]
        with self.lock:
            if self.latest:
                previous = self.latest[-1][1].source
                if previous.session_id != source.session_id:
                    self.latest.clear()
                else:
                    prior, current = previous.source_wall_time, source.source_wall_time
                    if (current.sec, current.nanosec) <= (prior.sec, prior.nanosec):
                        return False
            self.latest.append((record, batch, meta['received_monotonic_s']))
        self.publisher.publish(batch)

    def check_freshness(self, batch, received, limit):
        wall, mono = time.time(), time.monotonic()
        if not 0. <= mono-received <= limit:
            return 'STALE_SENSOR', 'No sufficiently recent RGB-D reception'
        try:
            lower, upper = source_clock_bounds(json.loads(self.calibration.read_text()), wall, mono)
            source = batch.source.source_wall_time
            age = wall - (source.sec + source.nanosec * 1e-9)
            if age + upper < 0:
                raise ValueError('Camera source time is ahead of the calibrated clock bounds')
            if age + upper > limit:
                return 'STALE_SENSOR', 'Original camera timestamp exceeds requested maximum age'
        except (OSError, KeyError, ValueError, TypeError) as exc:
            return 'CLOCK_UNCERTAIN', str(exc)
        return '', ''

    def query_latest(self, ids):
        if not self.query.service_is_ready():
            return None
        pending = self.query.call_async(QuerySemantic.Request(object_ids=list(ids), frame_id='world'))
        complete = Event()
        pending.add_done_callback(lambda _: complete.set())
        if not complete.wait(.75):
            self.query.remove_pending_request(pending)
            return None
        return pending.result()

    def freeze(self, request, response):
        def fail(code, message):
            response.error_code, response.message = code, message
            return response

        ids = (request.pick_object_id, request.place_object_id)
        limit = request.max_observation_age_s
        if not request.task_id or not math.isfinite(limit) or limit <= 0 or ids != tuple(
                self.queries[role].replace(' ', '_') for role in ('pick', 'place')):
            return fail('INVALID_GOAL', 'Provide task ID, the configured pick/place IDs and a positive maximum age')
        if request.task_id in self.frozen:
            original_limit, targets = self.frozen[request.task_id]
            if limit != original_limit:
                return fail('INVALID_GOAL', 'Task ID already used with a different age limit')
            response.targets = targets
            response.success = True
            return response
        requested_limit = limit
        with self.lock:
            window = list(self.latest)
        if len(window) < 10:
            return fail('NOT_READY', self.error or 'Ten distinct source frames are required')
        rows = [record for record, _, _ in window]
        _, batch, received = window[-1]
        limit = min(limit, 10.)
        code, reason = self.check_freshness(batch, received, limit)
        if code:
            return fail(code, reason)
        try:
            for row in rows:
                for role, key in (('pick', 'cylinder_geometry'), ('place', 'container_geometry')):
                    if sum(hit.get(key, {}).get('ok', False) for hit in row['matches'][role]) > 1:
                        raise ValueError(f'Ambiguous {role} target in observation window')
            candidate = build(rows)
            observations = {item.object_id:item for item in batch.objects if item.pose_valid}
            pick, place = (deepcopy(observations[key]) for key in ids)
        except (ValueError, KeyError) as exc:
            return fail('NOT_READY', str(exc))
        result = self.query_latest(ids)
        if result is None or not result.success:
            return fail('NOT_READY', 'Semantic DB has no matching current pair')
        by_id = {obj.object_id:obj for obj in result.objects}
        if any(key not in by_id or by_id[key].source != batch.source for key in ids):
            return fail('STALE_SENSOR', 'Semantic DB source differs from the frozen camera frame')
        grasp = np.asarray(candidate['grasp_pose_world'])
        for item, point in ((by_id[ids[0]], grasp[:3,3]), (by_id[ids[1]], (
                place.pose.pose.position.x, place.pose.pose.position.y, place.pose.pose.position.z))):
            pos = item.pose.pose.position
            if not item.pose_valid or np.linalg.norm(np.asarray(point)-[pos.x,pos.y,pos.z]) > .005:
                return fail('NOT_READY', 'Frozen geometry disagrees with Semantic DB')
        code, reason = self.check_freshness(batch, received, limit)
        if code:
            return fail(code, reason)
        set_pose(pick, grasp[:3,3], grasp[:3,:3])
        pick.geometry_json = json.dumps(dict(json.loads(pick.geometry_json), orientation_valid=True,
                                             frozen_candidate=candidate), allow_nan=False)
        response.targets.frozen_target_id = candidate['id']
        response.targets.task_id = request.task_id
        response.targets.pick, response.targets.place = pick, place
        response.targets.frozen_at = self.get_clock().now().to_msg()
        response.targets.configuration_id = self.configuration_id
        self.frozen[request.task_id] = requested_limit, response.targets
        response.success = True
        return response


def main():
    rclpy.init()
    node = Perception()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.stop.set()
        node.worker.join()
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()
