"""ROS service boundary around the established four camera perception modules."""
from copy import deepcopy
from hashlib import sha256
import json,math,os,subprocess,sys,time
from pathlib import Path
from threading import Lock,Thread
from uuid import uuid4
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor,ExternalShutdownException
from rclpy.node import Node
from rby1_interfaces.msg import ObservationBatch,ObjectObservation
from rby1_interfaces.srv import CaptureScene,FreezeTargets,QuerySemantic
from .node import source_stamp,observation,set_pose
from rby1_mobile_manipulation.adapters.sim_json import source_clock_bounds

LABEL_IDS={'left cart trash bin':'cart_left_bin','sink basket':'sink_basket'}
SUPPORTED={'red can','blue can','yellow box','pink box','left cart trash bin','sink basket','apple','orange','lime'}

def geometry(hit):
    if 'cylinder_geometry' in hit:return hit['cylinder_geometry'],'center_world_m','rby1/cylinder/v1'
    if 'fruit_geometry' in hit:return hit['fruit_geometry'],'center_world_m','rby1/fruit_sphere/v1'
    if hit.get('label')=='left cart trash bin':return hit,'position_world_m','rby1/cart_cavity/v1'
    return hit.get('container_geometry',{}),'position_world_m','rby1/open_rim/v1'

def qualified_observation(hit,source,header,camera):
    if hit.get('label') not in SUPPORTED:return None
    g,point_key,schema=geometry(hit)
    if not g.get('ok'):return None
    payload=dict(hit,orientation_valid=False)
    msg=ObjectObservation(object_id=LABEL_IDS.get(hit['label'],hit['label'].replace(' ','_')),
      label=hit['label'],camera_id=camera,pose_valid=True,source=source,geometry_schema=schema,
      confidence=float(hit['confidence']) if hit.get('confidence') is not None else math.nan,
      geometry_json=json.dumps(payload,ensure_ascii=False,allow_nan=False))
    msg.pose.header=header;set_pose(msg,g[point_key])
    msg.dimensions_m.x=msg.dimensions_m.y=msg.dimensions_m.z=math.nan
    if 'cylinder_geometry' in hit:
        msg.dimensions_m.x=float(g['observed_length_m']);msg.dimensions_m.y=msg.dimensions_m.z=2*float(g['radius_m'])
    elif 'radius_m' in g:msg.dimensions_m.x=msg.dimensions_m.y=msg.dimensions_m.z=2*float(g['radius_m'])
    elif 'outer_rim_size_m' in g:msg.dimensions_m.x,msg.dimensions_m.y=map(float,g['outer_rim_size_m'])
    return msg

class CaptureServer(Node):
    def __init__(self):
        super().__init__('rby1_perception_capture')
        self.root=Path(self.declare_parameter('project_root','').value)
        self.runtime=Path(self.declare_parameter('runtime_dir','').value)
        self.calibration=Path(self.declare_parameter('source_clock_calibration','').value)
        if not all(p.is_absolute() for p in (self.root,self.runtime,self.calibration)):
            raise ValueError('Absolute backend, runtime and source clock paths are required')
        self.runtime.mkdir(parents=True,exist_ok=True);self.lock=Lock();self.cache={};self.latest={};self.frozen={};self.children=[]
        self.publisher=self.create_publisher(ObservationBatch,'/rby1/perception/observations',10)
        self.group=ReentrantCallbackGroup()
        self.query=self.create_client(QuerySemantic,'/rby1/semantic/query',callback_group=self.group)
        self.create_service(CaptureScene,'/rby1/perception/capture_scene',self.capture,callback_group=self.group)
        self.create_service(FreezeTargets,'/rby1/perception/freeze_targets',self.freeze,callback_group=self.group)

    def fresh(self,meta,limit):
        wall,mono=time.time(),time.monotonic()
        lower,upper=source_clock_bounds(json.loads(self.calibration.read_text()),wall,mono)
        age=wall-float(meta['source_system_time_s'])
        if not 0<=age+upper<=limit:raise ValueError('Original capture timestamp outside maximum age')

    def batches(self,manifest,directory):
        hits={}
        if 'tables' in manifest['artifacts']:
            rows=[json.loads(s) for s in (directory/manifest['artifacts']['tables']).read_text().splitlines()]
            for camera in rows[-1]['cameras']:hits[camera['camera_id']]=camera['detections']
        if 'cart' in manifest['artifacts']:
            g=json.loads((directory/manifest['artifacts']['cart']).read_text());hits['cart']=[g]
        if 'sink' in manifest['artifacts']:
            g=json.loads((directory/manifest['artifacts']['sink']).read_text());hits['sink']=list(g['objects'].values())
        batches=[]
        for camera,values in hits.items():
            meta=manifest['metadata'][camera];source=source_stamp(meta)
            batch=ObservationBatch(camera_id=camera,source=source,observation_id=sha256(json.dumps([camera,meta['session'],meta['frame_key']]).encode()).hexdigest())
            batch.header.frame_id='world';batch.header.stamp=self.get_clock().now().to_msg()
            objects=[qualified_observation(hit,source,batch.header,camera) for hit in values]
            counts={o.object_id:sum(x is not None and x.object_id==o.object_id for x in objects) for o in objects if o}
            batch.objects=[o for o in objects if o is not None and counts[o.object_id]==1]
            batches.append(batch)
        return batches

    def capture(self,req,res):
        payload=dict(camera_ids=list(req.camera_ids),pick_label=req.pick_label,place_label=req.place_label,
                     min_frames=int(req.min_frames),max_observation_age_s=req.max_observation_age_s)
        digest=sha256(json.dumps(payload,sort_keys=True).encode()).hexdigest()
        if (not req.request_id or not payload['camera_ids'] or len(set(payload['camera_ids']))!=len(payload['camera_ids'])
            or any(c not in ('table1','table2','cart','sink') for c in payload['camera_ids'])
            or not 6<=req.min_frames<=10 or not 0<req.max_observation_age_s<=10):
            res.error_code='INVALID_GOAL';res.message='Invalid capture request';return res
        if not self.lock.acquire(blocking=False):
            res.error_code='NOT_READY';res.message='Perception capture is busy';return res
        try:
            if req.request_id in self.cache:
                old_digest,old=self.cache[req.request_id]
                if digest!=old_digest:raise ValueError('Capture ID reused with different content')
                return deepcopy(old)
            directory=self.runtime/uuid4().hex;request_file=directory.with_suffix('.request.json')
            request_file.write_text(json.dumps(payload))
            with directory.with_suffix('.log').open('w') as log:
                child=subprocess.Popen([sys.executable,'-m','tools.capture_scene_backend',str(request_file),str(directory)],
                  cwd=self.root,env=os.environ.copy(),stdout=log,stderr=subprocess.STDOUT)
                self.children.append(child);deadline=time.monotonic()+120.
                while not (directory/'capture.json').is_file():
                    if child.poll() is not None:
                        # The child may publish and exit between the loop's
                        # file check and poll(). Recheck the atomic result.
                        if (directory/'capture.json').is_file():break
                        raise RuntimeError('Perception backend exited before publishing its immutable capture')
                    if time.monotonic()>deadline:
                        child.kill();child.wait();raise RuntimeError('Perception capture timed out')
                    time.sleep(.02)
                # Camera readers and JSON writes are finished at this atomic
                # boundary. Torch process teardown is not target acquisition.
                Thread(target=child.wait,daemon=True).start()
            path=directory/'capture.json';manifest=json.loads(path.read_text())
            for meta in manifest['metadata'].values():self.fresh(meta,req.max_observation_age_s)
            batches=self.batches(manifest,directory)
            for batch in batches:
                self.publisher.publish(batch)
                for obj in batch.objects:self.latest[obj.object_id]=(obj,manifest,directory)
            # The caller must be able to read back the same camera source from memory.
            deadline=time.monotonic()+2.
            while time.monotonic()<deadline:
                if self.query.service_is_ready():
                    future=self.query.call_async(QuerySemantic.Request(object_ids=[o.object_id for b in batches for o in b.objects],frame_id='world'))
                    while not future.done() and time.monotonic()<deadline:time.sleep(.01)
                    if future.done() and future.result().success:
                        by_id={o.object_id:o for o in future.result().objects}
                        if all(o.object_id in by_id and by_id[o.object_id].source==o.source for b in batches for o in b.objects):break
                    if not future.done():self.query.remove_pending_request(future)
                time.sleep(.02)
            else:raise RuntimeError('Semantic DB did not confirm the same camera source')
            res.success=True;res.observation_id=sha256(path.read_bytes()).hexdigest()
            res.artifact_uri=path.as_uri();res.artifact_sha256=res.observation_id;res.observations=batches
            self.cache[req.request_id]=(digest,deepcopy(res));return res
        except Exception as exc:
            res.error_code='STALE_SENSOR' if 'timestamp' in str(exc) else 'NOT_READY';res.message=str(exc);return res
        finally:self.lock.release()

    def freeze(self,req,res):
        key=(req.pick_object_id,req.place_object_id,req.max_observation_age_s)
        if not req.task_id or not 0<req.max_observation_age_s<=10:
            res.error_code='INVALID_GOAL';return res
        with self.lock:
            if req.task_id in self.frozen:
                old,targets=self.frozen[req.task_id]
                if key!=old:res.error_code='INVALID_GOAL';return res
                res.success=True;res.targets=deepcopy(targets);return res
            try:
                pick,manifest,directory=self.latest[req.pick_object_id]
                place,pmanifest,_=self.latest[req.place_object_id]
                for obj,m in ((pick,manifest),(place,pmanifest)):self.fresh(m['metadata'][obj.camera_id],req.max_observation_age_s)
                from tools.freeze_topdown_candidate import build
                rows=[json.loads(s) for s in (directory/manifest['artifacts']['tables']).read_text().splitlines()]
                candidate=build(rows)
                if candidate['object_query']!=pick.label or candidate['source_camera']!=pick.camera_id:
                    raise ValueError('Candidate belongs to a different requested pick object')
                res.targets.pick=deepcopy(pick);res.targets.place=deepcopy(place)
                set_pose(res.targets.pick,[r[3] for r in candidate['grasp_pose_world'][:3]],
                         [r[:3] for r in candidate['grasp_pose_world'][:3]])
                res.targets.pick.geometry_json=json.dumps(dict(json.loads(pick.geometry_json),orientation_valid=True,frozen_candidate=candidate))
                res.targets.frozen_target_id=candidate['id'];res.targets.task_id=req.task_id
                res.targets.frozen_at=self.get_clock().now().to_msg();res.targets.configuration_id='capture-v1'
                self.frozen[req.task_id]=(key,deepcopy(res.targets));res.success=True
            except Exception as exc:res.error_code='NOT_READY';res.message=str(exc)
        return res

def main():
    rclpy.init();node=CaptureServer();executor=MultiThreadedExecutor(num_threads=4);executor.add_node(node)
    try:executor.spin()
    except (KeyboardInterrupt,ExternalShutdownException):pass
    finally:
        executor.shutdown()
        for child in node.children:
            if child.poll() is None:
                child.terminate()
                try:child.wait(timeout=2.)
                except subprocess.TimeoutExpired:child.kill();child.wait()
        node.destroy_node();rclpy.try_shutdown()
