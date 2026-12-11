"""Read a coherent fixed-camera RGB-D frame from the ROS 2 bridge."""

import json
import os
import time
from contextlib import ExitStack
from concurrent.futures import ThreadPoolExecutor
from threading import Condition,Event,Thread

import numpy as np
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String


class RosRgbdInput:
    def __init__(self, camera):
        self.camera = camera
        self.pending = {}
        self.frame = None
        self.condition=Condition();self.stop=Event();self.error=None
        self.sequence=0;self.returned_sequence=0;self.completed_stamp=(0,0)
        self.received_counts={kind:0 for kind in ('rgb','depth','info','meta')}

    def __enter__(self):
        self.context = Context()
        self.context.init(args=[])
        self.node = Node(f'rby1_{self.camera}_detection', context=self.context)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        qos = QoSProfile(depth=1, reliability=(ReliabilityPolicy.RELIABLE
                         if os.environ.get('RBY1_CAMERA_RELIABILITY') == 'reliable'
                         else ReliabilityPolicy.BEST_EFFORT),
                         durability=DurabilityPolicy.VOLATILE)
        for kind, topic, cls in (
            ('rgb', 'color/image_raw', Image), ('depth', 'depth/image_raw', Image),
            ('info', 'camera_info', CameraInfo), ('meta', 'frame_metadata', String),
        ):
            self.node.create_subscription(
                cls, f'/rby1/cameras/{self.camera}/{topic}',
                lambda msg, kind=kind: self.receive(kind, msg), qos)
        self.thread=Thread(target=self.spin,daemon=True,name='rgbd-'+self.camera)
        self.thread.start()
        return self

    def spin(self):
        try:
            while not self.stop.is_set():self.executor.spin_once(timeout_sec=.1)
        except Exception as exc:
            with self.condition:self.error=exc;self.condition.notify_all()

    def __exit__(self, *exc):
        self.stop.set();self.thread.join(timeout=2.)
        self.executor.shutdown()
        self.node.destroy_node()
        self.context.try_shutdown()

    def receive(self, kind, msg):
        self.received_counts[kind]+=1
        if kind == 'meta':
            msg = json.loads(msg.data)
            stamp = (msg['bridge_stamp_sec'], msg['bridge_stamp_nanosec'])
        else:
            stamp = (msg.header.stamp.sec, msg.header.stamp.nanosec)
        if stamp == (0, 0):
            raise ValueError('RGB-D frame has zero stamp')
        if stamp<=self.completed_stamp:return
        frame = self.pending.setdefault(stamp, {})
        frame[kind] = msg
        if len(frame) == 4:
            del self.pending[stamp]
            received = time.monotonic()
            image, metadata = self.decode(frame)
            with self.condition:
                self.frame=image,dict(metadata,received_monotonic_s=received)
                self.completed_stamp=stamp;self.sequence+=1;self.condition.notify_all()
        while len(self.pending) > 8:
            del self.pending[next(iter(self.pending))]

    @staticmethod
    def decode(frame):
        rgb, depth, info = (frame[key] for key in ('rgb', 'depth', 'info'))
        if len({(msg.width, msg.height, msg.header.frame_id) for msg in (rgb, depth, info)}) != 1:
            raise ValueError('RGB, depth and CameraInfo disagree on frame ID or resolution')
        w, h = rgb.width, rgb.height
        if (rgb.encoding, rgb.step, len(rgb.data)) != ('rgb8', 3*w, 3*w*h):
            raise ValueError('Invalid packed RGB image')
        if (depth.encoding, depth.step, len(depth.data)) != ('32FC1', 4*w, 4*w*h):
            raise ValueError('Invalid packed metric depth image')
        k = np.asarray(info.k).reshape(3, 3)
        optical = np.asarray(frame['meta']['world_from_optical'], dtype=float)
        if (not np.isfinite(k).all() or min(k[0, 0], k[1, 1]) <= 0
                or optical.shape != (4, 4) or not np.isfinite(optical).all()
                or not np.allclose(optical[3], [0, 0, 0, 1])):
            raise ValueError('Invalid RGB-D calibration')
        # Existing geometry projects onto USD camera axes (+X right, +Y up, -Z forward).
        usd_pose = optical @ np.diag([1., -1., -1., 1.])
        meta = dict(frame['meta'], intrinsics=k.tolist(), world_from_camera_usd=usd_pose.tolist(),
                    camera_id=rgb.header.frame_id.removesuffix('_optical_frame'),
                    wall_time_unix=rgb.header.stamp.sec + rgb.header.stamp.nanosec * 1e-9,
                    transport='ros2')
        image = np.frombuffer(rgb.data, dtype=np.uint8).reshape(h, w, 3)
        metric = np.frombuffer(depth.data, dtype='>f4' if depth.is_bigendian else '<f4').reshape(h, w)
        return image, dict(meta, _depth=metric)

    def read(self):
        deadline = time.monotonic() + 3
        with self.condition:
            while self.sequence<=self.returned_sequence and self.error is None:
                remaining=deadline-time.monotonic()
                if remaining<=0:raise RuntimeError(f'No coherent ROS 2 RGB-D frame from {self.camera}; received={self.received_counts}, partial_stamps={list(self.pending)}')
                self.condition.wait(remaining)
            if self.error is not None:raise RuntimeError(f'ROS 2 RGB-D receiver failed for {self.camera}') from self.error
            self.returned_sequence=self.sequence
            return self.frame


class RosRgbdGroup:
    """Independent coherent camera streams; no cross-camera stamp equality."""
    def __init__(self, cameras):
        if not cameras or len(set(cameras)) != len(cameras):
            raise ValueError('Use distinct fixed-camera names')
        self.cameras = list(cameras)

    def __enter__(self):
        self.stack = ExitStack()
        try:
            self.readers = [self.stack.enter_context(RosRgbdInput(c)) for c in self.cameras]
            self.pool = self.stack.enter_context(ThreadPoolExecutor(max_workers=len(self.readers)))
            return self
        except BaseException:
            self.stack.close()
            raise

    def read(self):
        return list(self.pool.map(lambda reader: reader.read(), self.readers))

    def __exit__(self, *exc):
        return self.stack.__exit__(*exc)


class RosFrameReader:
    """The existing RGBDReader tuple interface for fixed cart/sink perception."""
    def __init__(self, camera):
        self.reader = RosRgbdInput(camera)
        self.reader.__enter__()

    def latest(self):
        rgb, meta = self.reader.read()
        return rgb, meta['_depth'], meta

    def close(self):
        self.reader.__exit__(None, None, None)
