"""Read-only shared-memory RGB-D to ROS 2 bridge; no simulator or robot commands."""
import argparse
import json
import runpy
from pathlib import Path

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from sensor_msgs.msg import Image, CameraInfo
from std_msgs.msg import String

def reader_class():
    from ament_index_python.packages import get_package_share_directory, PackageNotFoundError
    try:
        path = Path(get_package_share_directory('rby1_sim_bridge')) / 'rgbd_transport.py'
    except PackageNotFoundError:
        # Compatibility for source-tree tools before the first colcon build.
        path = Path(__file__).resolve().parents[4] / 'assets/grippers/rgbd_transport.py'
    return runpy.run_path(str(path))['RGBDReader']


READ = reader_class()
SOURCES = {'table1': 'rby1_table1_rgbd_v1', 'table2': 'rby1_table2_rgbd_v1',
           'cart': 'rby1_cart_rgbd_v1', 'sink': 'rby1_sink_rgbd_v1'}


def pack_frame(rgb, depth, meta, stride):
    """Decimate without interpolation; K matches exact retained pixel centers."""
    rgb = np.ascontiguousarray(rgb[::stride, ::stride], dtype=np.uint8)
    depth = np.ascontiguousarray(depth[::stride, ::stride], dtype='<f4')
    k = np.asarray(meta['intrinsics'], dtype=float).copy()
    k[:2, :] /= stride
    optical = np.asarray(meta['world_from_camera_usd']) @ np.diag([1., -1., -1., 1.])
    return rgb, depth, k, optical


class Bridge(Node):
    def __init__(self, args):
        super().__init__('rby1_rgbd_network_bridge')
        self.args = args
        self.readers = {}
        self.counts = {}
        qos = QoSProfile(depth=1, reliability=(ReliabilityPolicy.RELIABLE if args.reliable
                                             else ReliabilityPolicy.BEST_EFFORT),
                         durability=DurabilityPolicy.VOLATILE)
        self.pubs = {}
        for cam in args.cameras:
            base = args.topic_root + '/cameras/' + cam
            self.pubs[cam] = [self.create_publisher(t, base + '/' + suffix, qos)
                             for t, suffix in [(Image, 'color/image_raw'),
                                               (Image, 'depth/image_raw'),
                                               (CameraInfo, 'camera_info'),
                                               (String, 'frame_metadata')]]
            self.counts[cam] = 0
        self.next_camera = 0
        self.create_timer(1. / (args.hz * len(self.pubs)), self.tick)
        reliability='reliable' if args.reliable else 'best_effort'
        self.get_logger().info(f'cameras={args.cameras} rate={args.hz}Hz stride={args.stride} native_resolution={args.full_resolution_cameras} {reliability} volatile depth=1')

    def tick(self):
        cam = self.args.cameras[self.next_camera]
        self.next_camera = (self.next_camera + 1) % len(self.args.cameras)
        pubs = self.pubs[cam]
        try:
            if cam not in self.readers:
                self.readers[cam] = READ('/dev/shm/' + SOURCES[cam], max_age_s=2.)
            frame = self.readers[cam].latest()
            if frame is None:
                return
            rgb, depth, meta = frame
            stride = 1 if cam in self.args.full_resolution_cameras else self.args.stride
            rgb, depth, k, optical = pack_frame(rgb, depth, meta, stride)
            stamp = self.get_clock().now().to_msg()
            fid = cam + '_optical_frame'
            for pub, arr, encoding in [(pubs[0], rgb, 'rgb8'), (pubs[1], depth, '32FC1')]:
                msg = Image()
                msg.header.stamp = stamp
                msg.header.frame_id = fid
                msg.height, msg.width = arr.shape[:2]
                msg.encoding = encoding
                msg.is_bigendian = False
                msg.step = arr.strides[0]
                msg.data = arr.tobytes()
                pub.publish(msg)
            info = CameraInfo()
            info.header.stamp = stamp
            info.header.frame_id = fid
            info.height, info.width = depth.shape
            info.distortion_model = 'plumb_bob'
            info.d = [0.] * 5
            info.k = k.flatten().tolist()
            info.r = np.eye(3).flatten().tolist()
            info.p = np.column_stack([k, np.zeros(3)]).flatten().tolist()
            pubs[2].publish(info)
            extra = dict(meta, bridge_stamp_sec=stamp.sec, bridge_stamp_nanosec=stamp.nanosec,
                         stamp_semantics='bridge host publication wall clock, NOT simulation capture time',
                         output_resolution_wh=[info.width, info.height], output_intrinsics=k.tolist(),
                         world_from_optical=optical.tolist(), optical_axes='x right, y down, z forward',
                         depth_units='meters', pixel_stride=stride,
                         source_identity=[meta['session'], meta['frame_key']])
            pubs[3].publish(String(data=json.dumps(extra)))
            self.counts[cam] += 1
            if self.counts[cam] == 1 or self.counts[cam] % 30 == 0:
                self.get_logger().info(f'{cam}: frames={self.counts[cam]} size={info.width}x{info.height}')
        except (OSError, RuntimeError, ValueError) as exc:
            reader = self.readers.pop(cam, None)
            if reader:
                reader.close()
            self.get_logger().warning(f'{cam}: {exc}')

    def destroy_node(self):
        for reader in self.readers.values():
            reader.close()
        return super().destroy_node()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--topic-root', default='/rby1')
    parser.add_argument('--cameras', nargs='+', choices=SOURCES, default=['table1'])
    parser.add_argument('--hz', type=float, default=1.)
    parser.add_argument('--stride', type=int, default=2)
    parser.add_argument('--full-resolution-cameras', nargs='*', choices=SOURCES, default=[])
    parser.add_argument('--reliable', action='store_true')
    args = parser.parse_args(rclpy.utilities.remove_ros_args()[1:])
    if not args.topic_root.startswith('/') or args.topic_root.endswith('/'):
        parser.error('topic-root must be absolute without trailing slash')
    if not 0 < args.hz <= 15 or args.stride < 1:
        parser.error('require 0 < hz <= 15 and stride >= 1')
    if set(args.full_resolution_cameras)-set(args.cameras):
        parser.error('Full-resolution cameras must belong to the active camera list')
    rclpy.init()
    node = Bridge(args)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
