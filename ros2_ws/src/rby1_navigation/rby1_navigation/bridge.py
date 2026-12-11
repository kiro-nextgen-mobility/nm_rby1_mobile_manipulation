"""Consume ROS simulator state; publish bounded-age map/odom/TF, never SDK commands."""
import fcntl
import json
from pathlib import Path
import time

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from std_msgs.msg import String
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

from rby1_mobile_manipulation.adapters.sim_json import check_remote_state_age
from .localization import axle_sample, registered_map


class LocalizationBridge(Node):
    def __init__(self):
        super().__init__('localization_bridge', namespace='nav2_transfer')

        def parameter(name):
            value = Path(self.declare_parameter(name, '', ParameterDescriptor(read_only=True)).value)
            if not value.is_absolute():
                raise ValueError(name + ' must be absolute')
            return value

        if self.get_parameter('use_sim_time').value:
            raise ValueError('Thor phase-1 navigation uses the ROS wall clock; no /clock publisher')
        runtime = parameter('runtime_dir')
        runtime.mkdir(parents=True, exist_ok=True)
        self.status_path = runtime / 'localization_status.json'
        self.owner = (runtime/'localization.lock').open('a')
        fcntl.flock(self.owner, fcntl.LOCK_EX | fcntl.LOCK_NB)
        registration = json.loads(parameter('registration').read_text())
        metadata, image, self.registration, self.offset = registered_map(parameter('map_dir'), registration)
        self.calibration = parameter('source_clock_calibration')
        latest = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                            durability=DurabilityPolicy.VOLATILE)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.map_pub = self.create_publisher(OccupancyGrid, 'map', latched)
        self.odom_pub = self.create_publisher(Odometry, 'odom', 10)
        self.status_pub = self.create_publisher(String, 'localization_status', latched)
        self.tf = TransformBroadcaster(self)
        self.static_tf = StaticTransformBroadcaster(self)
        identity = TransformStamped()
        identity.header.stamp = self.get_clock().now().to_msg()
        identity.header.frame_id, identity.child_frame_id = 'map', 'odom'
        identity.transform.rotation.w = 1.
        self.static_tf.sendTransform(identity)
        grid = OccupancyGrid()
        grid.header.frame_id = 'map'
        grid.header.stamp = identity.header.stamp
        grid.info.resolution = float(metadata['resolution'])
        grid.info.height, grid.info.width = image.shape
        grid.info.origin.position.x, grid.info.origin.position.y = map(float, metadata['origin'][:2])
        grid.info.origin.orientation.w = 1.
        probability = (image.astype(float) if metadata.get('negate', 0) else 255.-image.astype(float))/255.
        values = np.where(probability > metadata['occupied_thresh'], 100,
                          np.where(probability < metadata['free_thresh'], 0, -1))
        grid.data = np.flipud(values).astype(np.int8).ravel().tolist()
        self.map_pub.publish(grid)
        self.last = self.receipt = None
        self.fault = None
        self.samples = 0
        self.create_subscription(String, '/rby1/sim/scene_state', self.receive, latest)
        self.create_timer(.1, self.watchdog)

    def freshness(self, receipt):
        calibration = json.loads(self.calibration.read_text())
        return check_remote_state_age('navigation_scene_state', receipt, .5, calibration=calibration)

    def status(self, ready, reason='', timing=None):
        report = dict(ready=ready, reason=reason, wall_time_unix=time.time(), samples=self.samples,
                      source=self.last, timing=timing, controls_sdk=False, publishes_clock=False,
                      tf_stamp_basis='Thor reception wall clock; original source retained and age bounded',
                      velocity_basis='metres/radians per source simulation second',
                      map_from_world_xyyaw=self.registration.tolist(), axle_offset_base_m=self.offset.tolist())
        message = json.dumps(report, allow_nan=False)
        temporary = self.status_path.with_suffix('.tmp')
        temporary.write_text(message+'\n')
        temporary.replace(self.status_path)
        self.status_pub.publish(String(data=message))

    def receive(self, msg):
        if self.fault:
            return
        received_wall, received_mono = time.time(), time.monotonic()
        try:
            scene = json.loads(msg.data)
            receipt = dict(source_wall_time_unix=scene['wall_time_unix'],
                           received_wall_time_unix=received_wall, received_monotonic_s=received_mono,
                           simulation_time_s=scene['simulation_time_s'])
            self.freshness(receipt)
            sample = axle_sample(scene, self.registration, self.offset, self.last)
            if sample is None:
                return
            stamp = self.get_clock().now().to_msg()
            transform = TransformStamped()
            transform.header.stamp = stamp
            transform.header.frame_id, transform.child_frame_id = 'odom', 'base_link'
            transform.transform.translation.x, transform.transform.translation.y = sample['axle_xy_map_m']
            yaw = sample['yaw_map_rad']
            transform.transform.rotation.z, transform.transform.rotation.w = np.sin(yaw/2), np.cos(yaw/2)
            self.tf.sendTransform(transform)
            odom = Odometry()
            odom.header = transform.header
            odom.child_frame_id = 'base_link'
            odom.pose.pose.position.x, odom.pose.pose.position.y = sample['axle_xy_map_m']
            odom.pose.pose.orientation = transform.transform.rotation
            odom.twist.twist.linear.x, odom.twist.twist.linear.y, odom.twist.twist.angular.z = sample['body_twist_per_sim_second']
            self.last, self.receipt = sample, receipt
            self.samples += 1
            self.odom_pub.publish(odom)
        except (OSError, KeyError, TypeError, ValueError, RuntimeError) as exc:
            # Geometry/time reversal needs an explicit new session. A stale
            # frame or unavailable clock measurement can recover on new input.
            if isinstance(exc, ValueError) and not isinstance(exc, json.JSONDecodeError):
                self.fault = str(exc)
            self.status(False, str(exc))

    def watchdog(self):
        try:
            if self.fault or self.receipt is None:
                raise RuntimeError(self.fault or 'Waiting for a fresh scene and source-clock session')
            timing = self.freshness(self.receipt)
            self.status(True, timing=timing)
        except (OSError, KeyError, ValueError, RuntimeError) as exc:
            self.status(False, str(exc))

    def destroy_node(self):
        if hasattr(self, 'owner'):
            self.owner.close()
        return super().destroy_node()


def main():
    rclpy.init()
    node = None
    try:
        node = LocalizationBridge()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
