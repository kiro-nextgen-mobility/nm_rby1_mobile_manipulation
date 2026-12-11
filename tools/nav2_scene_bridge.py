"""Read-only Isaac ground-truth localization for the isolated Nav2 transfer stack.

The existing semantic map is assumed known in this feasibility experiment.
``base_link`` is the drive axle, 0.228 m ahead of the USD base origin.
This bridge never connects to the SDK and never publishes a velocity command.
"""
import argparse
import json
import math
import time
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from PIL import Image
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

from tools.context import CONFIG_DIR, RUNTIME_DIR
from tools.scene import snapshot
from tools.usv_global_path import MAP, MAP_CONFIG, ORIGIN, RES


def sim_stamp(seconds):
    from builtin_interfaces.msg import Time
    ns = max(0, round(float(seconds) * 1_000_000_000))
    return Time(sec=ns // 1_000_000_000, nanosec=ns % 1_000_000_000)


class Bridge(Node):
    def __init__(self, namespace='nav2_transfer', rate_hz=30.):
        super().__init__('scene_bridge', namespace=namespace)
        cfg = json.loads((CONFIG_DIR / 'base_navigation.json').read_text())
        self.offset = np.asarray(cfg['drive_axle_offset_base_m'], dtype=float)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        self.map_pub = self.create_publisher(OccupancyGrid, 'map', qos)
        self.odom_pub = self.create_publisher(Odometry, 'odom', 10)
        self.clock_pub = self.create_publisher(Clock, '/clock', 10)
        self.tf = TransformBroadcaster(self)
        self.static_tf = StaticTransformBroadcaster(self)
        identity = TransformStamped()
        identity.header.frame_id = 'map'
        identity.child_frame_id = 'odom'
        identity.transform.rotation.w = 1.
        self.static_tf.sendTransform(identity)
        image = np.asarray(Image.open(MAP / MAP_CONFIG['image']).convert('L'))
        # Match ROS map_server's trinary thresholds, retaining unknown cells.
        probability = (image.astype(float) if MAP_CONFIG.get('negate', 0)
                       else 255. - image.astype(float)) / 255.
        values = np.where(probability > MAP_CONFIG['occupied_thresh'], 100,
                          np.where(probability < MAP_CONFIG['free_thresh'], 0, -1))
        self.grid = OccupancyGrid()
        self.grid.header.frame_id = 'map'
        self.grid.info.resolution = RES
        self.grid.info.width = image.shape[1]
        self.grid.info.height = image.shape[0]
        self.grid.info.origin.position.x = float(ORIGIN[0])
        self.grid.info.origin.position.y = float(ORIGIN[1])
        self.grid.info.origin.orientation.w = 1.
        self.grid.data = np.flipud(values).astype(np.int8).ravel().tolist()
        self.last = None
        self.last_warning = 0.
        self.last_map_publish = 0.
        self.status_path = RUNTIME_DIR / 'nav2_transfer/bridge_status.json'
        self.status_path.parent.mkdir(parents=True, exist_ok=True)
        self.create_timer(1. / rate_hz, self.update)

    def update(self):
        try:
            scene = snapshot()
            seconds = float(scene['simulation_time_s'])
            B = np.asarray(scene['world_transforms']['base'], dtype=float)
            xy = B[:2, 3] + B[:2, :2] @ self.offset
            yaw = math.atan2(B[1, 0], B[0, 0])
            stamp = sim_stamp(seconds)
            if self.last is not None and seconds == self.last[0]:
                return
            velocity = np.zeros(3)
            if self.last is not None and 0. < seconds - self.last[0] < .5:
                dt = seconds - self.last[0]
                delta = xy - self.last[1]
                velocity[:2] = np.array([[math.cos(yaw), math.sin(yaw)],
                                         [-math.sin(yaw), math.cos(yaw)]]) @ delta / dt
                velocity[2] = math.atan2(math.sin(yaw - self.last[2]),
                                         math.cos(yaw - self.last[2])) / dt
            self.last = (seconds, xy, yaw)
            self.clock_pub.publish(Clock(clock=stamp))
            transform = TransformStamped()
            transform.header.stamp = stamp
            transform.header.frame_id = 'odom'
            transform.child_frame_id = 'base_link'
            transform.transform.translation.x = float(xy[0])
            transform.transform.translation.y = float(xy[1])
            transform.transform.rotation.z = math.sin(yaw / 2.)
            transform.transform.rotation.w = math.cos(yaw / 2.)
            self.tf.sendTransform(transform)
            odom = Odometry()
            odom.header = transform.header
            odom.child_frame_id = 'base_link'
            odom.pose.pose.position.x = float(xy[0])
            odom.pose.pose.position.y = float(xy[1])
            odom.pose.pose.orientation = transform.transform.rotation
            odom.twist.twist.linear.x = float(velocity[0])
            odom.twist.twist.linear.y = float(velocity[1])
            odom.twist.twist.angular.z = float(velocity[2])
            self.odom_pub.publish(odom)
            now = time.monotonic()
            if now - self.last_map_publish > 1.:
                self.grid.header.stamp = stamp
                self.map_pub.publish(self.grid)
                status = dict(wall_time_unix=time.time(), simulation_time_s=seconds,
                              axle_xy_world=xy.tolist(), base_origin_xy_world=B[:2, 3].tolist(),
                              yaw_rad=yaw, body_twist=velocity.tolist(), read_only=True,
                              map_topic=self.map_pub.topic_name,
                              odom_topic=self.odom_pub.topic_name,
                              base_frame='base_link', reference_offset_base_m=self.offset.tolist())
                temporary = self.status_path.with_suffix('.tmp')
                temporary.write_text(json.dumps(status, indent=2))
                temporary.replace(self.status_path)
                self.last_map_publish = now
        except Exception as error:
            if time.monotonic() - self.last_warning > 5.:
                self.get_logger().warning('No fresh Isaac localization: ' + str(error))
                self.last_warning = time.monotonic()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--namespace', default='nav2_transfer')
    parser.add_argument('--rate-hz', type=float, default=30.)
    args, ros_args = parser.parse_known_args()
    rclpy.init(args=ros_args)
    node = Bridge(args.namespace, args.rate_hz)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
