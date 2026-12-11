"""ROS 2 inputs and telemetry around the unchanged single SDK control loop.

Stage 1 consumes goal position with a fixed orientation reference. The opt-in
Stage 2 mode consumes both position and quaternion in ``~/goal_pose``.
All SDK commands are sent by one worker, and all ROS publications stay on the
executor thread. Parameters are startup-only to avoid partial live reconfiguration.
"""

from collections import deque
import json
import math
import os
from pathlib import Path
import threading

import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger

from .runtime import ControllerRuntime, RuntimeOptions
from .core.pose_policy import normalized_quaternion, rotation_quaternion


def world_goal(message):
    """Validate a Stage 1 goal without silently changing its coordinate frame."""
    if message.header.frame_id != 'world':
        raise ValueError('goal_pose.header.frame_id must be "world"; TF conversion is not provided')
    position = message.pose.position
    values = [float(position.x), float(position.y), float(position.z)]
    if not all(math.isfinite(value) for value in values):
        raise ValueError('goal position must contain finite x, y, z values')
    return values


def pose_message(position, rotation, stamp):
    message = PoseStamped()
    message.header.frame_id = 'world'
    message.header.stamp = stamp
    message.pose.position.x, message.pose.position.y, message.pose.position.z = (
        float(value) for value in position)
    quaternion = rotation_quaternion(rotation)
    (message.pose.orientation.x, message.pose.orientation.y,
     message.pose.orientation.z, message.pose.orientation.w) = quaternion
    return message


class ControllerNode(Node):
    def __init__(self, runtime_factory=ControllerRuntime, **node_kwargs):
        super().__init__('rby1_controller', **node_kwargs)
        config_default = str(Path(get_package_share_directory('rby1_mobile_manipulation')) / 'config')
        runtime_default = os.environ.get(
            'RBY1_RUNTIME_DIR', str(Path.home() / '.local/state/rby1_mobile_manipulation'))
        defaults = {
            'config_dir': config_default,
            'runtime_dir': runtime_default,
            'simulator_container': 'rby1-research-isaac61',
            'goal_source': 'scene',
            'torso_z': True,
            'torso_yaw': True,
            'fixed_base': False,
            'resume_reference': True,
            'orientation_control': False,
            'adaptive_grasp': False,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value, ParameterDescriptor(read_only=True))
        values = {name: self.get_parameter(name).value for name in defaults}
        if values['goal_source'] not in ('scene', 'ros'):
            raise ValueError('goal_source must be "scene" or "ros"')
        if values['torso_yaw'] and not values['torso_z']:
            raise ValueError('torso_yaw requires torso_z')
        self._goal_source = values['goal_source']
        self._orientation_control = values['orientation_control']
        self._adaptive_grasp = values['adaptive_grasp']
        self._runtime = runtime_factory(RuntimeOptions(
            config_dir=str(Path(values['config_dir']).expanduser().resolve()),
            runtime_dir=str(Path(values['runtime_dir']).expanduser().resolve()),
            container_name=values['simulator_container'],
            goal_source=values['goal_source'],
            torso_z=values['torso_z'], torso_yaw=values['torso_yaw'],
            fixed_base=values['fixed_base'], resume_reference=values['resume_reference'],
            orientation_control=values['orientation_control'],
            adaptive_grasp=values['adaptive_grasp']))
        self._stop_event = threading.Event()
        self._status_lock = threading.Lock()
        self._pending_status = deque(maxlen=1)
        self._last_status = None
        self._last_logged_error = None
        self._source_warning_sent = False
        self._orientation_warning_sent = False
        reliable_latest = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
        self._status_publisher = self.create_publisher(String, '~/status', reliable_latest)
        self._ee_publisher = self.create_publisher(PoseStamped, '~/ee_pose', reliable_latest)
        self._target_publisher = self.create_publisher(PoseStamped, '~/target_pose', reliable_latest)
        self._joints_publisher = self.create_publisher(JointState, '~/joint_states', reliable_latest)
        self._goal_subscription = self.create_subscription(
            PoseStamped, '~/goal_pose', self._receive_goal, reliable_latest)
        self._stop_service = self.create_service(Trigger, '~/stop', self._receive_stop)
        self._publish_timer = self.create_timer(0.1, self._publish_pending)
        self._worker = threading.Thread(target=self._run_controller, name='rby1-sdk-controller', daemon=False)
        self.get_logger().info(
            ('Adaptive grasp: position goals and generated approach orientation. ' if self._adaptive_grasp else
             'Stage 2: EE position + orientation goals. ' if self._orientation_control else
             'Stage 1: position goals; fixed orientation. ') +
            'One worker owns all SDK commands. goal_source=' + self._goal_source)
        if self._goal_source == 'ros':
            self.get_logger().info('Waiting for a fresh ~/goal_pose with header.frame_id="world".')
        self._worker.start()

    def _enqueue_status(self, status):
        # The runtime creates a new status mapping per cycle. Copy it to keep the
        # transfer independent of any subsequent top-level mutation on shutdown.
        with self._status_lock:
            self._pending_status.append(dict(status))

    def _run_controller(self):
        try:
            self._runtime.run(self._stop_event, on_status=self._enqueue_status)
        except Exception as exc:
            self._enqueue_status({'phase': 'ERROR', 'stop_reason': str(exc)})

    def _receive_goal(self, message):
        if self._goal_source != 'ros':
            if not self._source_warning_sent:
                self.get_logger().warning('Ignoring ~/goal_pose because goal_source=scene.')
                self._source_warning_sent = True
            return
        try:
            position = world_goal(message)
            if self._orientation_control:
                q = message.pose.orientation
                quaternion = normalized_quaternion([q.x, q.y, q.z, q.w]).tolist()
                self._runtime.set_goal(position, frame_id='world', orientation_xyzw=quaternion)
            else:
                self._runtime.set_goal(position, frame_id='world')
        except (ValueError, TypeError) as exc:
            self.get_logger().warning('Rejected goal: ' + str(exc))
            return
        if self._orientation_control or self._adaptive_grasp:
            return
        orientation = message.pose.orientation
        if not self._orientation_warning_sent and (
                abs(orientation.x) + abs(orientation.y) + abs(orientation.z) > 1e-9
                or abs(abs(orientation.w) - 1.0) > 1e-9):
            self.get_logger().warning(
                'Stage 1 uses goal position only; the requested orientation is ignored.')
            self._orientation_warning_sent = True

    def _receive_stop(self, request, response):
        del request
        self._stop_event.set()
        self._runtime.request_stop()
        response.success = True
        response.message = ('Stop requested; wait for phase=STOPPED before another controller starts. '
                            'Restart this node to run again.')
        return response

    def _publish_pending(self):
        with self._status_lock:
            if self._pending_status:
                self._last_status = self._pending_status.pop()
                self._pending_status.clear()
            status = self._last_status
            if status is None:
                return
        self._status_publisher.publish(String(data=json.dumps(status, allow_nan=False)))
        stamp = self.get_clock().now().to_msg()
        for position_key, rotation_key, publisher in (
                ('ee_world_m', 'ee_rotation_world', self._ee_publisher),
                ('goal_world_m', 'target_rotation_world', self._target_publisher)):
            if position_key in status and rotation_key in status:
                publisher.publish(pose_message(status[position_key], status[rotation_key], stamp))
        if 'joint_names' in status and 'joint_positions_rad' in status:
            names, positions = status['joint_names'], status['joint_positions_rad']
            if len(names) == len(positions):
                joints = JointState()
                joints.header.stamp = stamp
                joints.name = list(names)
                joints.position = [float(value) for value in positions]
                self._joints_publisher.publish(joints)
        if (status.get('phase') == 'ERROR' or (
                status.get('phase') == 'STOPPED' and status.get('stop_reason', '').startswith('error:'))):
            if status['stop_reason'] != self._last_logged_error:
                self.get_logger().error(status['stop_reason'])
                self._last_logged_error = status['stop_reason']

    def stop_and_join(self):
        """Complete the SDK zero-motion stop before destroying ROS resources."""
        self._stop_event.set()
        self._runtime.request_stop()
        self._worker.join(timeout=15.0)
        if self._worker.is_alive():
            self.get_logger().error('Waiting for the SDK worker to finish its stop sequence.')
            self._worker.join()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = ControllerNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.stop_and_join()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
