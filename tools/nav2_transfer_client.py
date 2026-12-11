"""Nonblocking Nav2 planning/tracking adapter; the caller alone commands the SDK.

ROS imports are deliberately lazy so geometry and freshness checks can be tested
without a sourced ROS environment. The adapter owns a separate rclpy Context.
It subscribes to Nav2's velocity topic but never publishes robot commands.
"""
from __future__ import annotations

import json
import math
from pathlib import Path
import os
import threading
import time
from typing import Sequence


def _wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def bounded_twist(vx, wz, max_linear, max_angular):
    """Preserve Nav2's turn radius when bounding SDK velocity commands."""
    if max_linear <= 0 or max_angular <= 0 or not all(
            math.isfinite(v) for v in (vx,wz,max_linear,max_angular)):
        raise ValueError('Invalid navigation velocity limits')
    scale=max(1.,abs(vx)/max_linear,abs(wz)/max_angular)
    return vx/scale,wz/scale


def handoff_geometry(base_xyyaw: Sequence[float], gate_xyyaw: Sequence[float],
                     work_xyyaw: Sequence[float], *, along_window_m=(-.08, .20),
                     lateral_tolerance_m=.10, heading_tolerance_rad=.15,
                     min_remaining_to_work_m=.15):
    """Check the moving handoff at the gate, before Nav2's terminal stop point.

    All three poses use the same reference point (normally scene base origin).
    Along/lateral errors are expressed in the gate's forward frame. A goal
    reached notification alone never authorizes a switch to manipulation.
    """
    bx, by, yaw = map(float, base_xyyaw)
    gx, gy, gyaw = map(float, gate_xyyaw)
    wx, wy, _ = map(float, work_xyyaw)
    if not all(math.isfinite(v) for v in (bx, by, yaw, gx, gy, gyaw, wx, wy)):
        raise ValueError('Non-finite pose in Nav2 handoff')
    fx, fy = math.cos(gyaw), math.sin(gyaw)
    along = (bx-gx)*fx + (by-gy)*fy
    lateral = -(bx-gx)*fy + (by-gy)*fx
    heading = _wrap(gyaw-yaw)
    remaining = (wx-bx)*fx + (wy-by)*fy
    return dict(ready=bool(along_window_m[0] <= along <= along_window_m[1]
                           and abs(lateral) <= lateral_tolerance_m
                           and abs(heading) <= heading_tolerance_rad
                           and remaining >= min_remaining_to_work_m),
                along_m=along, lateral_m=lateral, heading_error_rad=heading,
                remaining_to_work_m=remaining,
                # The forward half-plane is crossed elsewhere in the room
                # while travelling between tables. It means a missed gate
                # only inside that gate's lateral and heading corridor.
                past_handoff=bool(along > along_window_m[1]
                                  and abs(lateral) <= lateral_tolerance_m
                                  and abs(heading) <= heading_tolerance_rad))


def straight_continuation(gate_xyyaw, work_xyyaw, spacing_m=.025):
    """Forward straight tail after a checked gate, excluding duplicate gate pose."""
    gx, gy, yaw = map(float, gate_xyyaw)
    wx, wy, wyaw = map(float, work_xyyaw)
    if not all(math.isfinite(v) for v in (gx, gy, yaw, wx, wy, wyaw)):
        raise ValueError('Non-finite continuation pose')
    if spacing_m <= 0:
        raise ValueError('Continuation spacing must be positive')
    along = (wx-gx)*math.cos(yaw)+(wy-gy)*math.sin(yaw)
    lateral = -(wx-gx)*math.sin(yaw)+(wy-gy)*math.cos(yaw)
    if along <= 0 or abs(lateral) > .02 or abs(_wrap(wyaw-yaw)) > .05:
        raise ValueError('Nav2 continuation must be forward and aligned with the gate')
    count = max(1, math.ceil(math.hypot(wx-gx, wy-gy)/spacing_m))
    return [(gx+(wx-gx)*i/count, gy+(wy-gy)*i/count, yaw)
            for i in range(1, count+1)]


def forward_path_geometry(poses, tolerance_m=.001):
    """Reject reverse-oriented route segments rather than clipping commands."""
    reverse=[]
    for i,(a,b) in enumerate(zip(poses[:-1],poses[1:])):
        dx,dy=b[0]-a[0],b[1]-a[1]
        if math.hypot(dx,dy)<.005:
            continue
        projection=dx*math.cos(a[2])+dy*math.sin(a[2])
        if projection < -tolerance_m:
            reverse.append(dict(index=i,forward_projection_m=projection))
    return dict(forward_only=not reverse,reverse_segments=reverse)


def path_winding_metrics(poses):
    """Shortest-step yaw unwrapping for a sampled, single-gear path.

    This measures complete extra revolutions relative to the shortest endpoint
    orientation change. A nonzero result can be a valid obstacle detour, so
    rejecting it is an explicit demo policy rather than a global planner rule.
    """
    values = [tuple(map(float, pose)) for pose in poses]
    if len(values) < 2 or any(len(pose) != 3 or not all(map(math.isfinite, pose)) for pose in values):
        raise ValueError('Winding metrics require at least two finite [x,y,yaw] poses')
    changes = [_wrap(b[2]-a[2]) for a, b in zip(values, values[1:])]
    rotation = math.fsum(changes)
    shortest = _wrap(values[-1][2]-values[0][2])
    # At exactly 180 degrees both turn signs are equally short. Select the
    # observed sign rather than calling a legitimate half-turn an extra loop.
    if math.isclose(abs(shortest), math.pi, rel_tol=0., abs_tol=1e-10) and abs(rotation)>1e-12:
        shortest = math.copysign(math.pi, rotation)
    absolute = math.fsum(map(abs, changes))
    return dict(pose_count=len(values), signed_rotation_rad=rotation,
                absolute_rotation_rad=absolute, shortest_endpoint_rotation_rad=shortest,
                signed_rotation_deg=math.degrees(rotation), absolute_rotation_deg=math.degrees(absolute),
                shortest_endpoint_rotation_deg=math.degrees(shortest),
                extra_winding_turns=int(round((rotation-shortest)/(2*math.pi))))


def path_segment_metadata(planner_count,total_count,handoff_index,handoff_pose):
    """Inclusive boundaries distinguish controller lookahead from execution."""
    segments=[dict(kind='nav2_global_plan',start_index=0,end_index=planner_count-1,
                   execution_owner='nav2')]
    if total_count>planner_count:
        if handoff_index is None:
            segments.append(dict(kind='controller_continuation',start_index=planner_count-1,
                                 end_index=total_count-1,execution_owner='unspecified'))
        else:
            segments.extend([
                dict(kind='nav2_approach_continuation',start_index=planner_count-1,
                     end_index=handoff_index,execution_owner='nav2'),
                dict(kind='whole_body_dock_preview',start_index=handoff_index,
                     end_index=total_count-1,execution_owner='whole_body',
                     executed_by_nav2=False)])
    return dict(planner_point_count=planner_count,continuation_start_index=planner_count,
                handoff_gate_path_index=handoff_index,
                handoff_gate_xyyaw=list(handoff_pose)if handoff_pose is not None else None,
                segment_index_convention='inclusive',segments=segments)


class VelocityCommandBuffer:
    """Depth-one wall-time mailbox; disabled epochs discard late ROS commands."""
    def __init__(self):
        self.enabled = False
        self.sequence = 0
        self.message = None

    def enable(self):
        self.enabled = True
        self.message = None

    def disable(self):
        self.enabled = False
        self.message = None

    def update(self, vx, wz, wall_monotonic, ros_time_s):
        if not self.enabled:
            return False
        values = tuple(map(float, (vx, wz, wall_monotonic, ros_time_s)))
        if not all(math.isfinite(v) for v in values):
            raise ValueError('Nav2 published a non-finite velocity or timestamp')
        self.sequence += 1
        self.message = dict(vx=values[0], wz=values[1],
                            receipt_monotonic=values[2], ros_time_s=values[3],
                            command_seq=self.sequence)
        return True

    def read(self, wall_monotonic, max_age_s):
        if not self.enabled or self.message is None:
            return dict(vx=0., wz=0., fresh=False, cmd_age_s=None,
                        command_seq=self.sequence, ros_time_s=None)
        age = max(0., float(wall_monotonic)-self.message['receipt_monotonic'])
        fresh = age <= max_age_s
        return dict(vx=self.message['vx'] if fresh else 0.,
                    wz=self.message['wz'] if fresh else 0., fresh=fresh,
                    cmd_age_s=age, command_seq=self.sequence,
                    ros_time_s=self.message['ros_time_s'])


class Nav2TransferClient:
    """ComputePathToPose -> FollowPath, without blocking the control loop.

    ``start(start_xyyaw, sim_time_s, follow_immediately=False)`` plans while
    local departure runs. When ``poll()['plan_ready']`` is true, call
    ``start_following()`` at the departure gate. Poll returns zero until a
    fresh FollowPath command arrives, and ERROR on timeout/action failure.
    On handoff, the caller switches command source immediately, then calls
    cancel(); cancellation never requires the SDK owner to wait or send zero.
    """
    def __init__(self, goal_xyyaw, output_dir, *, namespace='/nav2_transfer',
                 frame_id='map', planner_id='GridBased', controller_id='FollowPath',
                 goal_checker_id='general_goal_checker', continuation_goal_xyyaw=None,
                 handoff_gate_xyyaw=None, forward_only=False, plan_validator=None,
                 reject_extra_winding=False,
                 max_command_age_s=.5, reference_offset_base_m=(.228, 0.),
                 required_clearance_m=.65,
                 first_command_timeout_s=2., server_timeout_s=30.,
                 planning_timeout_s=30., use_sim_time=True):
        import rclpy
        from rclpy.context import Context
        from rclpy.node import Node
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.action import ActionClient
        from rclpy.parameter import Parameter
        from rclpy.qos import QoSProfile, HistoryPolicy, ReliabilityPolicy
        from geometry_msgs.msg import Twist
        from nav2_msgs.action import ComputePathToPose, FollowPath

        self.goal_xyyaw = tuple(map(float, goal_xyyaw))
        if len(self.goal_xyyaw) != 3 or not all(map(math.isfinite, self.goal_xyyaw)):
            raise ValueError('Nav2 goal must be finite [x, y, yaw]')
        self.continuation_goal_xyyaw = (tuple(map(float, continuation_goal_xyyaw))
                                      if continuation_goal_xyyaw is not None else None)
        if self.continuation_goal_xyyaw is not None:
            straight_continuation(self.goal_xyyaw, self.continuation_goal_xyyaw)
        self.handoff_gate_xyyaw=(tuple(map(float,handoff_gate_xyyaw))
                                if handoff_gate_xyyaw is not None else None)
        if self.handoff_gate_xyyaw is not None:
            if self.continuation_goal_xyyaw is None:
                raise ValueError('A handoff gate requires a continuation work goal')
            straight_continuation(self.goal_xyyaw,self.handoff_gate_xyyaw)
            straight_continuation(self.handoff_gate_xyyaw,self.continuation_goal_xyyaw)
        self.forward_only=bool(forward_only)
        self.reject_extra_winding=bool(reject_extra_winding)
        self.plan_validator=plan_validator
        self.out = Path(output_dir)
        self.out.mkdir(parents=True, exist_ok=True)
        self.frame_id, self.planner_id = frame_id, planner_id
        self.controller_id, self.goal_checker_id = controller_id, goal_checker_id
        self.reference_offset_base_m = tuple(map(float, reference_offset_base_m))
        self.required_clearance_m = float(required_clearance_m)
        self.max_command_age_s = float(max_command_age_s)
        self.first_command_timeout_s = float(first_command_timeout_s)
        self.server_timeout_s, self.planning_timeout_s = float(server_timeout_s), float(planning_timeout_s)
        self._lock = threading.RLock()
        self._stop = threading.Event()
        self._state, self._error = 'IDLE', None
        self._mailbox = VelocityCommandBuffer()
        self._start_pose = None
        self._plan = None
        self._plan_initial_direction = None
        self._plan_handle = self._follow_handle = None
        self._plan_pending = self._follow_pending = False
        self._follow_requested = False
        self._cancel_pending = 0
        self._started = self._plan_started = self._follow_started = None
        self._feedback = {}
        self._events = (self.out/'events.jsonl').open('a', buffering=1)
        self._commands = (self.out/'commands.jsonl').open('a', buffering=1)
        self._context = Context()
        self._context.init(args=[])
        self._node = Node('transfer_action_client', namespace=namespace,
                          context=self._context, use_global_arguments=False,
                          parameter_overrides=[Parameter('use_sim_time', value=bool(use_sim_time))])
        self._executor = SingleThreadedExecutor(context=self._context)
        self._executor.add_node(self._node)
        prefix = '/'+namespace.strip('/')
        self._compute_type, self._follow_type = ComputePathToPose, FollowPath
        self._compute = ActionClient(self._node, ComputePathToPose, prefix+'/compute_path_to_pose')
        self._follow = ActionClient(self._node, FollowPath, prefix+'/follow_path')
        qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1,
                         reliability=ReliabilityPolicy.BEST_EFFORT)
        self._subscription = self._node.create_subscription(Twist, prefix+'/cmd_vel', self._on_command, qos)
        self._thread = threading.Thread(target=self._spin, name='nav2-transfer-client', daemon=True)
        self._thread.start()
        self._event('created', namespace=prefix, goal_xyyaw=list(self.goal_xyyaw))

    def _event(self, event, **fields):
        self._events.write(json.dumps(dict(event=event, wall_time_unix=time.time(),
                                           monotonic=time.monotonic(), **fields))+'\n')

    def _fail(self, message):
        if self._state in ('CANCELLING', 'CANCELLED', 'CLOSED'):
            return
        self._error, self._state = str(message), 'ERROR'
        self._mailbox.disable()
        self._event('error', message=self._error)
        self._cancel_handles()

    def _pose(self, xyyaw):
        from geometry_msgs.msg import PoseStamped
        result = PoseStamped()
        result.header.frame_id = self.frame_id
        result.header.stamp = self._node.get_clock().now().to_msg()
        result.pose.position.x, result.pose.position.y = map(float, xyyaw[:2])
        result.pose.orientation.z = math.sin(float(xyyaw[2])/2)
        result.pose.orientation.w = math.cos(float(xyyaw[2])/2)
        return result

    def start(self, start_xyyaw, sim_time_s=None, *, follow_immediately=True):
        with self._lock:
            if self._state != 'IDLE':
                raise RuntimeError('Nav2TransferClient.start may be called only once')
            self._start_pose = tuple(map(float, start_xyyaw))
            if len(self._start_pose) != 3 or not all(map(math.isfinite, self._start_pose)):
                raise ValueError('Nav2 start must be finite [x, y, yaw]')
            self._follow_requested = bool(follow_immediately)
            self._started = time.monotonic()
            self._state = 'WAITING_SERVERS'
            self._event('start', start_xyyaw=list(self._start_pose), sim_time_s=sim_time_s,
                        follow_immediately=self._follow_requested)

    def start_following(self):
        with self._lock:
            if self._state not in ('WAITING_SERVERS', 'PLANNING', 'PLAN_READY',
                                   'FOLLOW_REQUESTED', 'FOLLOWING'):
                raise RuntimeError('Cannot follow Nav2 path in state '+self._state)
            self._follow_requested = True
            self._event('follow_requested_by_owner')
            self._pump()

    def _pump(self):
        now = time.monotonic()
        if self._state == 'WAITING_SERVERS':
            if now-self._started > self.server_timeout_s:
                self._fail('Nav2 planning/controller action servers unavailable')
            elif self._compute.server_is_ready() and self._follow.server_is_ready():
                goal = self._compute_type.Goal()
                goal.start, goal.goal = self._pose(self._start_pose), self._pose(self.goal_xyyaw)
                goal.use_start, goal.planner_id = True, self.planner_id
                self._state, self._plan_pending, self._plan_started = 'PLANNING', True, now
                self._event('planning_requested')
                self._compute.send_goal_async(goal).add_done_callback(self._on_plan_accepted)
        elif self._state == 'PLANNING' and now-self._plan_started > self.planning_timeout_s:
            self._fail('Nav2 path planning timed out')
        elif self._state == 'PLAN_READY' and self._follow_requested:
            goal = self._follow_type.Goal()
            goal.path, goal.controller_id, goal.goal_checker_id = self._plan, self.controller_id, self.goal_checker_id
            self._state, self._follow_pending = 'FOLLOW_REQUESTED', True
            self._follow_started = now
            self._mailbox.disable()
            self._event('tracking_requested')
            self._follow.send_goal_async(goal, feedback_callback=self._on_feedback).add_done_callback(self._on_follow_accepted)
        elif self._state in ('FOLLOW_REQUESTED', 'FOLLOWING'):
            data = self._mailbox.read(now, self.max_command_age_s)
            if data['cmd_age_s'] is not None and not data['fresh']:
                self._fail(f"Nav2 velocity command stale ({data['cmd_age_s']:.3f}s wall time)")
            elif data['cmd_age_s'] is None and now-self._follow_started > self.first_command_timeout_s:
                self._fail('Nav2 did not produce an initial velocity command')

    def _on_plan_accepted(self, future):
        with self._lock:
            self._plan_pending = False
            try:
                handle = future.result()
                if not handle.accepted:
                    if self._state == 'CANCELLING':
                        self._finish_cancel_if_idle()
                        return
                    self._fail('Nav2 ComputePathToPose goal rejected')
                    return
                self._plan_handle = handle
                if self._state != 'PLANNING':
                    self._cancel_handle(handle)
                    return
                handle.get_result_async().add_done_callback(self._on_plan_result)
            except Exception as exc:
                self._fail('Nav2 planning acceptance: '+str(exc))

    def _on_plan_result(self, future):
        with self._lock:
            if self._state != 'PLANNING':
                return
            try:
                result = future.result()
                if result.status != 4:
                    self._fail('Nav2 planning ended with action status '+str(result.status))
                    return
                self._plan = result.result.path
                if self._plan.header.frame_id != self.frame_id:
                    self._fail('Nav2 returned a path in an unexpected frame: '+self._plan.header.frame_id)
                    return
                if len(self._plan.poses) < 2:
                    self._fail('Nav2 returned an empty/degenerate path')
                    return
                if any(not math.isfinite(v) for pose in self._plan.poses
                       for v in (pose.pose.position.x, pose.pose.position.y)):
                    self._fail('Nav2 returned non-finite path coordinates')
                    return
                planner_count=len(self._plan.poses)
                handoff_index=None
                if self.continuation_goal_xyyaw is not None:
                    endpoint = self._plan.poses[-1].pose.position
                    if math.hypot(endpoint.x-self.goal_xyyaw[0], endpoint.y-self.goal_xyyaw[1]) > .15:
                        self._fail('Nav2 path endpoint is too far from the requested gate')
                        return
                    # Gate is the planner goal; the tail prevents controller
                    # terminal braking before the caller's moving handoff.
                    tail=straight_continuation(self.goal_xyyaw,self.continuation_goal_xyyaw)
                    if self.handoff_gate_xyyaw is not None:
                        tail=straight_continuation(self.goal_xyyaw,self.handoff_gate_xyyaw)
                        handoff_index=planner_count+len(tail)-1
                        tail+=straight_continuation(self.handoff_gate_xyyaw,self.continuation_goal_xyyaw)
                    for pose in tail:
                        self._plan.poses.append(self._pose(pose))
                path = [dict(x=p.pose.position.x, y=p.pose.position.y,
                             qz=p.pose.orientation.z, qw=p.pose.orientation.w)
                        for p in self._plan.poses]
                xyyaw=[(p['x'],p['y'],2*math.atan2(p['qz'],p['qw']))for p in path]
                metadata=path_segment_metadata(planner_count,len(path),handoff_index,self.handoff_gate_xyyaw)
                winding = path_winding_metrics(xyyaw[:planner_count])
                metadata.update(path_winding_metrics=dict(winding,
                    scope='Nav2 planner poses only; continuation and custom dock preview excluded'),
                    reject_extra_winding=self.reject_extra_winding)
                if self.reject_extra_winding and winding['extra_winding_turns'] != 0:
                    # Keep the exact rejected plan as evidence, but never make
                    # it PLAN_READY or publish it as the active runtime route.
                    (self.out/'path.json').write_text(json.dumps(dict(
                        frame_id=self._plan.header.frame_id, goal_xyyaw=list(self.goal_xyyaw),
                        continuation_goal_xyyaw=self.continuation_goal_xyyaw, poses=path,
                        plan_accepted=False, rejection='extra_winding', **metadata), indent=2)+'\n')
                    raise RuntimeError('Demo Nav2 plan contains extra winding: '+str(winding['extra_winding_turns']))
                if self.forward_only and not forward_path_geometry(xyyaw)['forward_only']:
                    raise RuntimeError('Forward-only Nav2 plan contains reverse-oriented segments')
                if self.plan_validator is not None:
                    metadata['clearance_validation']=self.plan_validator(xyyaw,metadata)
                    metadata['required_footprint_padding_m']=metadata['clearance_validation'].get('required_operating_padding_m',self.required_clearance_m)
                    metadata['planning_footprint_padding_m']=metadata['clearance_validation'].get('planned_padding_m')
                self._state = 'PLAN_READY'
                (self.out/'path.json').write_text(json.dumps(dict(frame_id=self._plan.header.frame_id,
                    goal_xyyaw=list(self.goal_xyyaw),
                    continuation_goal_xyyaw=self.continuation_goal_xyyaw, poses=path,plan_accepted=True,**metadata), indent=2)+'\n')
                start_x, start_y, start_yaw = self._start_pose
                for point in path:
                    dx, dy = point['x']-start_x, point['y']-start_y
                    if math.hypot(dx, dy) > .02:
                        self._plan_initial_direction = (1 if dx*math.cos(start_yaw)+dy*math.sin(start_yaw) >= 0 else -1)
                        break
                route = dict(success=True, source_backend='nav2',
                             initial_direction=self._plan_initial_direction,
                             tracking_reference='drive_axle_midpoint',
                             reference_offset_base_m=list(self.reference_offset_base_m),
                             required_clearance_m=self.required_clearance_m,
                             clearance_reference=('body_local_footprint_side_padding'
                                                  if self.plan_validator is not None
                                                  else 'legacy_reference_point_hint'),
                             waypoints_world=[[p['x'], p['y']] for p in path],
                             goal_xyyaw=list(self.goal_xyyaw),
                             continuation_goal_xyyaw=self.continuation_goal_xyyaw,
                             forward_only=self.forward_only,**metadata)
                from tools.context import RUNTIME_DIR
                for destination in (self.out/'route.json', RUNTIME_DIR/'usv_global/navigation_path.json'):
                    destination.parent.mkdir(parents=True, exist_ok=True)
                    temporary = destination.with_suffix('.nav2.tmp')
                    temporary.write_text(json.dumps(route, indent=2)+'\n')
                    os.replace(temporary, destination)
                self._event('plan_ready', path_points=len(path))
                self._pump()
            except Exception as exc:
                self._fail('Nav2 planning result: '+str(exc))

    def _on_follow_accepted(self, future):
        with self._lock:
            self._follow_pending = False
            try:
                handle = future.result()
                if not handle.accepted:
                    if self._state == 'CANCELLING':
                        self._finish_cancel_if_idle()
                        return
                    self._fail('Nav2 FollowPath goal rejected')
                    return
                self._follow_handle = handle
                if self._state != 'FOLLOW_REQUESTED':
                    self._cancel_handle(handle)
                    return
                self._state, self._follow_started = 'FOLLOWING', time.monotonic()
                self._mailbox.enable()
                handle.get_result_async().add_done_callback(self._on_follow_result)
                self._event('tracking_accepted')
            except Exception as exc:
                self._fail('Nav2 tracking acceptance: '+str(exc))

    def _on_follow_result(self, future):
        with self._lock:
            try:
                status = int(future.result().status)
                self._event('tracking_result', action_status=status)
                if self._state in ('CANCELLING', 'CANCELLED', 'CLOSED', 'ERROR'):
                    return
                self._mailbox.disable()
                if status == 4:
                    self._state = 'SUCCEEDED'
                else:
                    self._fail('Nav2 FollowPath ended with action status '+str(status))
            except Exception as exc:
                self._fail('Nav2 tracking result: '+str(exc))

    def _on_feedback(self, message):
        with self._lock:
            self._feedback = dict(distance_to_goal_m=float(message.feedback.distance_to_goal),
                                  controller_speed_m_s=float(message.feedback.speed))

    def _on_command(self, message):
        with self._lock:
            if self._state != 'FOLLOWING':
                return
            try:
                if self.forward_only and message.linear.x < -1e-4:
                    self._fail('Forward-only Nav2 controller requested reverse motion')
                    return
                ros = self._node.get_clock().now().nanoseconds/1e9
                if self._mailbox.update(message.linear.x, message.angular.z, time.monotonic(), ros):
                    self._commands.write(json.dumps(dict(wall_time_unix=time.time(), **self._mailbox.message))+'\n')
            except Exception as exc:
                self._fail('Nav2 command reception: '+str(exc))

    def poll(self, base_xyyaw=None, sim_time_s=None):
        with self._lock:
            self._pump()
            data = self._mailbox.read(time.monotonic(), self.max_command_age_s)
            if self._state != 'FOLLOWING':
                data['vx'] = data['wz'] = 0.
            return dict(state=self._state, plan_ready=self._plan is not None,
                        initial_direction=self._plan_initial_direction,
                        error=self._error, sim_time_s=sim_time_s,
                        base_xyyaw=list(base_xyyaw) if base_xyyaw is not None else None,
                        **data, **self._feedback)

    def _cancel_handle(self, handle):
        self._cancel_pending += 1
        try:
            handle.cancel_goal_async().add_done_callback(self._on_cancel_result)
        except Exception as exc:
            self._cancel_pending -= 1
            self._event('cancel_request_error', message=str(exc))

    def _cancel_handles(self):
        for handle in (self._plan_handle, self._follow_handle):
            if handle is not None:
                self._cancel_handle(handle)

    def _finish_cancel_if_idle(self):
        if (self._state == 'CANCELLING' and self._cancel_pending == 0
                and not self._plan_pending and not self._follow_pending):
            self._state = 'CANCELLED'

    def _on_cancel_result(self, future):
        with self._lock:
            self._cancel_pending -= 1
            try:
                response = future.result()
                self._event('cancel_ack', return_code=int(response.return_code),
                            goals_canceling=len(response.goals_canceling))
            except Exception as exc:
                self._event('cancel_ack_error', message=str(exc))
            self._finish_cancel_if_idle()

    def cancel(self):
        """Disable this velocity source immediately; request cancellation async."""
        with self._lock:
            if self._state in ('CANCELLING', 'CANCELLED', 'CLOSED'):
                return
            self._state = 'CANCELLING'
            self._mailbox.disable()
            self._event('owner_handoff_cancel')
            self._cancel_handles()
            if not self._cancel_pending and not self._plan_pending and not self._follow_pending:
                self._state = 'CANCELLED'

    def _spin(self):
        while not self._stop.is_set() and self._context.ok():
            try:
                self._executor.spin_once(timeout_sec=.03)
                with self._lock:
                    self._pump()
            except Exception as exc:
                with self._lock:
                    if not self._stop.is_set():
                        self._fail('Nav2 client executor: '+str(exc))
                break

    def close(self):
        if self._state == 'CLOSED':
            return
        self.cancel()
        deadline = time.monotonic()+.5
        while time.monotonic() < deadline:
            with self._lock:
                if self._state == 'CANCELLED':
                    break
            time.sleep(.01)
        self._stop.set()
        self._executor.wake()
        self._thread.join(timeout=1.)
        self._executor.shutdown(timeout_sec=.5)
        self._node.destroy_node()
        self._context.try_shutdown()
        with self._lock:
            self._state = 'CLOSED'
            self._event('closed')
            self._events.close()
            self._commands.close()
