from enum import Enum
import math
import os
import time

import rclpy
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Point, PointStamped
from statistics import median
from nav2_msgs.action import ComputePathToPose, NavigateToPose
from rclpy.action import ActionClient, ActionServer, GoalResponse, CancelResponse
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.time import Time
from rclpy.task import Future
from rosbot_arm.ik_node import inverse_kinematics
from rosbot_msgs.action import FindAndPick, Move
from rosbot_msgs.msg import BlockDetection
from tf2_geometry_msgs import do_transform_point
from tf2_ros import Buffer, TransformListener, TransformException


PICKUP_REACH_MARGIN = 0.015  # Metres of spare forward reach before stopping.


class SequencerState(Enum):
    WAITING_FOR_INPUT = 0
    MOVING_TO_BLOCK_ESTIMATE = 1
    MOVING_TO_BLOCK_IN_SIGHT = 2
    PICKING_BLOCK = 3
    MOVING_TO_PLACE_POSITION = 4
    PLACING_BLOCK = 5
    DONE = 6
    FAILED = 7


class Sequencer(Node):
    def __init__(self):
        super().__init__('sequencer')
        self.state = SequencerState.WAITING_FOR_INPUT
        self.detection = None
        self.navigation_goal = None
        self.arm_goal = None
        self.delivery_goal = None
        self.target_color = None
        self.block_found = False
        self.block_in_range = False
        self.approach_block = None
        self.estimated_cup_xy = None
        self.locked_pick_target = None
        self.locked_pick_robot_xy = None
        self._stop_due_to_clearance = False
        self._nav_progress_best = float('inf')
        self._nav_progress_time = time.monotonic()
        self._nav_stall_reason = None
        # Required for place/both: map [x, y, yaw] and arm [x, y, z, roll, pitch].
        self.declare_parameter('delivery_pose', Parameter.Type.DOUBLE_ARRAY)
        self.declare_parameter('dropoff_radius', 0.10)  # Metres from delivery_pose.
        self.declare_parameter('dropoff_yaw_tolerance', 0.35)  # Radians.
        self.declare_parameter('place_target', Parameter.Type.DOUBLE_ARRAY)
        self.declare_parameter('pick_pitch', -45.0)
        # Arm-target lateral correction in the robot frame (+Y = left).
        # Previously hard-coded to +0.04 m; default +0.06 m to move the
        # gripper 2 cm farther left when it consistently misses right.
        self.declare_parameter('pick_lateral_offset', 0.06)
        # Height correction relative to the detected block center in base_footprint.
        # Negative lowers the gripper. Lowered another 0.0508 m (2 inches)
        # from the previous -0.035 m calibration; tune with care near the floor.
        self.declare_parameter('pick_vertical_offset', -0.1)
        # Distance to the estimated cup center when planning the final approach.
        self.declare_parameter('cup_approach_standoff', 0.31)
        # Staging waypoint is outside the cup; NEVER navigate to cup center.
        self.declare_parameter('cup_estimate_standoff', 0.50)
        # Minimum base_footprint-to-cup-center clearance; calibrate to chassis.
        self.declare_parameter('cup_min_center_clearance', 0.28)
        # Reject detections not near the requested cup (three red cups).
        self.declare_parameter('cup_match_radius', 0.25)
        self.declare_parameter('cup_detection_max_age', 3.0)
        self.declare_parameter('scan_pitch', -30.0)
        self.declare_parameter('close_scan_pitch', -50.0)
        self._tracking_lost = False
        self._scan_pitch = None
        self.declare_parameter('cup_replan_shift', 0.06)
        self._approach_waypoint = None
        self._approach_replan = False
        self._approach_started = 0.0
        self.declare_parameter('nav_stall_timeout', 18.0)
        self.declare_parameter('nav_min_progress', 0.05)

        self.navigation_client = ActionClient(
            self, NavigateToPose, '/navigate')

        self.path_client = ActionClient(self, ComputePathToPose, '/compute_path_to_pose')

        self.pick_client = ActionClient(
            self, Move, '/pick')

        self.stow_client = ActionClient(self, Move, '/stow')
        self.scan_client = ActionClient(self, Move, '/scan_pose')

        self.place_client = ActionClient(
            self, Move, '/place')

        self.sequencer_server = ActionServer(
            self,
            FindAndPick,
            '/find_and_pick',
            execute_callback=self.find_and_pick_callback,
            goal_callback=self.goal_callback,
            cancel_callback=self.cancel_callback,
        )
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.subscriber = self.create_subscription(
            BlockDetection, '/cv4cups/cup_detections',
            self.block_callback, 10)
        self.pending_detections = []
        self.local_samples = []
        self.local_sample_start = None
        self.local_reference = None
        self.scan_ready_stamp = None
        self.create_timer(0.1, self.process_detections)
        self.block_locations = {
            'red': None,
            'green': None,
            'blue': None,
        }
    def block_callback(self, msg):
        if self.scan_ready_stamp is None or Time.from_msg(msg.header.stamp, clock_type=self.get_clock().clock_type) < self.scan_ready_stamp:
            return
        if msg.color.lower() != self.target_color:
            return
        if not msg.header.frame_id or not all(math.isfinite(v) for v in (
                msg.position.x, msg.position.y, msg.position.z)):
            return
        if self.local_sample_start is not None:
            stamp = Time.from_msg(msg.header.stamp, clock_type=self.get_clock().clock_type)
            age = (self.get_clock().now() - stamp).nanoseconds / 1e9
            if stamp >= self.local_sample_start and 0.0 <= age <= float(self.get_parameter('cup_detection_max_age').value):
                try:
                    point = PointStamped(header=msg.header, point=msg.position)
                    if msg.header.frame_id != 'base_footprint':
                        point = do_transform_point(point, self.tf_buffer.lookup_transform(
                            'base_footprint', msg.header.frame_id, stamp))
                    q = point.point
                    ref = self.local_reference
                    distance = math.hypot(q.x - ref.x, q.y - ref.y)
                    if all(math.isfinite(v) for v in (q.x, q.y, q.z)) and distance <= 0.20:
                        self.local_samples.append((stamp.nanoseconds, distance, q))
                        self.local_samples = self.local_samples[-200:]
                except TransformException as error:
                    self.get_logger().warn(f'Local cup TF unavailable: {error}', throttle_duration_sec=2.0)
            return
        self.pending_detections.append(msg)
        self.pending_detections = self.pending_detections[-100:]

    def process_detections(self):
        if self.estimated_cup_xy is None or self.state not in (
                SequencerState.MOVING_TO_BLOCK_ESTIMATE,
                SequencerState.MOVING_TO_BLOCK_IN_SIGHT):
            self.pending_detections.clear()
            return
        now = self.get_clock().now()
        pending = []
        matches = []
        for msg in self.pending_detections:
            stamp = Time.from_msg(msg.header.stamp, clock_type=now.clock_type)
            age = (now - stamp).nanoseconds / 1e9
            if age > float(self.get_parameter('cup_detection_max_age').value):
                continue
            if age < 0.0:
                pending.append(msg)
                continue
            point = PointStamped(header=msg.header, point=msg.position)
            try:
                transform = self.tf_buffer.lookup_transform('map', msg.header.frame_id, stamp)
                odom_tf = self.tf_buffer.lookup_transform('odom', msg.header.frame_id, stamp)
            except TransformException as error:
                pending.append(msg)
                self.get_logger().warn(f'Cup received; waiting for TF: {error}', throttle_duration_sec=2.0)
                continue
            mapped = do_transform_point(point, transform).point
            score = math.hypot(mapped.x - self.estimated_cup_xy[0], mapped.y - self.estimated_cup_xy[1])
            if not math.isfinite(score) or score > float(self.get_parameter('cup_match_radius').value):
                self.get_logger().warn(f'Cup outside match radius: map ({mapped.x:.2f}, {mapped.y:.2f}), error {score:.2f} m', throttle_duration_sec=2.0)
                continue
            odom_point = do_transform_point(point, odom_tf)
            odom_point.header.stamp = msg.header.stamp
            if self.approach_block is not None:
                old = self.approach_block.point
                if math.hypot(old.x - odom_point.point.x, old.y - odom_point.point.y) > 0.15:
                    continue
            matches.append((score, -stamp.nanoseconds, msg, odom_point))
        self.pending_detections = pending[-100:]
        if matches:
            score, _, msg, odom_point = min(matches, key=lambda item: (item[1], item[0]))
            old = self.block_locations.get(self.target_color)
            if old is None or Time.from_msg(msg.header.stamp).nanoseconds >= Time.from_msg(old.header.stamp).nanoseconds:
                self.block_locations[self.target_color] = msg
                if self.state == SequencerState.MOVING_TO_BLOCK_IN_SIGHT:
                    self.approach_block = odom_point
                self.get_logger().info(f'Accepted cup: local=({msg.position.x:.3f}, {msg.position.y:.3f}, {msg.position.z:.3f}), age={(now - Time.from_msg(msg.header.stamp, clock_type=now.clock_type)).nanoseconds / 1e9:.2f}s, map error={score:.2f}m', throttle_duration_sec=1.0)
        self.navigation_feedback_callback(None)

    def goal_callback(self, request):
        if (self.navigation_goal is not None or self.arm_goal is not None or
                (self.delivery_goal is not None and self.delivery_goal.is_active)):
            return GoalResponse.REJECT
        if (self.delivery_goal is None and self.state not in (
                SequencerState.WAITING_FOR_INPUT, SequencerState.DONE,
                SequencerState.FAILED)):
            return GoalResponse.REJECT
        mode = (request.mode or 'both').lower()
        if mode not in ('pick', 'place', 'both'):
            return GoalResponse.REJECT
        color = request.block_color.lower()
        if mode != 'place':
            if (color not in self.block_locations or
                    not all(math.isfinite(v) for v in (
                        request.estimated_x, request.estimated_y))):
                return GoalResponse.REJECT

        self.pending_detections.clear()
        self.scan_ready_stamp = None
        self.target_color = color if mode != 'place' else None
        self.block_locations = {color: None for color in self.block_locations}
        self.block_found = False
        self.approach_block = None
        self._stop_due_to_clearance = False
        self.locked_pick_target = None
        self.locked_pick_robot_xy = None
        self.estimated_cup_xy = ((request.estimated_x, request.estimated_y)
                                 if mode != 'place' else None)
        self.delivery_goal = None
        self.state = (SequencerState.MOVING_TO_PLACE_POSITION if mode == 'place'
                      else SequencerState.MOVING_TO_BLOCK_ESTIMATE)
        return GoalResponse.ACCEPT

    def cancel_callback(self, goal_handle):
        for active_goal in (self.navigation_goal, self.arm_goal):
            if active_goal is not None:
                active_goal.cancel_goal_async()
        self.publish_feedback(goal_handle, 'Cancellation requested')
        return CancelResponse.ACCEPT

    async def find_and_pick_callback(self, goal_handle):
        self.delivery_goal = goal_handle
        mode = (goal_handle.request.mode or 'both').lower()
        result = FindAndPick.Result()
        try:
            if goal_handle.is_cancel_requested:
                self.state = SequencerState.WAITING_FOR_INPUT
                goal_handle.canceled()
                return result
            if mode not in ('pick', 'place', 'both'):
                raise ValueError('mode must be pick, place, or both')

            # Check the destination before picking up a block for delivery.
            if mode in ('place', 'both'):
                pose = self.get_parameter_or('delivery_pose').value
                if (pose is None or len(pose) != 3 or
                        not all(math.isfinite(v) for v in pose)):
                    raise ValueError('Set delivery_pose to map [x, y, yaw radians]')
                target = self.get_parameter_or('place_target').value
                if (target is None or len(target) != 5 or
                        not all(math.isfinite(v) for v in target)):
                    raise ValueError('Set place_target to arm [x, y, z, roll, pitch degrees]')

            success = True
            if mode in ('pick', 'both'):
                success = await self.stow_arm(goal_handle)
                if success and not goal_handle.is_cancel_requested:
                    if await self.scan_for_cup(goal_handle, close_first=False):
                        success = True
                    elif not goal_handle.is_cancel_requested:
                        await self.set_scan_pose(goal_handle, float(self.get_parameter('scan_pitch').value))
                        success = await self.move_to_block_estimate(goal_handle)
                    else:
                        success = False
                if success and not goal_handle.is_cancel_requested:
                    success = await self.move_to_block_in_sight(goal_handle)
                if success and not goal_handle.is_cancel_requested:
                    success = await self.pick_block(goal_handle)

            if (success and mode in ('place', 'both') and
                    not goal_handle.is_cancel_requested):
                success = await self.move_to_place_position(goal_handle)
                if success and not goal_handle.is_cancel_requested:
                    success = await self.place_block(goal_handle)

            if goal_handle.is_cancel_requested:
                self.state = SequencerState.WAITING_FOR_INPUT
                self.publish_feedback(goal_handle, 'Operation canceled')
                goal_handle.canceled()
            elif not success:
                self.state = SequencerState.FAILED
                goal_handle.abort()
                result.error_occured = True
            else:
                self.state = SequencerState.DONE
                status_msg = ('Pickup complete; arm stowed' if mode == 'pick'
                              else 'Delivery complete; arm stowed')
                self.publish_feedback(goal_handle, status_msg)
                goal_handle.succeed()
                result.succeeded = True
        except Exception as error:
            self.get_logger().error(str(error))
            self.state = SequencerState.FAILED
            self.publish_feedback(goal_handle, str(error))
            goal_handle.abort()
            result.error_occured = True
        finally:
            self.delivery_goal = None
            self.estimated_cup_xy = None
        return result

    async def stow_arm(self, goal_handle):
        if not self.stow_client.server_is_ready():
            raise RuntimeError('Arm stow server is not ready')
        self.publish_feedback(goal_handle, 'Returning arm to default position')
        handle = await self.stow_client.send_goal_async(Move.Goal())
        if not handle.accepted:
            raise RuntimeError('Arm stow goal rejected')
        self.arm_goal = handle
        try:
            if goal_handle.is_cancel_requested:
                handle.cancel_goal_async()
            response = await handle.get_result_async()
            if goal_handle.is_cancel_requested:
                return False
            if response.status != GoalStatus.STATUS_SUCCEEDED or not response.result.succeeded or response.result.error_occured:
                raise RuntimeError(f'Arm stow failed: status {response.status}')
            self.pending_detections.clear()
            self.block_locations = {color: None for color in self.block_locations}
            self.approach_block = None
            self.scan_ready_stamp = self.get_clock().now()
            self.state = SequencerState.MOVING_TO_BLOCK_ESTIMATE
            self.publish_feedback(goal_handle, 'Arm stowed; starting navigation')
            return True
        finally:
            self.arm_goal = None

    async def set_scan_pose(self, goal_handle, pitch):
        if self.navigation_goal is not None:
            raise RuntimeError('Cannot scan while navigation is active')
        if goal_handle.is_cancel_requested:
            return False
        self.scan_ready_stamp = None
        self.pending_detections.clear()
        self.block_locations[self.target_color] = None
        self.approach_block = None
        self.local_samples.clear()
        if not self.scan_client.server_is_ready():
            raise RuntimeError('Scan pose action server is not ready')
        target = Move.Goal(x=0.18, y=0.02, z=0.32, roll=0.0, pitch=pitch)
        inverse_kinematics(target)
        self.publish_feedback(goal_handle, f'Moving arm to scan pitch {pitch:.1f} deg')
        handle = await self.scan_client.send_goal_async(target)
        if not handle.accepted:
            raise RuntimeError('Scan pose rejected')
        self.arm_goal = handle
        try:
            if goal_handle.is_cancel_requested:
                handle.cancel_goal_async()
            response = await handle.get_result_async()
            if goal_handle.is_cancel_requested:
                return False
            if response.status != GoalStatus.STATUS_SUCCEEDED or not response.result.succeeded or response.result.error_occured:
                raise RuntimeError(f'Scan pose failed: status {response.status}')
            self._scan_pitch = pitch
            self.scan_ready_stamp = self.get_clock().now()
            return True
        finally:
            self.arm_goal = None

    async def scan_for_cup(self, goal_handle, close_first=True):
        pitches = [float(self.get_parameter('close_scan_pitch').value),
                   float(self.get_parameter('scan_pitch').value)]
        if not close_first:
            pitches.reverse()
        self.state = SequencerState.MOVING_TO_BLOCK_ESTIMATE
        for pitch in pitches:
            if not await self.set_scan_pose(goal_handle, pitch):
                return False
            self.publish_feedback(goal_handle, f'Scanning for cup at pitch {pitch:.1f} deg')
            if await self._wait_for_cup_detection(goal_handle, 5.0):
                self.publish_feedback(goal_handle, f'Fresh cup found at scan pitch {pitch:.1f} deg')
                return True
        return False

    def _start_navigation_progress(self):
        self._nav_progress_best = float('inf')
        self._nav_progress_time = time.monotonic()
        self._nav_stall_reason = None

    def _observe_navigation_progress(self, distance):
        if not math.isfinite(distance) or distance <= 0.0:
            return
        delta = float(self.get_parameter('nav_min_progress').value)
        if distance < self._nav_progress_best - delta:
            self._nav_progress_best = distance
            self._nav_progress_time = time.monotonic()
        timeout = float(self.get_parameter('nav_stall_timeout').value)
        if (timeout > 0 and time.monotonic() - self._nav_progress_time > timeout
                and self._nav_stall_reason is None and self.navigation_goal is not None):
            self._nav_stall_reason = (
                f'Nav2 made less than {delta:.2f} m progress in {timeout:.1f} s '
                f'(distance remaining {distance:.2f} m)')
            self.get_logger().error(self._nav_stall_reason)
            self.navigation_goal.cancel_goal_async()

    async def _wait_for_cup_detection(self, goal_handle, timeout_sec=8.0):
        # ROS2 executor-aware wait: timers wake a rclpy Future; does not block
        # subscriptions while waiting for a cup at the staging position.
        done = Future(executor=self.executor)
        deadline = time.monotonic() + timeout_sec

        def poll():
            if done.done():
                return
            if goal_handle.is_cancel_requested:
                done.set_result(False)
                return
            if self.get_block_position('map') is not None:
                done.set_result(True)
                return
            if time.monotonic() >= deadline:
                done.set_result(False)

        timer = self.create_timer(0.1, poll)
        try:
            poll()
            return await done
        finally:
            self.destroy_timer(timer)

    async def move_to_block_estimate(self, goal_handle):
        # Stop estimate navigation when a recent matching block is detected.
        self.delivery_goal = goal_handle
        self.state = SequencerState.MOVING_TO_BLOCK_ESTIMATE
        estimated_x = goal_handle.request.estimated_x
        estimated_y = goal_handle.request.estimated_y
        self.target_color = goal_handle.request.block_color.lower()
        self.block_found = False
        self.navigation_goal = None
        try:
            if goal_handle.is_cancel_requested:
                return False
            if not self.navigation_client.server_is_ready():
                raise RuntimeError('Navigation server is not ready')
            self.publish_feedback(goal_handle, 'Moving toward the pickup estimate')

            # NEVER command the robot to the physical cup center. Approach a
            # staging point from the current robot side, facing the estimate.
            robot_tf = self.tf_buffer.lookup_transform('map', 'base_footprint', Time())
            rx = robot_tf.transform.translation.x
            ry = robot_tf.transform.translation.y
            distance = math.hypot(estimated_x - rx, estimated_y - ry)
            stage_distance = float(self.get_parameter('cup_estimate_standoff').value)
            clearance = float(self.get_parameter('cup_min_center_clearance').value)
            if not (math.isfinite(stage_distance) and stage_distance > clearance > 0.0):
                raise ValueError('cup_estimate_standoff must exceed cup_min_center_clearance > 0')
            # A visible, recently detected cup does not need an additional
            # estimate-only Nav2 goal. The next phase computes a separate
            # collision-aware approach waypoint from its measured location.
            # This avoids an unnecessary (and possibly lethal-costmap) staging
            # waypoint when the cup is already visible from the current pose.
            visible = self.get_block_position('map')
            if visible is not None:
                self.get_logger().info(
                    f'Cup visible near map ({visible.point.x:.2f}, '
                    f'{visible.point.y:.2f}); skipping estimate-only navigation')
                self.block_found = True
                self.state = SequencerState.MOVING_TO_BLOCK_IN_SIGHT
                self.publish_feedback(goal_handle,
                    'Matching cup already visible; proceeding to measured stand-off')
                return True
            if distance <= stage_distance:
                # Already at the staging distance; don't drive into the cup.
                self.get_logger().info(
                    f'Cup estimate distance {distance:.2f} m is within '
                    f'{stage_distance:.2f} m staging radius; no base movement requested yet')
                self.publish_feedback(goal_handle,
                                      'Inside cup staging distance; waiting for detection')
                if await self._wait_for_cup_detection(goal_handle):
                    self.block_found = True
                    self.state = SequencerState.MOVING_TO_BLOCK_IN_SIGHT
                    return True
                raise RuntimeError('Near cup estimate but no matching recent cup detection; refusing blind approach')
            if await self._wait_for_cup_detection(goal_handle, 2.0):
                self.block_found = True
                self.state = SequencerState.MOVING_TO_BLOCK_IN_SIGHT
                return True
            if not self.path_client.server_is_ready():
                raise RuntimeError('Nav2 path planner is not ready')
            for extra, angle in ((0.0, 0.0), (0.0, 25.0), (0.0, -25.0),
                                 (0.10, 0.0), (0.10, 35.0), (0.10, -35.0)):
                if goal_handle.is_cancel_requested:
                    return False
                if self.get_block_position('map') is not None:
                    self.block_found = True
                    self.state = SequencerState.MOVING_TO_BLOCK_IN_SIGHT
                    return True
                robot_tf = self.tf_buffer.lookup_transform('map', 'base_footprint', Time())
                rx = robot_tf.transform.translation.x
                ry = robot_tf.transform.translation.y
                yaw = math.atan2(estimated_y - ry, estimated_x - rx) + math.radians(angle)
                radius = stage_distance + extra
                nav_goal = NavigateToPose.Goal()
                nav_goal.pose.header.frame_id = 'map'
                nav_goal.pose.header.stamp = self.get_clock().now().to_msg()
                nav_goal.pose.pose.position.x = estimated_x - radius * math.cos(yaw)
                nav_goal.pose.pose.position.y = estimated_y - radius * math.sin(yaw)
                nav_goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
                nav_goal.pose.pose.orientation.w = math.cos(yaw / 2.0)
                self.get_logger().info(
                    f'Cup staging candidate: ({nav_goal.pose.pose.position.x:.2f}, '
                    f'{nav_goal.pose.pose.position.y:.2f}), stand-off={radius:.2f} m')
                plan = ComputePathToPose.Goal()
                plan.goal = nav_goal.pose
                plan.use_start = False
                plan.planner_id = 'GridBased'
                planner = await self.path_client.send_goal_async(plan)
                if not planner.accepted:
                    self.get_logger().warn('Staging path request rejected')
                    continue
                if goal_handle.is_cancel_requested:
                    await planner.cancel_goal_async()
                    return False
                planned = await planner.get_result_async()
                if goal_handle.is_cancel_requested:
                    return False
                poses = planned.result.path.poses
                if planned.status != GoalStatus.STATUS_SUCCEEDED or not poses:
                    self.get_logger().warn(f'Staging path unavailable: status {planned.status}')
                    continue
                if any(math.hypot(p.pose.position.x - estimated_x,
                                  p.pose.position.y - estimated_y) < clearance for p in poses):
                    self.get_logger().warn('Staging path violates estimated cup clearance')
                    continue
                if self.get_block_position('map') is not None:
                    self.block_found = True
                    self.state = SequencerState.MOVING_TO_BLOCK_IN_SIGHT
                    return True
                nav_goal.pose.header.stamp = self.get_clock().now().to_msg()
                self._start_navigation_progress()
                nav_handler = await self.navigation_client.send_goal_async(
                    nav_goal, feedback_callback=self.navigation_feedback_callback)
                if not nav_handler.accepted:
                    self.get_logger().warn('Staging navigation goal rejected')
                    continue
                self.navigation_goal = nav_handler
                if goal_handle.is_cancel_requested:
                    nav_handler.cancel_goal_async()
                self.navigation_feedback_callback(None)
                nav_response = await nav_handler.get_result_async()
                self.navigation_goal = None
                if goal_handle.is_cancel_requested:
                    return False
                if self._nav_stall_reason:
                    raise RuntimeError(self._nav_stall_reason)
                if self.get_block_position('map') is not None:
                    self.block_found = True
                    self.state = SequencerState.MOVING_TO_BLOCK_IN_SIGHT
                    return True
                self.block_found = False
                if nav_response.status not in (GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_ABORTED, GoalStatus.STATUS_CANCELED):
                    raise RuntimeError(f'Unexpected staging navigation status {nav_response.status}')
                self.get_logger().info(f'Staging navigation ended with status {nav_response.status}; checking for cup')
                if await self._wait_for_cup_detection(goal_handle, 3.0):
                    self.block_found = True
                    self.state = SequencerState.MOVING_TO_BLOCK_IN_SIGHT
                    return True
                if nav_response.status == GoalStatus.STATUS_CANCELED:
                    raise RuntimeError('Staging navigation canceled without a fresh cup detection')
            raise RuntimeError('No usable staging waypoint with a fresh cup detection')
        except Exception as e:
            self.get_logger().error(str(e))
            self.state = SequencerState.FAILED
            self.publish_feedback(goal_handle, str(e))
            return False
        finally:
            self.navigation_goal = None

    async def move_to_block_in_sight(self, goal_handle):
        for attempt in range(5):
            self._approach_replan = False
            self._tracking_lost = False
            self._approach_waypoint = None
            self._stop_due_to_clearance = False
            if not await self.scan_for_cup(goal_handle, close_first=True):
                self.publish_feedback(goal_handle, 'Cup not visible in either stationary scan pose')
                return False
            success = await self._approach_once(goal_handle)
            if not success:
                return False
            if not self._approach_replan and not self._tracking_lost:
                return True
            self.publish_feedback(goal_handle, f'Approach stopped; rescanning ({attempt + 1}/5)')
        self.publish_feedback(goal_handle, 'Approach recovery limit reached; stopping')
        return False

    async def _approach_once(self, goal_handle):
        self.delivery_goal = goal_handle
        self.state = SequencerState.MOVING_TO_BLOCK_IN_SIGHT
        self.target_color = goal_handle.request.block_color.lower()
        self.block_in_range = False
        self.approach_block = None
        # Do not publish a raw arm pose here. The previous self.publish(pose)
        # called a nonexistent method (and pose was a Python list), aborting
        # FindAndPick before the final approach even started.
        try:
            if goal_handle.is_cancel_requested:
                return False
            if not self.navigation_client.server_is_ready():
                raise RuntimeError('Navigation server is not ready')

            if not await self._wait_for_cup_detection(goal_handle):
                self._tracking_lost = True
                return True
            color = goal_handle.request.block_color.lower()
            detection = self.block_locations.get(color)
            if detection is None:
                raise RuntimeError(f'No {color} block detection available')
            image_time = Time.from_msg(detection.header.stamp, clock_type=self.get_clock().clock_type)
            age = (self.get_clock().now() - image_time).nanoseconds / 1e9
            if not 0.0 <= age <= float(self.get_parameter('cup_detection_max_age').value):
                raise RuntimeError('Block detection is stale')

            point = PointStamped()
            point.header, point.point = detection.header, detection.position
            transform = self.tf_buffer.lookup_transform(
                'map', detection.header.frame_id, image_time)
            block = do_transform_point(point, transform).point
            if not all(math.isfinite(v) for v in (block.x, block.y, block.z)):
                raise RuntimeError('Block position is invalid')
            if self.get_block_position('odom') is None:
                raise RuntimeError('Cannot track the detected cup in odom')

            robot = self.tf_buffer.lookup_transform(
                'map', 'base_footprint', Time()).transform.translation
            yaw = math.atan2(block.y - robot.y, block.x - robot.x)
            stand_off = float(self.get_parameter('cup_approach_standoff').value)
            if not math.isfinite(stand_off) or stand_off <= float(self.get_parameter('cup_min_center_clearance').value):
                raise ValueError('cup_approach_standoff must be positive and finite')
            distance_to_block = math.hypot(block.x - robot.x, block.y - robot.y)
            min_clearance = float(self.get_parameter('cup_min_center_clearance').value)
            if distance_to_block < min_clearance:
                raise RuntimeError(
                    f'Cup at {distance_to_block:.2f} m from base origin, below '
                    f'{min_clearance:.2f} m minimum clearance; do not drive closer')

            # Avoid planning a pickup waypoint behind the robot when already
            # closer to the block than the desired stand-off distance.
            # First try picking from the current pose, using the same IK and
            # reach checks that determine when to cancel a moving approach.
            try:
                immediate_target = self.get_pick_target()
            except ValueError:
                pass
            else:
                self.block_in_range = True
                self.publish_feedback(goal_handle,
                                      'Already within pickup reach; skipping approach navigation')
                self.state = SequencerState.PICKING_BLOCK
                return True

            if distance_to_block <= stand_off:
                raise RuntimeError(
                    f'Block is only {distance_to_block:.2f} m away, inside the '
                    f'{stand_off:.2f} m approach stand-off, but IK cannot reach '
                    'it. Refusing a navigation goal behind the robot. '
                    'Check lateral offset, detection coordinates and arm reach.')

            nav_goal = NavigateToPose.Goal()
            nav_goal.pose.header.frame_id = 'map'
            nav_goal.pose.header.stamp = self.get_clock().now().to_msg()
            nav_goal.pose.pose.position.x = block.x - stand_off * math.cos(yaw)
            nav_goal.pose.pose.position.y = block.y - stand_off * math.sin(yaw)
            nav_goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
            nav_goal.pose.pose.orientation.w = math.cos(yaw / 2.0)
            self.get_logger().info(
                f'Final cup approach: base-to-cup={distance_to_block:.2f} m; '
                f'goal=({nav_goal.pose.pose.position.x:.2f}, '
                f'{nav_goal.pose.pose.position.y:.2f}), '
                f'cup stand-off={stand_off:.2f} m')
            # Plan once: replanning this short approach can create a large loop.
            self._approach_waypoint = (block.x, block.y)
            self._approach_started = time.monotonic()
            nav_goal.behavior_tree = os.path.join(
                get_package_share_directory('delivery_sequencer'),
                'behavior_trees', 'approach_block.xml')

            self._start_navigation_progress()
            nav_handle = await self.navigation_client.send_goal_async(
                nav_goal, feedback_callback=self.navigation_feedback_callback)
            if not nav_handle.accepted:
                raise RuntimeError('Approach navigation was rejected')

            self.navigation_goal = nav_handle
            if goal_handle.is_cancel_requested:
                nav_handle.cancel_goal_async()
            self.publish_feedback(goal_handle, 'Approaching the detected block')
            self.navigation_feedback_callback(None)
            response = await nav_handle.get_result_async()
            if goal_handle.is_cancel_requested:
                return False
            # Nav2 can abort at close range even when the block is reachable.
            # Navigation success alone is NOT permission to pick: only a fresh,
            # valid arm target that passes IK and spare-reach checks is.
            if self._nav_stall_reason:
                raise RuntimeError(self._nav_stall_reason)
            if self.state == SequencerState.FAILED:
                raise RuntimeError('Approach stopped: minimum cup safety clearance violated')

            if (self._approach_replan or self._tracking_lost) and response.status in (GoalStatus.STATUS_CANCELED, GoalStatus.STATUS_SUCCEEDED):
                return True
            if response.status == GoalStatus.STATUS_SUCCEEDED:
                self.get_logger().info('Approach goal reached; acquiring fresh local grasp')
            elif response.status == GoalStatus.STATUS_CANCELED and self.block_in_range:
                self.get_logger().info('Approach canceled because block entered arm reach')
            else:
                raise RuntimeError(
                    f'Approach navigation ended with unexpected status {response.status}')

            self.state = SequencerState.PICKING_BLOCK
            return True
        except Exception as error:
            self.get_logger().error(str(error))
            self.state = SequencerState.FAILED
            self.publish_feedback(goal_handle, str(error))
            return False
        finally:
            self.navigation_goal = None

    async def pick_block(self, goal_handle):
        self.delivery_goal = goal_handle
        self.state = SequencerState.PICKING_BLOCK
        self.target_color = goal_handle.request.block_color.lower()
        try:
            if goal_handle.is_cancel_requested:
                return False
            if not self.pick_client.server_is_ready():
                raise RuntimeError('Pick server is not ready')
            try:
                target = await self._fresh_local_pick_target(goal_handle)
            except RuntimeError:
                if goal_handle.is_cancel_requested:
                    return False
                if not await self.scan_for_cup(goal_handle, close_first=True):
                    raise RuntimeError('Cup not visible in either pickup scan pose')
                self.state = SequencerState.PICKING_BLOCK
                if self.get_block_position('odom') is None:
                    raise RuntimeError('Cannot associate rescanned cup in odom')
                target = await self._fresh_local_pick_target(goal_handle)
            if goal_handle.is_cancel_requested:
                return False
            self.get_logger().info(
                f'Pickup arm target (base_footprint): '
                f'x={target.x:.3f} m, y={target.y:.3f} m, z={target.z:.3f} m; '
                f'vertical_offset={self.get_parameter("pick_vertical_offset").value:.4f} m')
            self.publish_feedback(goal_handle, 'Picking the block')
            arm_handle = await self.pick_client.send_goal_async(
                target, feedback_callback=self.pick_feedback_callback)
            if not arm_handle.accepted:
                raise RuntimeError('Pick goal was rejected')

            self.arm_goal = arm_handle
            if goal_handle.is_cancel_requested:
                arm_handle.cancel_goal_async()
            response = await arm_handle.get_result_async()
            if goal_handle.is_cancel_requested:
                return False
            if (response.status != GoalStatus.STATUS_SUCCEEDED or
                    not response.result.succeeded or response.result.error_occured):
                raise RuntimeError(f'Pick failed: status={response.status}, succeeded={response.result.succeeded}, error={response.result.error_occured}; target=({target.x:.3f}, {target.y:.3f}, {target.z:.3f}), pitch={target.pitch:.1f}')

            self.state = SequencerState.MOVING_TO_PLACE_POSITION
            self.publish_feedback(goal_handle, 'Cup pickup action succeeded; arm stowed; ready for pyramid navigation')
            return True
        except Exception as error:
            self.get_logger().error(str(error))
            self.state = SequencerState.FAILED
            self.publish_feedback(goal_handle, str(error))
            return False
        finally:
            self.arm_goal = None

    async def move_to_place_position(self, goal_handle):
        self.delivery_goal = goal_handle
        self.state = SequencerState.MOVING_TO_PLACE_POSITION
        try:
            if goal_handle.is_cancel_requested:
                return False
            pose = self.get_parameter_or('delivery_pose').value
            if (pose is None or len(pose) != 3 or
                    not all(math.isfinite(v) for v in pose)):
                raise ValueError('Set delivery_pose to map [x, y, yaw radians]')
            if not self.navigation_client.server_is_ready():
                raise RuntimeError('Navigation server is not ready')

            x, y, yaw = pose
            radius = self.get_parameter('dropoff_radius').value
            if not math.isfinite(radius) or radius <= 0:
                raise ValueError('dropoff_radius must be positive and finite')
            inside_dropoff = False
            nav_handle = None

            def delivery_feedback(msg):
                nonlocal inside_dropoff
                current = msg.feedback.current_pose
                if (inside_dropoff or goal_handle.is_cancel_requested or
                        current.header.frame_id != 'map'):
                    return
                position = current.pose.position
                distance = math.hypot(position.x - x, position.y - y)
                if not math.isfinite(distance):
                    return
                self._observe_navigation_progress(distance)
                self.publish_feedback(goal_handle, f'Distance to drop-off: {distance:.2f} m')
                if distance <= radius:
                    inside_dropoff = True
                    if nav_handle is not None:
                        nav_handle.cancel_goal_async()

            target = NavigateToPose.Goal()
            target.pose.header.frame_id = 'map'
            target.pose.header.stamp = self.get_clock().now().to_msg()
            target.pose.pose.position.x = x
            target.pose.pose.position.y = y
            target.pose.pose.orientation.z = math.sin(yaw / 2.0)
            target.pose.pose.orientation.w = math.cos(yaw / 2.0)
            self.publish_feedback(goal_handle, 'Navigating to the delivery position')
            self._start_navigation_progress()
            nav_handle = await self.navigation_client.send_goal_async(
                target, feedback_callback=delivery_feedback)
            if not nav_handle.accepted:
                raise RuntimeError('Delivery navigation was rejected')

            self.navigation_goal = nav_handle
            if goal_handle.is_cancel_requested or inside_dropoff:
                nav_handle.cancel_goal_async()
            response = await nav_handle.get_result_async()
            if goal_handle.is_cancel_requested:
                return False
            if self._nav_stall_reason:
                raise RuntimeError(self._nav_stall_reason)
            stopped_at_dropoff = inside_dropoff and response.status == GoalStatus.STATUS_CANCELED
            current_tf = self.tf_buffer.lookup_transform('map', 'base_footprint', Time())
            actual_distance = math.hypot(current_tf.transform.translation.x - x,
                                         current_tf.transform.translation.y - y)
            if actual_distance > radius:
                raise RuntimeError(
                    f'Pyramid navigation ended with status {response.status}; '
                    f'robot is {actual_distance:.2f} m from destination '
                    f'(required <= {radius:.2f} m). Not placing cup.')
            rotation = current_tf.transform.rotation
            current_yaw = 2.0 * math.atan2(rotation.z, rotation.w)
            yaw_error = abs(math.atan2(math.sin(current_yaw-yaw),
                                       math.cos(current_yaw-yaw)))
            yaw_limit = float(self.get_parameter('dropoff_yaw_tolerance').value)
            if yaw_error > yaw_limit:
                raise RuntimeError(
                    f'At pyramid, but facing {math.degrees(yaw_error):.1f} deg '
                    f'away from required heading (limit {math.degrees(yaw_limit):.1f} deg); '
                    'not releasing cup')
            if response.status != GoalStatus.STATUS_SUCCEEDED and not stopped_at_dropoff:
                self.get_logger().warn(
                    f'Pyramid Nav2 status {response.status}, but robot is within '
                    f'verified {actual_distance:.2f} m position tolerance')

            self.state = SequencerState.PLACING_BLOCK
            self.publish_feedback(goal_handle, 'Reached the delivery position')
            return True
        except Exception as error:
            self.get_logger().error(str(error))
            self.state = SequencerState.FAILED
            self.publish_feedback(goal_handle, str(error))
            return False
        finally:
            self.navigation_goal = None

    async def place_block(self, goal_handle):
        self.delivery_goal = goal_handle
        self.state = SequencerState.PLACING_BLOCK
        try:
            if goal_handle.is_cancel_requested:
                return False
            pose = self.get_parameter_or('place_target').value
            if (pose is None or len(pose) != 5 or
                    not all(math.isfinite(v) for v in pose)):
                raise ValueError('Set place_target to arm [x, y, z, roll, pitch degrees]')
            if not self.place_client.server_is_ready():
                raise RuntimeError('Place server is not ready')

            x, y, z, roll, pitch = pose
            target = Move.Goal(x=x, y=y, z=z, roll=roll, pitch=pitch)
            self.publish_feedback(goal_handle, 'Placing the block')
            arm_handle = await self.place_client.send_goal_async(
                target, feedback_callback=self.place_feedback_callback)
            if not arm_handle.accepted:
                raise RuntimeError('Place goal was rejected')

            self.arm_goal = arm_handle
            if goal_handle.is_cancel_requested:
                arm_handle.cancel_goal_async()
            response = await arm_handle.get_result_async()
            if goal_handle.is_cancel_requested:
                return False
            if (response.status != GoalStatus.STATUS_SUCCEEDED or
                    not response.result.succeeded or response.result.error_occured):
                raise RuntimeError(f'Place failed: status={response.status}, succeeded={response.result.succeeded}, error={response.result.error_occured}; target=({x:.3f}, {y:.3f}, {z:.3f}), pitch={pitch:.1f}')

            self.state = SequencerState.DONE
            self.publish_feedback(goal_handle, 'Block placed; arm stowed')
            return True
        except Exception as error:
            self.get_logger().error(str(error))
            self.state = SequencerState.FAILED
            self.publish_feedback(goal_handle, str(error))
            return False
        finally:
            self.arm_goal = None

    def get_pick_target(self, block=None):
        if block is None:
            block = self.get_block_position('base_footprint')
        if block is None:
            raise ValueError('No recent block position available for picking')
        # Do not reach into a cup that's already inside the chassis clearance.
        planar = math.hypot(block.point.x, block.point.y)
        minimum = float(self.get_parameter('cup_min_center_clearance').value)
        if planar < minimum:
            raise ValueError(
                f'Cup at {planar:.2f} m is inside minimum base clearance '
                f'{minimum:.2f} m; stop, do not approach or pick')
        # Use the same calibrated target for the reach check and the pick.
        target = Move.Goal(
            x=block.point.x,
            y=block.point.y + float(self.get_parameter('pick_lateral_offset').value),
            # Positive y is robot-left.
            z=block.point.z + float(self.get_parameter('pick_vertical_offset').value),
            roll=0.0,
            pitch=float(self.get_parameter('pick_pitch').value))
        try:
            inverse_kinematics(target)
        except ValueError as error:
            raise ValueError(
                f'{error} IK target in base_footprint (cup={block.point.x:.3f}, {block.point.y:.3f}, {block.point.z:.3f}): '
                f'x={target.x:.3f}, y={target.y:.3f}, z={target.z:.3f}, '
                f'pitch={target.pitch:.1f}') from error
        # Check the spare reach, then send the arm the measured block position.
        try:
            inverse_kinematics(Move.Goal(
                x=target.x + PICKUP_REACH_MARGIN, y=target.y, z=target.z,
                roll=target.roll, pitch=target.pitch))
        except ValueError as error:
            raise ValueError('Too far from block for a reliable grip') from error
        return target

    async def _fresh_local_pick_target(self, goal_handle):
        if self.approach_block is None:
            raise RuntimeError('No tracked cup available for local association')
        reference = do_transform_point(self.approach_block, self.tf_buffer.lookup_transform(
            'base_footprint', 'odom', Time())).point
        self.local_reference = reference
        self.local_samples = []
        self.local_sample_start = None
        done = Future(executor=self.executor)
        start = time.monotonic()
        initial_pose = None

        def poll():
            nonlocal initial_pose
            if done.done():
                return
            if goal_handle.is_cancel_requested:
                done.set_result(None)
                return
            if time.monotonic() - start > 8.0:
                done.set_result(None)
                return
            if time.monotonic() - start < 0.5:
                return
            try:
                pose = self.tf_buffer.lookup_transform('odom', 'base_footprint', Time()).transform
                if initial_pose is None:
                    initial_pose = pose
                    self.local_reference = do_transform_point(self.approach_block, self.tf_buffer.lookup_transform(
                        'base_footprint', 'odom', Time())).point
                    self.local_sample_start = self.get_clock().now()
                    return
                a, b = initial_pose.translation, pose.translation
                qa, qb = initial_pose.rotation, pose.rotation
                dot = abs(qa.x*qb.x + qa.y*qb.y + qa.z*qb.z + qa.w*qb.w)
                if math.hypot(a.x-b.x, a.y-b.y) > 0.01 or 2*math.acos(min(1.0, dot)) > 0.03:
                    initial_pose = None
                    self.local_sample_start = None
                    self.local_samples.clear()
                    return
            except TransformException:
                initial_pose = None
                self.local_sample_start = None
                self.local_samples.clear()
                return
            now = self.get_clock().now().nanoseconds
            frames = {}
            for stamp, distance, point in self.local_samples:
                if not 0 <= now - stamp <= int(float(self.get_parameter('cup_detection_max_age').value) * 1e9):
                    continue
                if stamp not in frames or distance < frames[stamp][0]:
                    frames[stamp] = (distance, point)
            if len(frames) >= 5:
                points = [frames[k][1] for k in sorted(frames)[-5:]]
                center = Point(x=median([p.x for p in points]), y=median([p.y for p in points]), z=median([p.z for p in points]))
                if max(math.dist((p.x,p.y,p.z), (center.x,center.y,center.z)) for p in points) <= 0.04:
                    done.set_result(center)

        timer = self.create_timer(0.1, poll)
        try:
            point = await done
        finally:
            self.destroy_timer(timer)
            self.local_sample_start = None
            self.local_samples.clear()
        if point is None:
            raise RuntimeError('No stable fresh local CV cup position after approach')
        self.get_logger().info(f'Local CV median: x={point.x:.3f}, y={point.y:.3f}, z={point.z:.3f}')
        return self.get_pick_target(PointStamped(point=point))

    def get_block_position(self, target_frame):
        detection = self.block_locations.get(self.target_color)
        tracking = self.state in (SequencerState.MOVING_TO_BLOCK_IN_SIGHT,
                                  SequencerState.PICKING_BLOCK)
        try:
            now = self.get_clock().now()
            fresh = (detection is not None and
                     detection.color.lower() == self.target_color and
                     0.0 <= (now - Time.from_msg(detection.header.stamp, clock_type=self.get_clock().clock_type)).nanoseconds / 1e9 <= float(self.get_parameter('cup_detection_max_age').value))
            if fresh:
                point = PointStamped()
                point.header, point.point = detection.header, detection.position
                image_time = Time.from_msg(detection.header.stamp, clock_type=self.get_clock().clock_type)
                if tracking:
                    # Save a stationary point; never reuse old camera-relative XYZ.
                    try:
                        transform = self.tf_buffer.lookup_transform(
                            'odom', detection.header.frame_id, image_time)
                        point = do_transform_point(point, transform)
                        if not all(math.isfinite(v) for v in (
                                point.point.x, point.point.y, point.point.z)):
                            return None
                        point.header.stamp = detection.header.stamp
                        self.approach_block = point
                    except TransformException:
                        if self.approach_block is None:
                            raise
            elif tracking and self.approach_block is not None:
                point = self.approach_block
            else:
                return None

            # During pickup, account for movement since the camera observation.
            if tracking:
                point = self.approach_block
                age = (now - Time.from_msg(point.header.stamp, clock_type=self.get_clock().clock_type)).nanoseconds / 1e9
                if not 0.0 <= age <= float(self.get_parameter('cup_detection_max_age').value):
                    return None
                image_time = Time()
            if target_frame == point.header.frame_id:
                return point
            transform = self.tf_buffer.lookup_transform(
                target_frame, point.header.frame_id, image_time)
            transformed = do_transform_point(point, transform)
            if not all(math.isfinite(v) for v in (
                    transformed.point.x, transformed.point.y, transformed.point.z)):
                return None
            return transformed
        except TransformException as error:
            self.get_logger().warn(f'Waiting for block TF: {error}',
                                   throttle_duration_sec=5.0)
            return None

    def navigation_feedback_callback(self, feedback_msg):
        if feedback_msg is not None:
            if self.state in (SequencerState.MOVING_TO_BLOCK_ESTIMATE,
                              SequencerState.MOVING_TO_BLOCK_IN_SIGHT):
                if self.navigation_goal is not None:
                    self._observe_navigation_progress(feedback_msg.feedback.distance_remaining)
            status_msg = f'Distance remaining: {feedback_msg.feedback.distance_remaining:.2f} m'
            self.get_logger().info(
                status_msg, throttle_duration_sec=1.0)
            self.publish_feedback(self.delivery_goal, status_msg)

        if self.navigation_goal is None:
            return

        if self.state == SequencerState.MOVING_TO_BLOCK_IN_SIGHT:
            if self.block_in_range or self._stop_due_to_clearance or self._approach_replan or self._tracking_lost:
                return
            cup = self.get_block_position('base_footprint')
            if cup is not None:
                distance = math.hypot(cup.point.x, cup.point.y)
                minimum = float(self.get_parameter('cup_min_center_clearance').value)
                if distance <= minimum:
                    self._stop_due_to_clearance = True
                    self.state = SequencerState.FAILED
                    self.publish_feedback(self.delivery_goal,
                        f'Cup safety clearance violated ({distance:.2f} m <= {minimum:.2f} m); canceling navigation')
                    self.navigation_goal.cancel_goal_async()
                    return
            try:
                self.get_pick_target()
            except ValueError as error:
                self.get_logger().warn(str(error), throttle_duration_sec=2.0)
                if self.get_block_position('base_footprint') is None:
                    self._tracking_lost = True
                    self.publish_feedback(
                        self.delivery_goal, 'Lost cup tracking; stopping for stationary rescan')
                    self.navigation_goal.cancel_goal_async()
                elif self._approach_waypoint is not None and time.monotonic() - self._approach_started >= 1.0:
                    mapped = self.get_block_position('map')
                    if mapped is not None and math.hypot(mapped.point.x - self._approach_waypoint[0], mapped.point.y - self._approach_waypoint[1]) >= float(self.get_parameter('cup_replan_shift').value):
                        self._approach_replan = True
                        self.navigation_goal.cancel_goal_async()
                        self.publish_feedback(self.delivery_goal, 'Cup estimate changed; stopping to update approach')
                return
            self.block_in_range = True
            self.navigation_goal.cancel_goal_async()
            self.publish_feedback(
                self.delivery_goal, 'Block is inside pickup range; stopping approach')
            return

        if (self.state != SequencerState.MOVING_TO_BLOCK_ESTIMATE or
                self.block_found):
            return

        detection = self.block_locations.get(self.target_color)
        if detection is None:
            return
        age = (self.get_clock().now() -
               Time.from_msg(detection.header.stamp, clock_type=self.get_clock().clock_type)).nanoseconds / 1e9
        if not 0.0 <= age <= float(self.get_parameter('cup_detection_max_age').value):
            return

        self.navigation_goal.cancel_goal_async()
        self.block_found = True  # Prevent repeated cancellation requests.
        self.get_logger().info(
            f'{self.target_color} block detected; canceling estimate navigation')

    def pick_feedback_callback(self, feedback_msg):
        status_msg = f'Pick: {feedback_msg.feedback.status}'
        self.get_logger().info(status_msg, throttle_duration_sec=1.0)
        self.publish_feedback(self.delivery_goal, status_msg)

    def place_feedback_callback(self, feedback_msg):
        status_msg = f'Place: {feedback_msg.feedback.status}'
        self.get_logger().info(status_msg, throttle_duration_sec=1.0)
        self.publish_feedback(self.delivery_goal, status_msg)

    def publish_feedback(self, goal_handle, status_msg):
        if goal_handle is not None and goal_handle.is_active:
            goal_handle.publish_feedback(FindAndPick.Feedback(
                status=self.state.value, status_msg=status_msg))


def main():
    rclpy.init()
    node = Sequencer()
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
