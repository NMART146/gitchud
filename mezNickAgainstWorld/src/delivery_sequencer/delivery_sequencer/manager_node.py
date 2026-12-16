#!/usr/bin/env python3
"""Three-cup pyramid supervisor for ROS2 Humble.

Reconstructed from the earlier pyramid workflow. Uses native ROS2 action clients
and rcl_interfaces parameter service; no rclpy.parameter_client dependency.
"""
import asyncio
import math
from pathlib import Path

import rclpy
from rclpy.action import ActionClient, ActionServer, GoalResponse, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from action_msgs.msg import GoalStatus
from rcl_interfaces.msg import Parameter as ParameterMsg, ParameterValue, ParameterType
from rcl_interfaces.srv import SetParameters
from rosbot_msgs.action import FindAndPick, StackCups
from rclpy.parameter import Parameter


class PyramidManager(Node):
    def __init__(self):
        super().__init__('manager_node')
        self.group = ReentrantCallbackGroup()
        self.declare_parameter('cup_color', 'red')
        self.declare_parameter('cup_estimates', Parameter.Type.DOUBLE_ARRAY)  # [x1,y1,x2,y2,x3,y3] map coordinates
        self.declare_parameter('pyramid_nav_pose', Parameter.Type.DOUBLE_ARRAY)  # [x,y,yaw] map coordinates
        self.declare_parameter('pyramid_arm_targets', Parameter.Type.DOUBLE_ARRAY)  # 3 x [x,y,z,roll,pitch]
        self.declare_parameter('start_pose', Parameter.Type.DOUBLE_ARRAY)  # optional, unused safety reference
        self.declare_parameter('start_tolerance', 0.50)
        self.find_client = ActionClient(self, FindAndPick, '/find_and_pick',
                                        callback_group=self.group)
        self.param_client = self.create_client(SetParameters,
                          '/sequencer/set_parameters', callback_group=self.group)
        self.active_child = None
        self.busy = False
        self.server = ActionServer(self, StackCups, '/stack_cups',
                  execute_callback=self.execute,
                  goal_callback=self.accept_goal,
                  cancel_callback=self.accept_cancel,
                  callback_group=self.group)
        self.get_logger().info('Pyramid manager ready: /stack_cups')

    def accept_goal(self, request):
        if not request.start or self.busy:
            return GoalResponse.REJECT
        self.busy = True
        return GoalResponse.ACCEPT

    def accept_cancel(self, goal_handle):
        if self.active_child is not None:
            self.active_child.cancel_goal_async()
        return CancelResponse.ACCEPT

    def feedback(self, handle, index, stage, message):
        msg = StackCups.Feedback()
        msg.cup_index = index
        msg.stage = stage
        msg.status_msg = message
        if handle.is_active:
            handle.publish_feedback(msg)
        self.get_logger().info(f'Cup {index} [{stage}]: {message}')

    def config(self):
        estimates = list(self.get_parameter('cup_estimates').value)
        nav = list(self.get_parameter('pyramid_nav_pose').value)
        targets = list(self.get_parameter('pyramid_arm_targets').value)
        if len(estimates) != 6 or len(nav) != 3 or len(targets) != 15:
            raise ValueError('Configure cup_estimates (6), pyramid_nav_pose (3), '
                             'pyramid_arm_targets (15) in config/pyramid.yaml')
        if not all(math.isfinite(float(v)) for v in estimates + nav + targets):
            raise ValueError('Pyramid coordinates must all be finite numbers')
        color = str(self.get_parameter('cup_color').value).lower()
        if not color:
            raise ValueError('cup_color must not be empty')
        return [float(v) for v in estimates], [float(v) for v in nav], \
               [float(v) for v in targets], color

    async def set_place_parameters(self, nav, target):
        # Native ROS2 service API (does not require rclpy.parameter_client).
        if not self.param_client.service_is_ready():
            ready = self.param_client.wait_for_service(
                                             timeout_sec=5.0)
            if not ready:
                raise RuntimeError('/sequencer/set_parameters is unavailable')
        req = SetParameters.Request()
        for name, values in [('delivery_pose', nav), ('place_target', target)]:
            param = ParameterMsg()
            param.name = name
            param.value = ParameterValue(
                type=ParameterType.PARAMETER_DOUBLE_ARRAY,
                double_array_value=list(values))
            req.parameters.append(param)
        response = await self.param_client.call_async(req)
        if len(response.results) != 2 or not all(r.successful for r in response.results):
            reasons = [r.reason for r in response.results if not r.successful]
            raise RuntimeError(f'Unable to configure sequencer: {reasons}')

    async def child_goal(self, outer, index, stage, mode, x, y, color):
        if outer.is_cancel_requested:
            raise asyncio.CancelledError()
        if not self.find_client.server_is_ready():
            ready = self.find_client.wait_for_server(
                                             timeout_sec=10.0)
            if not ready:
                raise RuntimeError('/find_and_pick action server unavailable')
        goal = FindAndPick.Goal()
        goal.estimated_x = x
        goal.estimated_y = y
        goal.block_color = color
        goal.mode = mode
        last_message = "No child feedback"
        def relay(message):
            nonlocal last_message
            last_message = message.feedback.status_msg
            self.feedback(outer, index, stage, message.feedback.status_msg)
        accepted = await self.find_client.send_goal_async(goal, feedback_callback=relay)
        if not accepted.accepted:
            raise RuntimeError(f'{stage} goal rejected')
        self.active_child = accepted
        try:
            if outer.is_cancel_requested:
                accepted.cancel_goal_async()
                raise asyncio.CancelledError()
            result = await accepted.get_result_async()
            if outer.is_cancel_requested:
                raise asyncio.CancelledError()
            if (result.status != GoalStatus.STATUS_SUCCEEDED or
                    not result.result.succeeded or result.result.error_occured):
                raise RuntimeError(f'{stage} failed: action status {result.status}; last feedback: {last_message}')
        finally:
            self.active_child = None

    async def execute(self, handle):
        result = StackCups.Result()
        try:
            estimates, nav, targets, color = self.config()
            for i in range(3):
                index = i + 1
                self.feedback(handle, index, 'cupScan_charles', 'Starting pickup')
                await self.child_goal(handle, index, 'cupGrab_chelsea', 'pick',
                                      estimates[2*i], estimates[2*i+1], color)
                if handle.is_cancel_requested:
                    raise asyncio.CancelledError()
                self.feedback(handle, index, 'drive_jimmy',
                              'Pickup action succeeded; navigating to pyramid via collision-aware Nav2')
                await self.set_place_parameters(nav, targets[5*i:5*i+5])
                await self.child_goal(handle, index, 'cupPlace_Josh', 'place',
                                      nav[0], nav[1], color)
            result.succeeded = True
            result.status_msg = 'Three-cup stacking sequence completed'
            handle.succeed()
        except asyncio.CancelledError:
            result.status_msg = 'Stacking canceled'
            if handle.is_active:
                handle.canceled()
        except Exception as error:
            result.error_occured = True
            result.status_msg = str(error)
            self.get_logger().error(str(error))
            if handle.is_active:
                handle.abort()
        finally:
            self.busy = False
        return result


def main(args=None):
    rclpy.init(args=args)
    node = PyramidManager()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
