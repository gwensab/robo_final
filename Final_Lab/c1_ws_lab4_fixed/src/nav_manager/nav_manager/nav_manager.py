#!/usr/bin/env python3

import math
import signal
import time
from enum import Enum

import rclpy
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.exceptions import ParameterUninitializedException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.signals import SignalHandlerOptions
from tutorial_interfaces.action import Pick, Place


class State(Enum):
    INIT = 1
    PICK = 2
    NAVIGATE = 3
    PLACE = 4
    DONE = 5
    FAILED = 6
    SEARCH_OBJECT = 7
    SEARCH_DESINATION = 8



class NavManager(Node):
    def __init__(self):
        super().__init__('nav_manager')
        self.state = State.INIT
        self.BUSY = False
        self.finished = False
        self.goal_handle = None
        self.send_future = None
        self.cancel_sent = False
        self.deadline = 0.0

        # Preserve the team's [map_x, map_y, heading_degrees] convention.
        self.declare_parameter('goal_position', Parameter.Type.DOUBLE_ARRAY)
        self.declare_parameter('block_position', [0.2, 0.0, 0.015])
        self.declare_parameter('drop_position', [0.2, 0.0, 0.05])
        self.declare_parameter('server_timeout', 30.0)
        self.declare_parameter('arm_timeout', 120.0)
        self.declare_parameter('navigation_timeout', 300.0)
        self.declare_parameter('cancel_timeout', 5.0)
        self.cancel_timeout = float(self.get_parameter('cancel_timeout').value)
        try:
            self.goal_pos = self.read_position('goal_position')
            self.block_pos = self.read_position('block_position')
            self.drop_pos = self.read_position('drop_position')
            for name in ('server_timeout', 'arm_timeout', 'navigation_timeout', 'cancel_timeout'):
                value = float(self.get_parameter(name).value)
                if not math.isfinite(value) or value <= 0:
                    raise ValueError(f'{name} must be positive and finite')
        except (ValueError, ParameterUninitializedException) as error:
            self.get_logger().error(
                f'{error}. Set the measured delivery coordinates in your parameter file.')
            self.state = State.FAILED
            self.finished = True
            return

        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.pick_client = ActionClient(self, Pick, 'pick')
        self.place_client = ActionClient(self, Place, 'place')
        self.deadline = time.monotonic() + self.get_parameter('server_timeout').value
        self.timer = self.create_timer(0.1, self.timer_callback)
        self.get_logger().info('Waiting for Pick, NavigateToPose, and Place servers')

    def read_position(self, name):
        values = self.get_parameter(name).value
        if values is None or len(values) != 3 or not all(math.isfinite(x) for x in values):
            raise ValueError(f'{name} must contain three finite numbers')
        return [float(value) for value in values]

    def timer_callback(self):
        if self.finished:
            return
        if self.state is State.FAILED:
            self.cancel_active_goal()
            if time.monotonic() >= self.deadline:
                self.get_logger().error(
                    'Cancellation was not confirmed. Check the robot before another run.')
                self.finished = True
            return
        if self.state is State.DONE:
            self.get_logger().info('Delivery complete: block placed and arm stowed')
            self.finished = True
            return
        if time.monotonic() >= self.deadline:
            self.fail(f'Timed out in {self.state.name}')
            return
        if self.BUSY:
            return
        if self.state is State.INIT:
            if all(client.server_is_ready() for client in (
                    self.pick_client, self.nav_client, self.place_client)):
                self.state = State.PICK
                self.deadline = time.monotonic() + self.get_parameter('server_timeout').value
            return
        if self.state is State.PICK:
            self.send_pick_goal()
        elif self.state is State.NAVIGATE:
            self.send_nav_goal()
        elif self.state is State.PLACE:
            self.send_place_goal()

    def send_pick_goal(self):
        goal = Pick.Goal()
        goal.target.x, goal.target.y, goal.target.z = self.block_pos
        self.send_action_goal(self.pick_client, goal, self.get_parameter('arm_timeout').value)

    def send_place_goal(self):
        goal = Place.Goal()
        goal.target.x, goal.target.y, goal.target.z = self.drop_pos
        self.send_action_goal(self.place_client, goal, self.get_parameter('arm_timeout').value)

    def send_nav_goal(self):
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = self.goal_pos[:2]
        yaw = math.radians(self.goal_pos[2])
        goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(yaw / 2.0)
        self.send_action_goal(
            self.nav_client, goal, self.get_parameter('navigation_timeout').value)

    def send_action_goal(self, client, goal, timeout):
        if not client.server_is_ready():
            # The timer's deadline also bounds a server disappearing between stages.
            return
        self.BUSY = True
        self.deadline = time.monotonic() + timeout
        self.goal_handle = None
        self.cancel_sent = False
        self.get_logger().info(f'Sending {self.state.name} goal')
        try:
            self.send_future = client.send_goal_async(goal, feedback_callback=self.feedback_callback)
            self.send_future.add_done_callback(self.goal_response_callback)
        except Exception as error:
            self.send_future = None
            self.fail(f'Could not send {self.state.name}: {error}')

    def feedback_callback(self, feedback_message):
        feedback = feedback_message.feedback
        if self.state in (State.PICK, State.PLACE):
            self.get_logger().info(
                f'{self.state.name}: {feedback.stage}', throttle_duration_sec=1.0)
        elif self.state is State.NAVIGATE:
            self.get_logger().info(
                f'Navigation distance remaining: {feedback.distance_remaining:.2f} m',
                throttle_duration_sec=2.0)

    def goal_response_callback(self, future):
        self.send_future = None
        try:
            handle = future.result()
            if handle is None or not handle.accepted:
                self.fail(f'{self.state.name} goal rejected')
                self.finished = True
                return
            self.goal_handle = handle
            result_future = handle.get_result_async()
            result_future.add_done_callback(self.result_callback)
            if self.state is State.FAILED:
                self.cancel_active_goal()
            else:
                self.get_logger().info(f'{self.state.name} goal accepted')
        except Exception as error:
            self.fail(f'Action response failed: {error}')

    def result_callback(self, future):
        self.goal_handle = None
        if self.state is State.FAILED:
            self.finished = True
            return
        try:
            wrapped = future.result()
            if wrapped.status != GoalStatus.STATUS_SUCCEEDED:
                self.fail(f'{self.state.name} ended with status {wrapped.status}')
                return
            if self.state in (State.PICK, State.PLACE) and not wrapped.result.success:
                self.fail(wrapped.result.message)
                return
        except Exception as error:
            self.fail(f'Action result failed: {error}')
            return

        self.get_logger().info(f'{self.state.name} succeeded')
        self.state = {
            State.PICK: State.NAVIGATE,
            State.NAVIGATE: State.PLACE,
            State.PLACE: State.DONE,
        }[self.state]
        self.BUSY = False
        self.deadline = time.monotonic() + self.get_parameter('server_timeout').value

    def cancel_active_goal(self):
        if self.goal_handle is not None and not self.cancel_sent:
            self.cancel_sent = True
            try:
                self.goal_handle.cancel_goal_async()
            except Exception as error:
                self.get_logger().error(f'Could not request cancellation: {error}')
        elif self.goal_handle is None and self.send_future is None:
            self.finished = True

    def fail(self, message):
        if self.state is State.FAILED:
            return
        self.get_logger().error(message)
        self.state = State.FAILED
        self.BUSY = False
        self.deadline = time.monotonic() + self.cancel_timeout
        self.cancel_active_goal()


def main(args=None):
    stop_requested = False

    def request_stop(signum, frame):
        nonlocal stop_requested
        stop_requested = True

    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)
    node = NavManager()
    try:
        while rclpy.ok() and not node.finished:
            if stop_requested:
                node.fail('Delivery interrupted by the operator')
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        failed = node.state is not State.DONE
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return int(failed)


if __name__ == '__main__':
    raise SystemExit(main())
