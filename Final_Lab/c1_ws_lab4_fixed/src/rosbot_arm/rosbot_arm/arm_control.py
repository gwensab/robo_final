import math
import signal
import time

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.task import Future
from ros_robot_controller_msgs.msg import BusServoState, GetBusServoCmd, SetBusServoState
from ros_robot_controller_msgs.srv import GetBusServoState
from std_srvs.srv import Trigger
from tutorial_interfaces.msg import ForwardPos, Gripper
from tutorial_interfaces.srv import GetAngles


class ArmControl(Node):
    def __init__(self):
        super().__init__('arm_control')
        self.joints = [1, 2, 3, 4, 5, 10]
        self.shutting_down = False
        self.declare_parameter('read_timeout', 4.0)
        self.read_timeout = float(self.get_parameter('read_timeout').value)
        if not math.isfinite(self.read_timeout) or self.read_timeout <= 0:
            raise ValueError('read_timeout must be positive and finite')

        self.forwardControl = self.create_subscription(
            ForwardPos, 'forward_topic', self.forwardPose, 10)
        self.gripper_subscription = self.create_subscription(
            Gripper, 'gripper_topic', self.gripperControl, 10)
        self.servoPublisher = self.create_publisher(
            SetBusServoState, 'ros_robot_controller/bus_servo/set_state', 10)
        self.service_group = ReentrantCallbackGroup()
        self.servoStateClient = self.create_client(
            GetBusServoState, 'ros_robot_controller/bus_servo/get_state',
            callback_group=self.service_group)
        self.getAngleSrv = self.create_service(
            GetAngles, 'get_angles', self.getAngles, callback_group=self.service_group)
        self.stop_service = self.create_service(Trigger, 'stop_arm', self.stopArm)

    def setServos(self, duration, targets):
        if self.shutting_down:
            return
        if not math.isfinite(duration) or duration <= 0:
            self.get_logger().error('Servo duration must be positive and finite')
            return
        msg = SetBusServoState()
        msg.duration = float(duration)
        for servo_id, pulse in targets:
            # The driver applies each field only when its first element is 1.
            state = BusServoState()
            state.present_id = [1, int(servo_id)]
            state.position = [1, int(pulse)]
            msg.state.append(state)
        self.servoPublisher.publish(msg)

    def forwardPose(self, msg):
        if len(msg.ids) != len(msg.pulses):
            self.get_logger().error('ForwardPos ids and pulses must have equal lengths')
            return
        if any(joint not in self.joints for joint in msg.ids):
            self.get_logger().error('ForwardPos contains an unknown arm servo ID')
            return
        limits = {2: (125, 775), 10: (0, 650)}
        targets = []
        for joint, pulse in zip(msg.ids, msg.pulses):
            low, high = limits.get(joint, (0, 1000))
            targets.append((joint, min(max(pulse, low), high)))
        self.setServos(msg.duration, targets)

    def gripperControl(self, msg):
        self.setServos(msg.duration, [(10, min(msg.pulse, 650))])

    async def getAngles(self, request, response):
        if not self.servoStateClient.service_is_ready():
            self.get_logger().error('The robot controller joint-state service is unavailable')
            return response
        req = GetBusServoState.Request()
        for joint in self.joints:
            cmd = GetBusServoCmd()
            cmd.id = joint
            cmd.get_position = 1
            req.cmd.append(cmd)

        # Yield to the executor so command subscriptions and service replies can run.
        completion = Future()
        future = self.servoStateClient.call_async(req)

        def read_finished(read_future):
            if completion.done():
                return
            try:
                completion.set_result(read_future.result())
            except Exception as error:
                self.get_logger().error(f'Joint-state read failed: {error}')
                completion.set_result(None)

        def read_timed_out():
            if not completion.done():
                completion.set_result(None)

        future.add_done_callback(read_finished)
        timer = self.create_timer(self.read_timeout, read_timed_out)
        try:
            result = await completion
        finally:
            self.destroy_timer(timer)
            if not future.done():
                future.cancel()
        if result is None or not result.success:
            self.get_logger().error('No valid joint-state reply from the robot controller')
            return response

        for joint, state in zip(self.joints, result.state):
            if state.position and 0 <= int(state.position[0]) <= 1000:
                response.ids.append(joint)
                response.pulses.append(int(state.position[0]))
        return response

    def stopArm(self, request, response):
        if not self.servoPublisher.get_subscription_count():
            response.success = False
            response.message = 'The robot controller command subscriber is unavailable'
            return response
        msg = SetBusServoState()
        for joint in self.joints:
            state = BusServoState()
            state.present_id = [1, joint]
            state.stop = [1]
            msg.state.append(state)
        self.servoPublisher.publish(msg)
        response.success = True
        response.message = 'Stop command sent to the arm servos'
        return response


def main(args=None):
    stop_requested = False

    def request_stop(signum, frame):
        nonlocal stop_requested
        stop_requested = True

    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)
    node = ArmControl()
    try:
        while rclpy.ok() and not stop_requested:
            rclpy.spin_once(node, timeout_sec=0.1)
        if rclpy.ok():
            node.shutting_down = True
            node.stopArm(Trigger.Request(), Trigger.Response())
            # Allow DDS to deliver the final stop before destroying the publisher.
            deadline = time.monotonic() + 0.25
            while rclpy.ok() and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.05)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
