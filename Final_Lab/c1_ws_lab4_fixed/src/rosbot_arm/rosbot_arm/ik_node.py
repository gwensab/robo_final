import math
import signal
import time


import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.task import Future
from std_srvs.srv import Trigger

from tutorial_interfaces.action import Pick, Place
from tutorial_interfaces.msg import ForwardPos, Gripper, InversePos
from tutorial_interfaces.srv import GetAngles
from rosbot_arm import inverseKinematics

# Servo safety limits
# Joint 2 restricted to protect the screen
min_pulses = [0, 125, 0, 0, 0]
max_pulses = [1000, 775, 1000, 1000, 1000]


def angle_to_pulse(angle):
    perAngle = 500 / 120
    return 500 + angle * perAngle


def pulse_to_angle(pulse):
    perPulse = 120 / 500
    return (pulse - 500) * perPulse
        
        
class IKNode(Node):
    def __init__(self):
        super().__init__('ik_node')

        self.get_logger().info('init')

        self.inversePosSubscription = self.create_subscription(
            InversePos,
            'inverse_topic',
            self.inversePosCallback,
            10
        )

        self.get_logger().info('sub done')

        self.forwardPosPublisher = self.create_publisher(
            ForwardPos,
            'forward_topic',
            10
        )

        self.get_logger().info('pub done')

        self.jointIds = [1, 2, 3, 4, 5]

        self.arm_busy = False
        self.shutting_down = False
        self.declare_parameter('stow_pose', [0.15, 0.0, 0.22, 0.0, -60.0])
        self.declare_parameter('target_pitch', -90.0)
        self.declare_parameter('target_roll', 0.0)
        self.declare_parameter('hover_offset', 0.08)
        # > 0: work from the side with a level gripper (pick slides in; place is a handover).
        # 0: from above.
        self.declare_parameter('side_approach', 0.0)
        self.declare_parameter('handover_wait', 3.0)  # hold still before letting go, s
        self.declare_parameter('release_wait', 1.5)   # time to take the can away, s
        self.declare_parameter('move_duration', 2.0)
        self.declare_parameter('gripper_duration', 1.0)
        self.declare_parameter('settle_timeout', 8.0)
        self.declare_parameter('connection_timeout', 15.0)
        self.declare_parameter('service_timeout', 5.0)
        self.declare_parameter('position_tolerance', 20)
        self.declare_parameter('stow_tolerance', 10)
        self.declare_parameter('open_pulse', 600)
        self.declare_parameter('close_pulse', 300)
        self.gripper_pub = self.create_publisher(Gripper, 'gripper_topic', 10)
        self.action_group = ReentrantCallbackGroup()
        self.angles_client = self.create_client(
            GetAngles, 'get_angles', callback_group=self.action_group)
        self.stop_client = self.create_client(
            Trigger, 'stop_arm', callback_group=self.action_group)
        self.pick_server = ActionServer(
            self, Pick, 'pick', self.execute_pick,
            goal_callback=self.accept_arm_goal, cancel_callback=self.cancel_arm_goal,
            callback_group=self.action_group)
        self.place_server = ActionServer(
            self, Place, 'place', self.execute_place,
            goal_callback=self.accept_arm_goal, cancel_callback=self.cancel_arm_goal,
            callback_group=self.action_group)
        self.get_logger().info('Pick and Place action servers ready')


    def solvePulses(self, msg):
        if not all(math.isfinite(value) for value in (
                msg.x, msg.y, msg.z, msg.roll, msg.pitch)):
            self.get_logger().error('IK target must contain finite coordinates and angles')
            return None
        self.get_logger().info(f'solvePulses msg: {msg}')

        # Try both elbow configurations
        for vert in (1, -1):
            self.get_logger().info(
                f'Testing IK solution with vert={vert}'
            )

            jointAngles = inverseKinematics.solveIK(
                msg.x,
                msg.y,
                msg.z,
                msg.roll,
                msg.pitch,
                vert
            )

            if jointAngles is None:
                self.get_logger().warn(
                    f'IK returned None for vert={vert}'
                )
                continue

            self.get_logger().info(
                f'IK angles for vert={vert}: {jointAngles}'
            )

            # Convert mathematical joint angles to pulses
            pulses = [
                int(round(angle_to_pulse(angle)))
                for angle in jointAngles
            ]

            self.get_logger().info(
                f'IK pulses for vert={vert}: {pulses}'
            )

            # Report any individual limit violations
            for i, (pulse, lo, hi) in enumerate(
                zip(pulses, min_pulses, max_pulses)
            ):
                if not lo <= pulse <= hi:
                    self.get_logger().warn(
                        f'Joint {i + 1}: pulse {pulse} '
                        f'outside limits [{lo}, {hi}]'
                    )

            # Only accept safe servo commands
            if all(
                lo <= pulse <= hi
                for pulse, lo, hi in zip(
                    pulses,
                    min_pulses,
                    max_pulses
                )
            ):
                self.get_logger().info(
                    f'Valid IK solution found: {pulses}'
                )
                return pulses

            self.get_logger().warn(
                f'Pulses out of bounds for vert={vert}'
            )

        self.get_logger().error(
            'No valid IK solution found'
        )
        return None

    def inversePosCallback(self, msg):
        if self.arm_busy:
            self.get_logger().warn('Ignoring a manual IK command during an arm action')
            return
        if not math.isfinite(msg.duration) or msg.duration <= 0:
            self.get_logger().error('Arm move duration must be positive and finite')
            return
        self.get_logger().info(
            f'inversePosCallback msg: {msg}'
        )

        pulses = self.solvePulses(msg)

        if pulses is None:
            self.get_logger().error(
                'No valid pulses to publish'
            )
            return

        target = ForwardPos()
        target.ids = self.jointIds
        target.pulses = pulses
        target.duration = msg.duration

        self.forwardPosPublisher.publish(target)

        self.get_logger().info(
            f'Published ForwardPos with pulses: {pulses}'
        )



    def accept_arm_goal(self, request):
        values = (request.target.x, request.target.y, request.target.z)
        if self.arm_busy or self.shutting_down or not all(math.isfinite(value) for value in values):
            return GoalResponse.REJECT
        # Both action servers share this reservation and the same physical arm.
        self.arm_busy = True
        return GoalResponse.ACCEPT

    def cancel_arm_goal(self, goal_handle):
        return CancelResponse.ACCEPT

    async def execute_pick(self, goal_handle):
        return await self.execute_arm_goal(goal_handle, Pick)

    async def execute_place(self, goal_handle):
        return await self.execute_arm_goal(goal_handle, Place)

    def arm_move(self, pose):
        if len(pose) != 5:
            raise ValueError('An arm pose must be [x, y, z, roll_degrees, pitch_degrees]')
        request = InversePos()
        request.x, request.y, request.z, request.roll, request.pitch = map(float, pose)
        pulses = self.solvePulses(request)
        if pulses is None:
            raise ValueError(f'Unreachable arm pose or joint limit violation: {list(pose)}')
        return ForwardPos(
            ids=self.jointIds, pulses=pulses,
            duration=float(self.get_parameter('move_duration').value))

    def arm_commands(self, target, action_type):
        for name in ('hover_offset', 'move_duration', 'gripper_duration',
                     'settle_timeout', 'connection_timeout', 'service_timeout'):
            value = self.get_parameter(name).value
            if not math.isfinite(value) or value <= 0:
                raise ValueError(f'{name} must be positive and finite')
        for name in ('position_tolerance', 'stow_tolerance'):
            value = self.get_parameter(name).value
            if not 1 <= value <= 100:
                raise ValueError(f'{name} must be between 1 and 100 servo pulses')
        for name in ('open_pulse', 'close_pulse'):
            if not 0 <= self.get_parameter(name).value <= 650:
                raise ValueError(f'{name} must be between 0 and 650')

        for name in ('handover_wait', 'release_wait'):
            value = self.get_parameter(name).value
            if not math.isfinite(value) or value < 0:
                raise ValueError(f'{name} must be zero or more')

        roll = float(self.get_parameter('target_roll').value)
        pitch = float(self.get_parameter('target_pitch').value)
        offset = self.get_parameter('hover_offset').value
        back = float(self.get_parameter('side_approach').value)
        handover = action_type is Place and back > 0
        # Solve every endpoint before starting the sequence.
        hover = None if handover else self.arm_move(
            [target.x, target.y, target.z + offset, roll, pitch])
        contact = self.arm_move([target.x, target.y, target.z, roll, pitch])
        stow = self.arm_move(self.get_parameter('stow_pose').value)
        duration = float(self.get_parameter('gripper_duration').value)
        open_gripper = Gripper(pulse=self.get_parameter('open_pulse').value, duration=duration)
        close_gripper = Gripper(pulse=self.get_parameter('close_pulse').value, duration=duration)
        if handover:
            commands = [
                ('target', contact),
                ('hold', float(self.get_parameter('handover_wait').value)),
                ('release', open_gripper),
                ('let_go', float(self.get_parameter('release_wait').value))]
            # Back straight out if the arm can; near the inner limit, go to stow instead.
            reach = math.hypot(target.x, target.y)
            if reach > back:
                scale = (reach - back) / reach
                try:
                    commands.append(('retract', self.arm_move(
                        [target.x * scale, target.y * scale, target.z, roll, pitch])))
                except ValueError:
                    self.get_logger().info('No room to retract; going straight to stow')
            return commands + [('stow', stow)]
        approach = hover
        if action_type is Pick and back > 0:
            reach = math.hypot(target.x, target.y)
            if reach <= back:
                raise ValueError('Target is closer than side_approach')
            scale = (reach - back) / reach
            approach = self.arm_move(
                [target.x * scale, target.y * scale, target.z, roll, pitch])
        commands = [('approach', approach), ('target', contact)]
        if action_type is Pick:
            commands.insert(0, ('open', open_gripper))
            commands.append(('grasp', close_gripper))
        else:
            commands.append(('release', open_gripper))
        return commands + [('lift', hover), ('stow', stow)]

    async def pause(self, seconds):
        completion = Future()

        def wake():
            if not completion.done():
                completion.set_result(None)

        timer = self.create_timer(seconds, wake)
        try:
            await completion
        finally:
            self.destroy_timer(timer)

    def check_cancel(self, goal_handle):
        if self.shutting_down:
            raise InterruptedError('Arm node is shutting down')
        if goal_handle.is_cancel_requested:
            raise InterruptedError('Arm action canceled')
        if not rclpy.ok():
            raise RuntimeError('ROS is shutting down')

    async def wait_motion_time(self, duration, goal_handle):
        deadline = time.monotonic() + duration
        while time.monotonic() < deadline:
            self.check_cancel(goal_handle)
            await self.pause(min(0.1, max(0.001, deadline - time.monotonic())))
        self.check_cancel(goal_handle)

    async def call_arm_service(self, client, request, timeout, goal_handle=None):
        if not client.service_is_ready():
            raise RuntimeError('An arm controller service became unavailable')
        future = client.call_async(request)
        deadline = time.monotonic() + timeout
        try:
            while not future.done():
                if goal_handle is not None:
                    self.check_cancel(goal_handle)
                if time.monotonic() >= deadline:
                    raise RuntimeError('Timed out reading the arm controller service')
                await self.pause(0.05)
            response = future.result()
            if response is None:
                raise RuntimeError('The arm controller returned no response')
            return response
        finally:
            if not future.done():
                future.cancel()

    async def wait_for_controller(self, goal_handle):
        deadline = time.monotonic() + self.get_parameter('connection_timeout').value
        while not (self.forwardPosPublisher.get_subscription_count()
                   and self.gripper_pub.get_subscription_count()
                   and self.angles_client.service_is_ready()
                   and self.stop_client.service_is_ready()):
            self.check_cancel(goal_handle)
            if time.monotonic() >= deadline:
                raise RuntimeError('Start arm_control and the robot controller before arm actions')
            await self.pause(0.1)
        response = await self.call_arm_service(
            self.angles_client, GetAngles.Request(),
            self.get_parameter('service_timeout').value, goal_handle)
        if not set(self.jointIds).issubset(response.ids):
            raise RuntimeError('The robot controller could not read all five arm joints')

    async def run_arm_command(self, stage, command, goal_handle):
        self.check_cancel(goal_handle)
        if isinstance(command, float):  # a timed wait, arm held still
            await self.wait_motion_time(command, goal_handle)
            return
        is_pose = isinstance(command, ForwardPos)
        publisher = self.forwardPosPublisher if is_pose else self.gripper_pub
        if not publisher.get_subscription_count():
            raise RuntimeError('The arm command subscriber disconnected')
        publisher.publish(command)
        await self.wait_motion_time(command.duration, goal_handle)
        if not is_pose:
            # A grasped block can prevent the gripper from reaching its close pulse.
            return

        tolerance_name = 'stow_tolerance' if stage == 'stow' else 'position_tolerance'
        tolerance = self.get_parameter(tolerance_name).value
        deadline = time.monotonic() + self.get_parameter('settle_timeout').value
        while time.monotonic() < deadline:
            self.check_cancel(goal_handle)
            timeout = min(self.get_parameter('service_timeout').value,
                          max(0.01, deadline - time.monotonic()))
            response = await self.call_arm_service(
                self.angles_client, GetAngles.Request(), timeout, goal_handle)
            actual = dict(zip(response.ids, response.pulses))
            if all(joint in actual and abs(actual[joint] - pulse) <= tolerance
                   for joint, pulse in zip(command.ids, command.pulses)):
                return
            await self.pause(0.1)
        raise RuntimeError(f'Arm did not reach {stage} within the joint-position tolerance')

    async def execute_arm_goal(self, goal_handle, action_type):
        result = action_type.Result()
        motion_started = False
        try:
            commands = self.arm_commands(goal_handle.request.target, action_type)
            goal_handle.publish_feedback(action_type.Feedback(stage='waiting_for_controller'))
            await self.wait_for_controller(goal_handle)
            for stage, command in commands:
                self.get_logger().info(f'{action_type.__name__}: {stage}')
                goal_handle.publish_feedback(action_type.Feedback(stage=stage))
                motion_started = True
                await self.run_arm_command(stage, command, goal_handle)
            self.check_cancel(goal_handle)
            result.success = True
            result.message = 'Arm sequence complete and stow joint positions verified'
            goal_handle.succeed()
        except Exception as error:
            if motion_started:
                try:
                    stop = await self.call_arm_service(
                        self.stop_client, Trigger.Request(),
                        self.get_parameter('service_timeout').value)
                    if not stop.success:
                        self.get_logger().error(stop.message)
                except Exception as stop_error:
                    self.get_logger().error(f'Could not send arm stop: {stop_error}')
            result.success = False
            result.message = str(error)
            self.get_logger().error(result.message)
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
            else:
                goal_handle.abort()
        finally:
            self.arm_busy = False
        return result


def main(args=None):
    stop_requested = False

    def request_stop(signum, frame):
        nonlocal stop_requested
        stop_requested = True

    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)
    ik_node = IKNode()

    try:
        while rclpy.ok() and not (stop_requested and not ik_node.arm_busy):
            ik_node.shutting_down = stop_requested
            rclpy.spin_once(ik_node, timeout_sec=0.1)
    finally:
        ik_node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

