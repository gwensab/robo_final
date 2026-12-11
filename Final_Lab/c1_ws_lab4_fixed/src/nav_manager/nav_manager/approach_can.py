"""Drive to the can once the arm sweep has located it.

Listens for the scan result on `can_detection` (tutorial_interfaces/BlockDetection,
position in the arm base frame). It works out a base_link pose that leaves the can
`standoff` metres straight ahead of the arm base (far enough for the camera to
re-scan it), converts that pose to the map
frame using the current map->base_link transform, and sends it to Nav2's
NavigateToPose action.

The can is also remembered in the map frame. The `close_in` service then drives
the last leg to `grasp_standoff`, and publishes where the can is relative to the
arm on `can_in_reach`.

The glove on `destination_detection` is remembered the same way, and
`close_in_dest` drives to `dest_standoff` from it and publishes `dest_in_reach`.

The robot must not move between the scan and this conversion, because the can
position is relative to where the robot stood when it scanned. The goal is
computed the moment the detection arrives, so just leave the base alone until
this node has logged the goal.

Parameters of note:
  dry_run        compute and log the goal (and publish it for RViz) without driving
  auto_approach  drive as soon as a fresh detection arrives (default off); otherwise
                 call the `approach_can` service (std_srvs/Trigger), which returns
                 only once the robot has arrived, failed, or timed out
"""
import math
import time

import rclpy
import tf2_geometry_msgs  # noqa: F401  (registers PoseStamped transforms)
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PointStamped, PoseStamped, Twist
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.task import Future
from rclpy.time import Time
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener
from tutorial_interfaces.msg import BlockDetection

from nav_manager.approach_geometry import follow_command, standoff_goal, turn_command


class ApproachCan(Node):
    def __init__(self):
        super().__init__('approach_can')

        self.declare_parameter('arm_base_xy', [0.0, 0.0])    # MEASURE: arm base in base_link, m
        self.declare_parameter('standoff', 0.75)             # arm base -> can for the re-scan, m
        self.declare_parameter('grasp_standoff', 0.34)       # arm base -> can for the pick, m
        self.declare_parameter('dest_standoff', 0.38)        # arm base -> glove for the handover, m
        self.declare_parameter('min_travel', 0.03)           # closer than this: don't bother driving
        self.declare_parameter('max_age', 30.0)              # ignore detections older than this, s
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('auto_approach', False)
        self.declare_parameter('dry_run', False)
        self.declare_parameter('navigation_timeout', 180.0)  # service gives up and cancels, s
        # close_in / close_in_dest: steer toward the remembered target, no Nav2 (it treats the
        # can as an obstacle and backs away from it).
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('drive_speed', 0.10)          # m/s
        self.declare_parameter('drive_min_speed', 0.07)      # below this the wheels stall
        self.declare_parameter('drive_tolerance', 0.02)      # stop this close to the standoff, m
        self.declare_parameter('drive_too_close', 0.05)      # closer than standoff-this: back up, m
        self.declare_parameter('drive_min_radius', 0.40)     # tightest turn the base can make, m
        self.declare_parameter('drive_max_bearing_deg', 60.0)  # more off-heading: refuse
        self.declare_parameter('drive_timeout', 30.0)
        # Three-point turn: when the target is further off than turn_trigger_deg, rock forward
        # and back (steering toward it) until it is within turn_align_deg, then drive in.
        self.declare_parameter('turn_enabled', True)
        self.declare_parameter('turn_trigger_deg', 35.0)
        self.declare_parameter('turn_align_deg', 15.0)
        self.declare_parameter('turn_min_range', 0.65)       # needs room: not used closer than this, m
        self.declare_parameter('turn_segment', 0.30)         # length of each forward or reverse move, m
        self.declare_parameter('turn_speed', 0.08)           # m/s
        # Hard lock for the turn. The Ackermann driver's real limit is 0.216 m / tan(30 deg) = 0.374 m.
        self.declare_parameter('turn_radius', 0.38)
        # Multiplies the commanded turn rate while going forward (+1) / reversing (-1 key).
        # The turn also measures its own heading change and flips a sign that turns the wrong way.
        self.declare_parameter('turn_forward_steer', 1.0)
        self.declare_parameter('turn_reverse_steer', 1.0)
        self.declare_parameter('turn_max_segments', 6)
        self.declare_parameter('turn_timeout', 60.0)

        self.tfBuffer = Buffer()
        self.tfListener = TransformListener(self.tfBuffer, self, spin_thread=True)
        self.navClient = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.goalPub = self.create_publisher(PoseStamped, 'can_approach_goal', 1)
        self.cmdPub = self.create_publisher(Twist, 'cmd_vel', 10)

        # transient_local to match can_finder's latched publisher
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        self.reachPub = self.create_publisher(BlockDetection, 'can_in_reach', latched)
        self.destReachPub = self.create_publisher(BlockDetection, 'dest_in_reach', latched)
        group = ReentrantCallbackGroup()
        self.create_subscription(BlockDetection, 'destination_detection', self.onDestination,
                                 latched, callback_group=group)
        self.create_subscription(BlockDetection, 'can_detection', self.onDetection, latched,
                                 callback_group=group)
        self.create_service(Trigger, 'approach_can', self.onApproach, callback_group=group)
        self.create_service(Trigger, 'close_in', self.onCloseIn, callback_group=group)
        self.create_service(Trigger, 'close_in_dest', self.onCloseInDest,
                            callback_group=group)

        self.pendingGoal = None
        self.inReach = False
        self.goalHandle = None
        self.arrival = None
        self.canMap = None
        self.destMap = None
        self.destHeight = 0.0
        self.get_logger().info('approach_can ready, waiting for a can_detection')

    def isStale(self, msg):
        age = (self.get_clock().now() - Time.from_msg(msg.header.stamp)).nanoseconds / 1e9
        limit = self.get_parameter('max_age').value
        if age > limit:
            self.get_logger().warn(
                f'Ignoring a detection that is {age:.0f} s old (max_age {limit:.0f} s)')
        return age > limit

    def toMap(self, msg):
        """The detection's position as a point in the map frame, or None."""
        p = self.get_parameter
        armX, armY = p('arm_base_xy').value
        point = PointStamped()
        point.header.frame_id = p('base_frame').value
        point.header.stamp = Time().to_msg()
        point.point.x, point.point.y = msg.position.x + armX, msg.position.y + armY
        try:
            return self.tfBuffer.transform(point, p('map_frame').value,
                                           timeout=Duration(seconds=1.0))
        except TransformException as error:
            self.get_logger().error(f'Cannot place the detection in the map: {error}')
            return None

    def onDestination(self, msg):
        if self.isStale(msg):
            return
        self.destMap = self.toMap(msg)
        self.destHeight = msg.position.z

    def onDetection(self, msg):
        p = self.get_parameter
        if self.isStale(msg):
            return
        self.canMap = self.toMap(msg)
        self.makeGoal(msg.position.x, msg.position.y, p('standoff').value)
        if self.pendingGoal is not None and p('auto_approach').value:
            self.sendGoal()

    def fromArm(self, remembered):
        """A remembered map point as (x, y) relative to the arm base now, or None."""
        p = self.get_parameter
        if remembered is None:
            return None
        remembered.header.stamp = Time().to_msg()
        try:
            point = self.tfBuffer.transform(remembered, p('base_frame').value,
                                            timeout=Duration(seconds=1.0))
        except TransformException as error:
            self.get_logger().error(f'Cannot locate the target from here: {error}')
            return None
        armX, armY = p('arm_base_xy').value
        return point.point.x - armX, point.point.y - armY

    def makeGoal(self, canX, canY, standoff):
        p = self.get_parameter
        self.pendingGoal = None
        self.inReach = False
        armX, armY = p('arm_base_xy').value
        result = standoff_goal(canX, canY, armX, armY, standoff)
        if result is None:
            self.get_logger().error('Can is on top of the arm base; ignoring detection')
            return
        x, y, yaw, travel = result
        if travel < p('min_travel').value:
            self.get_logger().info(
                f'Can is already in reach ({travel:.2f} m to go); not driving')
            self.inReach = True
            return

        goal = PoseStamped()
        goal.header.frame_id = p('base_frame').value
        goal.header.stamp = Time().to_msg()  # zero stamp: use the latest transform
        goal.pose.position.x, goal.pose.position.y = x, y
        goal.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.orientation.w = math.cos(yaw / 2.0)
        try:
            goal = self.tfBuffer.transform(goal, p('map_frame').value,
                                           timeout=Duration(seconds=1.0))
        except TransformException as error:
            self.get_logger().error(
                f'No {p("map_frame").value}->{p("base_frame").value} transform ({error}). '
                'Is localization running and is the initial pose set?')
            return

        self.pendingGoal = goal
        self.goalPub.publish(goal)
        mapYaw = 2.0 * math.atan2(goal.pose.orientation.z, goal.pose.orientation.w)
        self.get_logger().info(
            f'Can at arm-frame ({canX:.2f}, {canY:.2f}); goal in map: '
            f'x={goal.pose.position.x:.2f} y={goal.pose.position.y:.2f} '
            f'yaw={math.degrees(mapYaw):.0f} deg ({travel:.2f} m to drive)')

    async def onApproach(self, request, response):
        return await self.closeInOn(response, self.canMap, 'standoff', None, '', 0.0)

    async def onCloseIn(self, request, response):
        return await self.closeInOn(response, self.canMap, 'grasp_standoff', self.reachPub,
                                    'yellow', 0.0)

    async def onCloseInDest(self, request, response):
        return await self.closeInOn(response, self.destMap, 'dest_standoff', self.destReachPub,
                                    'green', self.destHeight)

    async def closeInOn(self, response, remembered, standoff, publisher, color, height):
        target = self.fromArm(remembered)
        if target is None:
            response.success, response.message = False, 'No remembered target; scan first'
            return response
        # Track the target in the odometry frame while driving: it is smooth, whereas the map
        # pose from AMCL can jump as it updates.
        tracked = self.toOdom(remembered)
        if tracked is None:
            response.success, response.message = False, 'No odometry transform; is the base running?'
            return response
        p = self.get_parameter
        if p('turn_enabled').value and not p('dry_run').value:
            now = self.fromArm(tracked)
            if (now is not None and math.hypot(*now) >= p('turn_min_range').value
                    and abs(math.degrees(math.atan2(now[1], now[0]))) > p('turn_trigger_deg').value):
                ok, message = await self.turnToward(tracked)
                if not ok:
                    response.success, response.message = False, message
                    return response
        ok, message = await self.steerToward(tracked, p(standoff).value)
        if not ok:
            response.success, response.message = False, message
            return response
        target = self.fromArm(tracked)
        if target is None:
            response.success, response.message = False, 'Arrived but cannot locate the target'
            return response
        if publisher is not None:
            msg = BlockDetection()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = 'arm_base'
            msg.color = color
            msg.position.x, msg.position.y = float(target[0]), float(target[1])
            msg.position.z = float(height)
            publisher.publish(msg)
        response.success = True
        response.message = (f'{message}: target {target[0]:.2f} m ahead, '
                            f'{target[1]:+.2f} m left of the arm base')
        return response

    def toOdom(self, remembered):
        """A remembered map point re-expressed in the odometry frame, or None."""
        remembered.header.stamp = Time().to_msg()
        try:
            return self.tfBuffer.transform(remembered, self.get_parameter('odom_frame').value,
                                           timeout=Duration(seconds=1.0))
        except TransformException as error:
            self.get_logger().error(f'Cannot express the target in odometry: {error}')
            return None

    def odomXY(self):
        p = self.get_parameter
        try:
            t = self.tfBuffer.lookup_transform(p('odom_frame').value, p('base_frame').value, Time())
        except TransformException:
            return None
        return t.transform.translation.x, t.transform.translation.y

    def odomYaw(self):
        p = self.get_parameter
        try:
            t = self.tfBuffer.lookup_transform(p('odom_frame').value, p('base_frame').value, Time())
        except TransformException:
            return None
        q = t.transform.rotation
        return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))

    async def turnToward(self, tracked):
        """Three-point turn until `tracked` (an odom-frame point) is nearly straight ahead."""
        p = self.get_parameter
        done = Future()
        state = {'start': time.monotonic(), 'lost': 0, 'last': self.odomXY(), 'total': 0.0,
                 'direction': 1, 'travelled': 0.0, 'segments': 1, 'pause': 0.0,
                 'yaw': self.odomYaw(), 'leg_yaw': 0.0, 'want': 0.0,
                 'steer': {1: float(p('turn_forward_steer').value),
                           -1: float(p('turn_reverse_steer').value)}}
        self.get_logger().info('Target is well off to the side: starting a three-point turn')

        def tick():
            if done.done():
                return
            now = time.monotonic()
            if now - state['start'] > p('turn_timeout').value:
                done.set_result((False, 'Three-point turn timed out'))
                return
            target = self.fromArm(tracked)
            xy = self.odomXY()
            if target is None or xy is None or state['last'] is None:
                state['lost'] += 1
                state['last'] = xy or state['last']
                if state['lost'] >= 10:
                    done.set_result((False, 'Lost track of the target (no transform)'))
                return
            state['lost'] = 0
            step = math.hypot(xy[0] - state['last'][0], xy[1] - state['last'][1])
            state['last'] = xy
            state['travelled'] += step
            state['total'] += step
            yaw = self.odomYaw()
            if yaw is not None and state['yaw'] is not None:
                delta = math.atan2(math.sin(yaw - state['yaw']), math.cos(yaw - state['yaw']))
                state['leg_yaw'] += delta
            state['yaw'] = yaw
            if now < state['pause']:
                self.cmdPub.publish(Twist())
                return
            if now - state['start'] > 4.0 and state['total'] < 0.03:
                done.set_result((False, 'The base is not moving; check the wheels and cmd_vel'))
                return
            bearing = math.atan2(target[1], target[0])
            if state['want'] == 0.0:
                state['want'] = math.copysign(1.0, bearing)
            # The heading must turn toward the target on every leg. If this leg is turning the
            # other way, the driver reads this direction's steering the opposite way: flip it.
            if (state['travelled'] > 0.10 and state['leg_yaw'] * state['want'] < -math.radians(4)
                    and state['travelled'] < p('turn_segment').value):
                state['steer'][state['direction']] *= -1.0
                state['leg_yaw'] = 0.0
                self.get_logger().warn(
                    f'{"forward" if state["direction"] > 0 else "reverse"} leg turned away from '
                    f'the target; flipping its steering sign. Set turn_'
                    f'{"forward" if state["direction"] > 0 else "reverse"}_steer: '
                    f'{state["steer"][state["direction"]]:+.0f} to keep this.')
            status, direction, travelled, segments, speed, turn = turn_command(
                bearing, state['direction'], state['travelled'],
                state['segments'], p('turn_speed').value, p('turn_radius').value,
                p('turn_segment').value, p('turn_align_deg').value, p('turn_max_segments').value)
            if status == 'aligned':
                done.set_result((True, 'Aligned'))
                return
            if status == 'failed':
                done.set_result((False, 'Could not line up within the allowed three-point-turn moves'))
                return
            if direction != state['direction']:
                self.get_logger().info(f'turn move {segments}: '
                                       f'{"forward" if direction > 0 else "reverse"}')
                self.get_logger().info(f'  previous leg turned the heading '
                                       f'{math.degrees(state["leg_yaw"]):+.0f} deg')
                state.update(direction=direction, travelled=travelled, segments=segments,
                             pause=now + 0.6, leg_yaw=0.0)
                self.cmdPub.publish(Twist())
                return
            command = Twist()
            command.linear.x = float(speed)
            command.angular.z = float(turn * state['steer'][direction])
            self.cmdPub.publish(command)

        timer = self.create_timer(0.1, tick)
        try:
            ok, message = await done
        finally:
            self.destroy_timer(timer)
            self.cmdPub.publish(Twist())
        self.get_logger().info(f'Three-point turn: {message}')
        return ok, message

    async def steerToward(self, tracked, standoff):
        """Drive slowly, steering at `tracked` (an odom-frame point), until `standoff` from the arm."""
        p = self.get_parameter
        if p('dry_run').value:
            return True, 'dry_run is set: not driving'
        done = Future()
        state = {'start': time.monotonic(), 'lost': 0, 'origin': None, 'stalled_since': None}

        def tick():
            if done.done():
                return
            now = time.monotonic()
            if now - state['start'] > p('drive_timeout').value:
                done.set_result((False, 'Final approach timed out'))
                return
            target = self.fromArm(tracked)
            if target is None:
                state['lost'] += 1
                if state['lost'] >= 5:
                    done.set_result((False, 'Lost track of the target (no transform)'))
                return
            state['lost'] = 0
            status, speed, turn = follow_command(
                target[0], target[1], standoff, p('drive_tolerance').value,
                p('drive_too_close').value, p('drive_speed').value, p('drive_min_speed').value,
                p('drive_min_radius').value, p('drive_max_bearing_deg').value)
            if status == 'arrived':
                done.set_result((True, 'Arrived'))
                return
            if status == 'failed':
                done.set_result((False, f'Target is {math.degrees(math.atan2(target[1], target[0])):.0f}'
                                 ' deg off to the side; move the robot and scan again'))
                return
            # Stall check: commanding motion but the target distance is not changing.
            distance = math.hypot(*target)
            if state['origin'] is None or abs(distance - state['origin']) > 0.02:
                state['origin'], state['stalled_since'] = distance, now
            elif now - state['stalled_since'] > 3.0:
                done.set_result((False, 'The base is not moving; check the wheels and cmd_vel'))
                return
            self.get_logger().info(
                f'target {target[0]:.2f} ahead, {target[1]:+.2f} left; speed {speed:+.2f} '
                f'turn {turn:+.2f}', throttle_duration_sec=1.0)
            command = Twist()
            command.linear.x, command.angular.z = float(speed), float(turn)
            self.cmdPub.publish(command)

        timer = self.create_timer(0.1, tick)
        try:
            ok, message = await done
        finally:
            self.destroy_timer(timer)
            self.cmdPub.publish(Twist())
        self.get_logger().info(f'Final approach: {message}')
        return ok, message

    async def drive(self, response):
        if self.inReach:
            self.inReach = False
            response.success, response.message = True, 'Already within reach of the can'
            return response
        if self.pendingGoal is None:
            response.success = False
            response.message = 'No fresh can goal yet; run the can scan first'
            return response
        ok, message = self.sendGoal()
        if not ok or self.get_parameter('dry_run').value:
            response.success, response.message = ok, message
            return response

        # Wait here until onResult (or the timeout) completes the arrival future.
        arrival = self.arrival
        timeout = float(self.get_parameter('navigation_timeout').value)

        def timed_out():
            if not arrival.done():
                if self.goalHandle is not None:
                    self.goalHandle.cancel_goal_async()
                arrival.set_result((False, f'Navigation timed out after {timeout:.0f} s'))

        timer = self.create_timer(timeout, timed_out)
        try:
            ok, message = await arrival
        finally:
            self.destroy_timer(timer)
        self.pendingGoal = None
        response.success, response.message = ok, message
        return response

    def sendGoal(self):
        if self.get_parameter('dry_run').value:
            message = 'dry_run is set: goal computed and published, robot not sent'
            self.get_logger().info(message)
            return True, message
        if not self.navClient.server_is_ready():
            message = 'navigate_to_pose server not available; is Nav2 running?'
            self.get_logger().error(message)
            return False, message
        if self.goalHandle is not None:
            self.goalHandle.cancel_goal_async()  # a new detection replaces the old goal

        goal = NavigateToPose.Goal()
        goal.pose = self.pendingGoal
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        self.arrival = Future()
        future = self.navClient.send_goal_async(goal, feedback_callback=self.onFeedback)
        future.add_done_callback(self.onGoalResponse)
        self.get_logger().info('Sent navigation goal toward the can')
        return True, 'Navigation goal sent'

    def onFeedback(self, feedback):
        self.get_logger().info(
            f'{feedback.feedback.distance_remaining:.2f} m to the can approach pose',
            throttle_duration_sec=2.0)

    def onGoalResponse(self, future):
        handle = future.result()
        if handle is None or not handle.accepted:
            self.get_logger().error('Navigation goal rejected')
            self.finish(False, 'Navigation goal rejected')
            return
        self.goalHandle = handle
        handle.get_result_async().add_done_callback(self.onResult)

    def finish(self, ok, message):
        if self.arrival is not None and not self.arrival.done():
            self.arrival.set_result((ok, message))

    def onResult(self, future):
        self.goalHandle = None
        status = future.result().status
        if status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info('Arrived: can should be within the arm\'s reach. Re-scan before picking.')
            self.finish(True, 'Arrived')
        else:
            self.get_logger().error(f'Navigation ended with status {status}')
            self.finish(False, f'Navigation ended with status {status}')


def main():
    rclpy.init()
    node = ApproachCan()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
