"""Run the can delivery: find the can, pick it up, and hand it to the green glove.

    1. SCAN        180 degree sweep for the yellow can              (can_finder: find_can)
    2. PICK        centre the arm, park short, re-find the can, drive in, grasp
                   (approach_can, rescan_can, close_in, pick action)
    3. FIND_DEST   sweep for the green glove while holding it   (can_finder: find_destination)
    4. HANDOVER    drive to the glove and offer the can            (close_in_dest, place action)

Place the can about 0.8-1.0 m from the robot's start, roughly ahead of it.

At the glove the arm holds still for ik_node's `handover_wait`, then opens.

Start with the `start_mission` service (std_srvs/Trigger), or set auto_start.
`stop_after` ends the run early ('scan', 'pick',
'find_dest') so each
stage can be tested on its own.

Run approach_can with auto_approach:=false; this node tells it when to drive.
"""
import math
import threading
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_srvs.srv import Trigger
from tutorial_interfaces.action import Pick, Place
from tutorial_interfaces.msg import BlockDetection, ForwardPos

from nav_manager.approach_geometry import handover_point

STAGES = ('scan', 'approach', 'pick', 'find_dest')


class MissionError(Exception):
    pass


def relative(msg):
    """Describe a detection relative to the robot (arm base frame: x ahead, y left)."""
    x, y = msg.position.x, msg.position.y
    bearing = math.degrees(math.atan2(y, x))
    side = 'left' if bearing >= 0 else 'right'
    return (f'{math.hypot(x, y):.2f} m away, {abs(bearing):.0f} deg to the {side} of straight '
            f'ahead (x={x:.2f} ahead, y={y:.2f} [+ is left], z={msg.position.z:.2f})')


class CanMission(Node):
    def __init__(self):
        super().__init__('can_mission')

        self.declare_parameter('auto_start', False)
        self.declare_parameter('stop_after', '')        # '', 'scan', 'approach', 'pick' or 'find_dest'
        self.declare_parameter('scan_attempts', 2)      # tries per scan before giving up
        self.declare_parameter('scan_timeout', 90.0)    # one scan service call, s
        self.declare_parameter('approach_timeout', 240.0)
        self.declare_parameter('pick_timeout', 120.0)
        self.declare_parameter('handover_gap', 0.05)    # gripper stops this short of the glove
        # Distances and heights (arm frame, m) a level gripper can reach.
        self.declare_parameter('handover_reach', [0.28, 0.34])
        self.declare_parameter('handover_height', [0.12, 0.32])
        self.declare_parameter('settle_after_scan_s', 1.0)  # let approach_can compute its goal
        # Height of the side grasp in the arm base frame: near the top of the can. Fixed,
        # because a level grasp only reaches a narrow band and the can stands on the floor.
        self.declare_parameter('grasp_z', 0.16)

        group = ReentrantCallbackGroup()
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        self.canMsg = None
        self.destMsg = None
        self.reachMsg = None
        self.destReachMsg = None
        self.create_subscription(BlockDetection, 'can_detection', self.onCan, latched,
                                 callback_group=group)
        self.create_subscription(BlockDetection, 'destination_detection', self.onDest, latched,
                                 callback_group=group)

        self.create_subscription(BlockDetection, 'can_in_reach', self.onReach, latched,
                                 callback_group=group)

        self.create_subscription(BlockDetection, 'dest_in_reach', self.onDestReach, latched,
                                 callback_group=group)
        self.armPub = self.create_publisher(ForwardPos, 'forward_topic', 10)

        self.findCan = self.create_client(Trigger, 'find_can', callback_group=group)
        self.findDest = self.create_client(Trigger, 'find_destination', callback_group=group)
        self.approach = self.create_client(Trigger, 'approach_can', callback_group=group)
        self.rescanCan = self.create_client(Trigger, 'rescan_can', callback_group=group)
        self.closeIn = self.create_client(Trigger, 'close_in', callback_group=group)
        self.closeInDest = self.create_client(Trigger, 'close_in_dest', callback_group=group)
        self.placeClient = ActionClient(self, Place, 'place', callback_group=group)
        self.pickClient = ActionClient(self, Pick, 'pick', callback_group=group)

        self.create_service(Trigger, 'start_mission', self.onStart, callback_group=group)
        self.thread = None
        self.get_logger().info('can_mission ready: call start_mission')
        if self.get_parameter('auto_start').value:
            self.startThread()

    def onCan(self, msg):
        self.canMsg = msg

    def onReach(self, msg):
        self.reachMsg = msg

    def onDestReach(self, msg):
        self.destReachMsg = msg

    def onDest(self, msg):
        self.destMsg = msg

    def onStart(self, request, response):
        if not self.startThread():
            response.success, response.message = False, 'A mission is already running'
        else:
            response.success, response.message = True, 'Mission started'
        return response

    def startThread(self):
        if self.thread is not None and self.thread.is_alive():
            return False
        self.thread = threading.Thread(target=self.run, daemon=True)
        self.thread.start()
        return True

    # ---- helpers (all run on the mission thread; the executor keeps spinning) ----

    def waitFor(self, future, timeout, what):
        deadline = time.monotonic() + timeout
        while not future.done():
            if time.monotonic() > deadline:
                raise MissionError(f'{what} timed out after {timeout:.0f} s')
            time.sleep(0.05)
        return future.result()

    def call(self, client, what, timeout):
        if not client.wait_for_service(timeout_sec=5.0):
            raise MissionError(f'{what}: service not available ({client.srv_name})')
        result = self.waitFor(client.call_async(Trigger.Request()), timeout, what)
        if not result.success:
            raise MissionError(f'{what}: {result.message}')
        self.get_logger().info(f'{what}: {result.message}')
        return result

    def scan(self, client, label, store, timeout='scan_timeout', attempts=None):
        """Call a scan service and return the fresh detection it published."""
        p = self.get_parameter
        last = None
        for attempt in range(1, (attempts or p('scan_attempts').value) + 1):
            started = self.get_clock().now()
            try:
                self.call(client, f'{label} (try {attempt})', p(timeout).value)
            except MissionError as error:
                last = error
                continue
            deadline = time.monotonic() + 3.0
            while time.monotonic() < deadline:
                msg = store()
                if msg is not None and Time.from_msg(msg.header.stamp) >= started:
                    return msg
                time.sleep(0.05)
            last = MissionError(f'{label}: scan succeeded but no detection message arrived')
        raise last

    def stopHere(self, stage):
        if self.get_parameter('stop_after').value == stage:
            self.get_logger().info(f'stop_after={stage}: stopping here')
            return True
        return False

    # ---- the sequence ----

    def run(self):
        try:
            self.sequence()
        except MissionError as error:
            self.get_logger().error(f'Mission failed: {error}')
        except Exception as error:  # keep the node alive for another try
            self.get_logger().error(f'Mission crashed: {error!r}')

    def sequence(self):
        p = self.get_parameter
        stop = p('stop_after').value
        if stop and stop not in STAGES:
            raise MissionError(f'stop_after must be one of {STAGES} or empty')

        self.get_logger().info('1/4 scanning for the can')
        can = self.scan(self.findCan, 'find_can', lambda: self.canMsg)
        self.get_logger().info(f'CAN FOUND: {relative(can)}')
        if self.stopHere('scan'):
            return

        self.get_logger().info('2/4 centring the arm and parking short of the can')
        self.centreArm()
        time.sleep(p('settle_after_scan_s').value)
        self.call(self.approach, 'approach_can', p('approach_timeout').value)
        self.get_logger().info('finding the can again with the camera')
        can = self.scan(self.rescanCan, 'rescan_can', lambda: self.canMsg)
        self.get_logger().info(f'CAN RE-FOUND: {relative(can)}')
        if self.stopHere('approach'):
            return
        time.sleep(p('settle_after_scan_s').value)
        self.get_logger().info('driving the last leg and picking it up')
        can = self.scan(self.closeIn, 'close_in', lambda: self.reachMsg,
                        timeout='approach_timeout', attempts=1)
        self.pick(can)
        if self.stopHere('pick'):
            return

        self.get_logger().info('3/4 looking for the destination')
        dest = self.scan(self.findDest, 'find_destination', lambda: self.destMsg)
        self.get_logger().info(
            f'DESTINATION FOUND: {relative(dest)}')
        if self.stopHere('find_dest'):
            return

        self.get_logger().info('4/4 taking the can to the glove')
        self.centreArm()
        glove = self.scan(self.closeInDest, 'close_in_dest', lambda: self.destReachMsg,
                          timeout='approach_timeout', attempts=1)
        self.handover(glove)
        self.get_logger().info('DELIVERY COMPLETE')

    def centreArm(self):
        """A sweep leaves the arm turned toward its target; face it forward to drive."""
        self.armPub.publish(ForwardPos(ids=[1], pulses=[500], duration=1.5))
        time.sleep(2.0)

    def handover(self, glove):
        p = self.get_parameter
        point = handover_point(
            glove.position.x, glove.position.y, glove.position.z, p('handover_gap').value,
            p('handover_reach').value, p('handover_height').value)
        if point is None:
            raise MissionError('Glove is too close to offer the can safely; still holding it')
        if abs(point[2] - glove.position.z) > 0.01:
            self.get_logger().warn(
                f'Glove height {glove.position.z:.2f} m is out of reach; using {point[2]:.2f} m')
        goal = Place.Goal()
        goal.target.x, goal.target.y, goal.target.z = (float(v) for v in point)
        self.runArm(self.placeClient, goal, 'place')

    def pick(self, can):
        p = self.get_parameter
        goal = Pick.Goal()
        goal.target.x = can.position.x
        goal.target.y = can.position.y
        goal.target.z = float(p('grasp_z').value)

        self.runArm(self.pickClient, goal, 'pick')

    def runArm(self, client, goal, name):
        if not client.wait_for_server(timeout_sec=5.0):
            raise MissionError(f'{name} action server not available; is ik_node running?')

        def feedback(msg):
            self.get_logger().info(f'{name}: {msg.feedback.stage}')

        handle = self.waitFor(client.send_goal_async(goal, feedback_callback=feedback),
                              10.0, f'{name} goal send')
        if not handle.accepted:
            raise MissionError(f'{name} goal rejected')
        try:
            result = self.waitFor(handle.get_result_async(),
                                  self.get_parameter('pick_timeout').value, name)
        except MissionError:
            handle.cancel_goal_async()
            raise
        if not result.result.success:
            raise MissionError(f'{name} failed: {result.result.message}')
        self.get_logger().info(f'{name} succeeded')


def main():
    rclpy.init()
    node = CanMission()
    executor = MultiThreadedExecutor(num_threads=6)
    executor.add_node(node)
    try:
        executor.spin()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
