"""Run the can-delivery sequence up to locating the destination.

    1. SCAN        full 180 degree sweep for the yellow can        (can_finder: find_can)
    2. APPROACH    drive to a pose with the can in reach           (approach_can)
    3. RESCAN      narrow sweep ahead for a refined can position   (can_finder: rescan_can)
    4. PICK        grasp it at the refined position                (rosbot_arm: pick action)
    5. FIND_DEST   sweep for the red destination while holding it  (can_finder: find_destination)

The destination position is published by can_finder on `destination_detection`
and logged here. Driving to it and releasing the can are the next steps.

Start with the `start_mission` service (std_srvs/Trigger), or set auto_start.
`stop_after` ends the run early ('scan', 'approach', 'rescan', 'pick') so each
stage can be tested on its own.

Run approach_can with auto_approach:=false; this node tells it when to drive.
"""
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
from tutorial_interfaces.action import Pick
from tutorial_interfaces.msg import BlockDetection

STAGES = ('scan', 'approach', 'rescan', 'pick', 'find_dest')


class MissionError(Exception):
    pass


class CanMission(Node):
    def __init__(self):
        super().__init__('can_mission')

        self.declare_parameter('auto_start', False)
        self.declare_parameter('stop_after', '')        # '', 'scan', 'approach', 'rescan' or 'pick'
        self.declare_parameter('scan_attempts', 2)      # tries per scan before giving up
        self.declare_parameter('scan_timeout', 90.0)    # one scan service call, s
        self.declare_parameter('approach_timeout', 240.0)
        self.declare_parameter('pick_timeout', 120.0)
        self.declare_parameter('settle_after_scan_s', 1.0)  # let approach_can compute its goal
        # Added to the scanned z before picking. The scan reports z as the middle of the
        # can plus can_half_height; adjust here if the gripper is closing too high or low.
        self.declare_parameter('pick_z_offset', 0.0)

        group = ReentrantCallbackGroup()
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        self.canMsg = None
        self.destMsg = None
        self.create_subscription(BlockDetection, 'can_detection', self.onCan, latched,
                                 callback_group=group)
        self.create_subscription(BlockDetection, 'destination_detection', self.onDest, latched,
                                 callback_group=group)

        self.findCan = self.create_client(Trigger, 'find_can', callback_group=group)
        self.rescanCan = self.create_client(Trigger, 'rescan_can', callback_group=group)
        self.findDest = self.create_client(Trigger, 'find_destination', callback_group=group)
        self.approach = self.create_client(Trigger, 'approach_can', callback_group=group)
        self.pickClient = ActionClient(self, Pick, 'pick', callback_group=group)

        self.create_service(Trigger, 'start_mission', self.onStart, callback_group=group)
        self.thread = None
        self.get_logger().info('can_mission ready: call start_mission')
        if self.get_parameter('auto_start').value:
            self.startThread()

    def onCan(self, msg):
        self.canMsg = msg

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

    def scan(self, client, label, store):
        """Call a scan service and return the fresh detection it published."""
        p = self.get_parameter
        last = None
        for attempt in range(1, p('scan_attempts').value + 1):
            started = self.get_clock().now()
            try:
                self.call(client, f'{label} (try {attempt})', p('scan_timeout').value)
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

        self.get_logger().info('1/5 scanning for the can')
        can = self.scan(self.findCan, 'find_can', lambda: self.canMsg)
        self.get_logger().info(
            f'Can seen at ({can.position.x:.2f}, {can.position.y:.2f}, {can.position.z:.2f})')
        if self.stopHere('scan'):
            return

        self.get_logger().info('2/5 driving to the can')
        time.sleep(p('settle_after_scan_s').value)
        self.call(self.approach, 'approach_can', p('approach_timeout').value)
        if self.stopHere('approach'):
            return

        self.get_logger().info('3/5 re-scanning the can from close up')
        can = self.scan(self.rescanCan, 'rescan_can', lambda: self.canMsg)
        self.get_logger().info(
            f'Refined can position ({can.position.x:.3f}, {can.position.y:.3f}, '
            f'{can.position.z:.3f})')
        if self.stopHere('rescan'):
            return

        self.get_logger().info('4/5 picking up the can')
        self.pick(can)
        if self.stopHere('pick'):
            return

        self.get_logger().info('5/5 looking for the destination')
        dest = self.scan(self.findDest, 'find_destination', lambda: self.destMsg)
        self.get_logger().info(
            f'DESTINATION FOUND at arm-frame ({dest.position.x:.2f}, {dest.position.y:.2f}, '
            f'{dest.position.z:.2f}). Next: drive there and place the can.')

    def pick(self, can):
        p = self.get_parameter
        if not self.pickClient.wait_for_server(timeout_sec=5.0):
            raise MissionError('pick action server not available; is ik_node running?')
        goal = Pick.Goal()
        goal.target.x = can.position.x
        goal.target.y = can.position.y
        goal.target.z = can.position.z + float(p('pick_z_offset').value)

        def feedback(msg):
            self.get_logger().info(f'pick: {msg.feedback.stage}', throttle_duration_sec=1.0)

        handle = self.waitFor(self.pickClient.send_goal_async(goal, feedback_callback=feedback),
                              10.0, 'pick goal send')
        if not handle.accepted:
            raise MissionError('pick goal rejected')
        try:
            result = self.waitFor(handle.get_result_async(), p('pick_timeout').value, 'pick')
        except MissionError:
            handle.cancel_goal_async()
            raise
        if not result.result.success:
            raise MissionError(f'pick failed: {result.result.message}')
        self.get_logger().info('pick succeeded')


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
