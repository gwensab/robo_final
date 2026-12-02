"""Sweep the arm left to right and locate the yellow can.

Call the `find_can` service (std_srvs/Trigger). The node moves the arm to its
scan pose, turns joint 1 through the sweep angles, looks for the can at each
stop, and on success publishes a tutorial_interfaces/BlockDetection on
`can_detection` (color 'yellow', position in the arm base frame, metres:
x forward, y left, z up) and leaves the arm at the angle where the can was seen.

Needs ros_robot_controller and arm_control (from rosbot_arm) running, because
the sweep is commanded through `forward_topic`.
"""
import math
import time

import rclpy
from cv_bridge import CvBridge
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import (QoSDurabilityPolicy, QoSProfile, ReliabilityPolicy,
                       qos_profile_sensor_data)
from sensor_msgs.msg import CameraInfo, Image
from std_srvs.srv import Trigger
from tutorial_interfaces.msg import BlockDetection, ForwardPos

from rosbot_vision.depthUtils import (camera_to_arm_scan, deproject,
                                      median_depth, yaw_to_pulse)
from rosbot_vision.findCan import find_can


class CanFinderNode(Node):
    def __init__(self):
        super().__init__('can_finder')

        self.declare_parameter('color_topic', '/depth_cam/color/image_raw')
        self.declare_parameter('depth_topic', '/depth_cam/depth/image_raw')
        self.declare_parameter('camera_info_topic', '/depth_cam/color/camera_info')
        self.declare_parameter('depth_scale', 0.001)
        self.declare_parameter('depth_patch_half', 3)
        self.declare_parameter('min_area', 400)
        self.declare_parameter('min_aspect', 0.0)

        # Sweep: joint-1 yaw angles in degrees (positive = left). 180 degrees total.
        self.declare_parameter('sweep_start_deg', -90.0)
        self.declare_parameter('sweep_end_deg', 90.0)
        self.declare_parameter('sweep_step_deg', 30.0)
        self.declare_parameter('sweep_move_s', 1.5)      # servo travel time per step
        self.declare_parameter('settle_s', 0.6)          # wait after the move before looking
        self.declare_parameter('frames_per_stop', 5)
        self.declare_parameter('min_hits', 3)            # frames that must see the can
        self.declare_parameter('stop_on_first', True)

        # Arm pose while scanning: pulses for servos 2, 3, 4, 5 (joint 1 is the sweep).
        # Default is IK (x=0.15, z=0.25, pitch=-45); check clearance on the real arm.
        self.declare_parameter('scan_pulses', [685, 39, 214, 500])
        self.declare_parameter('scan_move_s', 2.5)

        # Camera pose at that scan pose, in the arm base frame with joint 1 at 0.
        # MEASURE / TUNE: translation in metres, tilt below horizontal in degrees.
        self.declare_parameter('cam_translation', [0.20, 0.0, 0.25])
        self.declare_parameter('cam_pitch_down_deg', 45.0)
        self.declare_parameter('can_half_height', 0.06)  # depth reads the side; lift target to can centre
        self.declare_parameter('frame_id', 'arm_base')

        p = self.get_parameter
        self.depthScale = p('depth_scale').value
        self.patchHalf = p('depth_patch_half').value
        self.minArea = p('min_area').value
        self.minAspect = p('min_aspect').value

        self.bridge = CvBridge()
        self.colorImage = None
        self.depthImage = None
        self.cameraInfo = None

        group = ReentrantCallbackGroup()
        self.create_subscription(Image, p('color_topic').value, self.onColor,
                                 qos_profile_sensor_data, callback_group=group)
        self.create_subscription(Image, p('depth_topic').value, self.onDepth,
                                 qos_profile_sensor_data, callback_group=group)
        self.create_subscription(CameraInfo, p('camera_info_topic').value, self.onInfo,
                                 qos_profile_sensor_data, callback_group=group)

        self.armPub = self.create_publisher(ForwardPos, 'forward_topic', 10)
        # transient_local so a mission manager that starts later still gets the last fix
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        self.detPub = self.create_publisher(BlockDetection, 'can_detection', latched)
        self.create_service(Trigger, 'find_can', self.onFindCan, callback_group=group)
        self.get_logger().info('can_finder ready: call the find_can service to start a sweep')

    def onColor(self, msg):
        self.colorImage = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')

    def onDepth(self, msg):
        self.depthImage = self.bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')

    def onInfo(self, msg):
        self.cameraInfo = msg

    def moveArm(self, ids, pulses, duration):
        msg = ForwardPos()
        msg.ids = [int(i) for i in ids]
        msg.pulses = [int(x) for x in pulses]
        msg.duration = float(duration)
        self.armPub.publish(msg)

    def sweepAngles(self):
        p = self.get_parameter
        start, end, step = (p('sweep_start_deg').value, p('sweep_end_deg').value,
                            abs(p('sweep_step_deg').value))
        angles = [start]
        while angles[-1] + step < end - 1e-6:
            angles.append(angles[-1] + step)
        if abs(angles[-1] - end) > 1e-6:
            angles.append(end)
        return angles

    def lookAtCan(self, yawDeg):
        """Average the can's arm-frame position over several frames at one stop."""
        p = self.get_parameter
        wanted = p('frames_per_stop').value
        translation = p('cam_translation').value
        pitchDown = p('cam_pitch_down_deg').value
        hits = []
        deadline = time.monotonic() + 4.0
        last = None
        while len(hits) < wanted and time.monotonic() < deadline:
            if (self.colorImage is None or self.depthImage is None or self.cameraInfo is None
                    or self.colorImage is last):
                time.sleep(0.02)
                continue
            bgr = self.colorImage
            depth = self.depthImage
            last = bgr
            if depth.shape[:2] != bgr.shape[:2]:
                self.get_logger().warn('Depth and colour sizes differ; depth must be registered to colour')
                return None
            found = find_can(bgr, self.minArea, self.minAspect)
            if found is None:
                hits.append(None)
                continue
            u, v = found[0], found[1]
            raw = median_depth(depth, u, v, self.patchHalf)
            if raw is None:
                hits.append(None)
                continue
            k = self.cameraInfo.k
            camXyz = deproject(u, v, raw * self.depthScale, k[0], k[4], k[2], k[5])
            hits.append(camera_to_arm_scan(camXyz, translation, pitchDown, yawDeg))

        good = [h for h in hits if h is not None]
        if len(good) < p('min_hits').value:
            return None
        n = len(good)
        return [sum(h[i] for h in good) / n for i in range(3)]

    def onFindCan(self, request, response):
        p = self.get_parameter
        if self.cameraInfo is None:
            response.success = False
            response.message = 'No camera_info received yet; is the depth camera running?'
            return response
        if self.armPub.get_subscription_count() == 0:
            self.get_logger().warn('Nothing is subscribed to forward_topic; is arm_control running?')

        scanPulses = p('scan_pulses').value
        self.get_logger().info('Moving arm to scan pose')
        self.moveArm([2, 3, 4, 5], scanPulses, p('scan_move_s').value)
        self.moveArm([1], [yaw_to_pulse(p('sweep_start_deg').value)], p('scan_move_s').value)
        time.sleep(p('scan_move_s').value + 0.5)

        found = []
        for yaw in self.sweepAngles():
            self.moveArm([1], [yaw_to_pulse(yaw)], p('sweep_move_s').value)
            time.sleep(p('sweep_move_s').value + p('settle_s').value)
            pos = self.lookAtCan(yaw)
            self.get_logger().info(
                f'yaw {yaw:6.1f} deg: ' + ('no can' if pos is None else
                                           f'can at x={pos[0]:.3f} y={pos[1]:.3f} z={pos[2]:.3f}'))
            if pos is not None:
                found.append((yaw, pos))
                if p('stop_on_first').value:
                    break

        if not found:
            response.success = False
            response.message = 'Sweep finished without seeing the can'
            return response

        # Prefer the nearest sighting if the sweep ran to the end.
        yaw, pos = min(found, key=lambda f: math.hypot(f[1][0], f[1][1]))
        det = BlockDetection()
        det.header.stamp = self.get_clock().now().to_msg()
        det.header.frame_id = p('frame_id').value
        det.color = 'yellow'
        det.position.x, det.position.y = float(pos[0]), float(pos[1])
        det.position.z = float(pos[2]) + float(p('can_half_height').value)
        self.detPub.publish(det)

        self.moveArm([1], [yaw_to_pulse(yaw)], p('sweep_move_s').value)
        rng = math.hypot(pos[0], pos[1])
        bearing = math.degrees(math.atan2(pos[1], pos[0]))
        response.success = True
        response.message = (f'Can at x={pos[0]:.3f} y={pos[1]:.3f} z={det.position.z:.3f} m '
                            f'(range {rng:.2f} m, bearing {bearing:.1f} deg left of ahead)')
        self.get_logger().info(response.message)
        return response


def main():
    rclpy.init()
    node = CanFinderNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
