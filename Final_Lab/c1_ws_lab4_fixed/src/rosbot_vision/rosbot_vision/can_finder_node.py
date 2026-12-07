"""Sweep the arm left to right and locate the yellow can or the green destination.

Call the `find_can` or `find_destination` service (std_srvs/Trigger). The node
moves the arm to its scan pose, turns joint 1 through the sweep angles, looks
for the target at each stop, and on success publishes a
tutorial_interfaces/BlockDetection on `can_detection` (color 'yellow') or
`destination_detection` (color 'green'), position in the arm base frame, metres:
x forward, y left, z up. The arm is left at the angle where the target was seen.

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
from rosbot_vision.findDestination import find_destination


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
        self.declare_parameter('dest_min_area', 800)
        self.declare_parameter('dest_half_height', 0.0)  # glove/marker: aim at what depth reads

        # Sweep: joint-1 yaw angles in degrees (positive = left). 180 degrees total.
        self.declare_parameter('sweep_start_deg', -90.0)
        self.declare_parameter('sweep_end_deg', 90.0)
        self.declare_parameter('sweep_step_deg', 30.0)
        self.declare_parameter('sweep_move_s', 1.5)      # servo travel time per step
        self.declare_parameter('settle_s', 0.6)          # wait after the move before looking
        self.declare_parameter('frames_per_stop', 5)
        self.declare_parameter('min_hits', 3)            # frames that must see the can
        self.declare_parameter('stop_on_first', True)
        # Re-scan after driving up to the can: it should be nearly dead ahead, so only
        # look within +/- this many degrees, centre first.
        self.declare_parameter('rescan_half_width_deg', 30.0)
        self.declare_parameter('rescan_step_deg', 15.0)

        # Arm pose while scanning: pulses for servos 2, 3, 4, 5 (joint 1 is the sweep).
        # Default is IK (x=0.28, z=0.37, pitch=-20): arm raised, camera ~20 deg below level.
        # Check clearance on the real arm.
        self.declare_parameter('scan_pulses', [481, 286, 275, 500])
        self.declare_parameter('scan_move_s', 2.5)

        # Destination sweep happens while holding the can, so the gripper must stay level.
        # IK x=0.32, z=0.25, pitch=0. MEASURE the camera position at this pose.
        self.declare_parameter('carry_scan_pulses', [391, 43, 691, 500])
        self.declare_parameter('carry_cam_translation', [0.329, 0.0, 0.325])
        self.declare_parameter('carry_cam_pitch_down_deg', 0.0)

        # Camera pose at that scan pose, in the arm base frame with joint 1 at 0.
        # MEASURE / TUNE: translation in metres, tilt below horizontal in degrees.
        self.declare_parameter('cam_translation', [0.314, 0.0, 0.4375])
        self.declare_parameter('cam_pitch_down_deg', 20.0)
        self.declare_parameter('can_half_height', 0.06)  # depth reads the side; lift target to can centre
        self.declare_parameter('frame_id', 'arm_base')

        p = self.get_parameter
        self.depthScale = p('depth_scale').value
        self.patchHalf = p('depth_patch_half').value
        self.minArea = p('min_area').value
        self.minAspect = p('min_aspect').value
        self.destMinArea = p('dest_min_area').value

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
        self.destPub = self.create_publisher(BlockDetection, 'destination_detection', latched)
        self.create_service(Trigger, 'find_can', self.onFindCan, callback_group=group)
        self.create_service(Trigger, 'rescan_can', self.onRescanCan, callback_group=group)
        self.create_service(Trigger, 'find_destination', self.onFindDestination,
                            callback_group=group)
        self.get_logger().info(
            'can_finder ready: call find_can, rescan_can or find_destination')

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

    def lookFor(self, yawDeg, detector, prefix=''):
        """Average the target's arm-frame position over several frames at one stop.

        detector(bgr) -> (cx, cy, w, h, area) or None."""
        p = self.get_parameter
        wanted = p('frames_per_stop').value
        translation = p(prefix + 'cam_translation').value
        pitchDown = p(prefix + 'cam_pitch_down_deg').value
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
            found = detector(bgr)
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
        return self.runSweep(
            response, 'can', lambda bgr: find_can(bgr, self.minArea, self.minAspect),
            self.detPub, 'yellow', self.get_parameter('can_half_height').value)

    def rescanAngles(self):
        p = self.get_parameter
        half, step = p('rescan_half_width_deg').value, abs(p('rescan_step_deg').value)
        angles = [0.0]
        a = step
        while a <= half + 1e-6:
            angles += [-a, a]
            a += step
        return angles

    def onRescanCan(self, request, response):
        return self.runSweep(
            response, 'can', lambda bgr: find_can(bgr, self.minArea, self.minAspect),
            self.detPub, 'yellow', self.get_parameter('can_half_height').value,
            angles=self.rescanAngles())

    def onFindDestination(self, request, response):
        return self.runSweep(
            response, 'destination', lambda bgr: find_destination(bgr, self.destMinArea),
            self.destPub, 'green', self.get_parameter('dest_half_height').value,
            prefix='carry_')

    def runSweep(self, response, label, detector, publisher, color, heightOffset, angles=None,
                 prefix=''):
        p = self.get_parameter
        if self.cameraInfo is None:
            response.success = False
            response.message = 'No camera_info received yet; is the depth camera running?'
            return response
        if self.armPub.get_subscription_count() == 0:
            self.get_logger().warn('Nothing is subscribed to forward_topic; is arm_control running?')

        scanPulses = p(prefix + 'scan_pulses').value
        self.get_logger().info(f'Moving arm to scan pose to find the {label}')
        self.moveArm([2, 3, 4, 5], scanPulses, p('scan_move_s').value)
        angles = angles if angles is not None else self.sweepAngles()
        self.moveArm([1], [yaw_to_pulse(angles[0])], p('scan_move_s').value)
        time.sleep(p('scan_move_s').value + 0.5)

        found = []
        for yaw in angles:
            self.moveArm([1], [yaw_to_pulse(yaw)], p('sweep_move_s').value)
            time.sleep(p('sweep_move_s').value + p('settle_s').value)
            pos = self.lookFor(yaw, detector, prefix)
            self.get_logger().info(
                f'yaw {yaw:6.1f} deg: ' + (f'no {label}' if pos is None else
                                           f'{label} at x={pos[0]:.3f} y={pos[1]:.3f} z={pos[2]:.3f}'))
            if pos is not None:
                found.append((yaw, pos))
                if p('stop_on_first').value:
                    break

        if not found:
            response.success = False
            response.message = f'Sweep finished without seeing the {label}'
            return response

        # Prefer the nearest sighting if the sweep ran to the end.
        yaw, pos = min(found, key=lambda f: math.hypot(f[1][0], f[1][1]))
        det = BlockDetection()
        det.header.stamp = self.get_clock().now().to_msg()
        det.header.frame_id = p('frame_id').value
        det.color = color
        det.position.x, det.position.y = float(pos[0]), float(pos[1])
        det.position.z = float(pos[2]) + float(heightOffset)
        publisher.publish(det)

        self.moveArm([1], [yaw_to_pulse(yaw)], p('sweep_move_s').value)
        rng = math.hypot(pos[0], pos[1])
        bearing = math.degrees(math.atan2(pos[1], pos[0]))
        response.success = True
        response.message = (f'{label} at x={pos[0]:.3f} y={pos[1]:.3f} z={det.position.z:.3f} m '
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
