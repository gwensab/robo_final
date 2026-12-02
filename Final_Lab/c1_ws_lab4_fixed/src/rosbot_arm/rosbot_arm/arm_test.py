
#!/usr/bin/env python3

from ros_robot_controller.ros_robot_controller_sdk import Board
import rclpy
import sys
import time

# Utility function to quickly spin a node
# No need to edit
def reliable_spin(node, pub, msg, max_time=5.0):
    timeout = time.time() + max_time

    # Wait for ROS 2 to discover the subscriber
    while pub.get_subscription_count() < 1:
        if time.time() > timeout:
            node.get_logger().error(
                "No subscriber found on topic!"
            )
            return

        rclpy.spin_once(node, timeout_sec=0.05)

    # Publish once subscriber is connected
    pub.publish(msg)

    node.get_logger().info(
        f"Published command: {msg}"
    )

    # Allow ROS 2 time to send the message
    for _ in range(10):
        rclpy.spin_once(node, timeout_sec=0.05)


## Setup ##
# All joints go from -120 to 120 degrees
# Corresponding to a pulse width of 0 to 1000 ms
# Pulse commands are in units of ms

# List of joint (id, command) pairs
targets = [
    (1, 750),
    (2, 500),  # KEEP JOINT 2 BETWEEN 125 AND 775
    (3, 300),
    (4, 300),
    (5, 500),
    (10, 500)
]  # Gripper joint. Keep below 650

duration = 1.0  # Time to complete motion


## Stage 1: Direct ##
# Send commands directly to board for each
# joint id, pulling from targets/duration above
def direct():
    board = Board()
    board.enable_reception()
    board.bus_servo_set_position(duration, targets)

    for i in [1, 2, 3, 4, 5, 10]:
        print(i, ":\t", board.bus_servo_read_position(i))


## Stage 2: Forward ##
# Send commands through your topic for each
# joint id, using targets, duration above

from tutorial_interfaces.msg import ForwardPos


def forward():
    rclpy.init()
    node = rclpy.create_node('arm_test')

    pub = node.create_publisher(
        ForwardPos, 'forward_topic', 10
    )

    msg = ForwardPos()

    for target in targets:
        msg.ids.append(target[0])
        msg.pulses.append(target[1])

    msg.duration = duration

    reliable_spin(node, pub, msg)


## Stage 3: Inverse ##
# Send commands through your inverse topic for target
# xyz, roll, and pitch

from tutorial_interfaces.msg import InversePos

# End position of arm relative to base_link
xyz = [0.30, 0.0, 0.20]
roll = 0.0
pitch = -45.0

# Don't need yaw! It's a 5-DOF arm
# and yaw gets set based on xyz


def inverse():
    rclpy.init()
    node = rclpy.create_node('arm_test')

    inverse_pub = node.create_publisher(
        InversePos, 'inverse_topic', 10
    )

    msg = InversePos()

    msg.x = xyz[0]
    msg.y = xyz[1]
    msg.z = xyz[2]

    msg.roll = roll
    msg.pitch = pitch

    msg.duration = duration

    reliable_spin(node, inverse_pub, msg)


## Main ##
# CHANGED: Default mode is now inverse instead of direct
def main(mode='direct'):
    # Usage: ros2 run rosbot_arm arm_test
    if mode is None:
        mode = sys.argv[1] if len(sys.argv) > 1 else 'inverse'

    if mode == 'direct':
        direct()
    elif mode == 'forward':
        forward()
    elif mode == 'inverse':
        inverse()
    else:
        print('Mode options are direct, forward, or inverse')


if __name__ == '__main__':
    main()

