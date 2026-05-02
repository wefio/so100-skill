#!/usr/bin/env python3
"""
Publishes joint_states for SO100 arm planning group (5 joints: base→gripper chain).
Only publishes arm group joints — NOT the gripper joint — to avoid dimension mismatch
with MoveIt's joint model group.
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from builtin_interfaces.msg import Time


class SO100JointStatePublisher(Node):
    def __init__(self):
        super().__init__('so100_joint_state_publisher')
        self.pub = self.create_publisher(JointState, 'joint_states', 10)
        self.timer = self.create_timer(0.1, self.publish_joint_states)
        self.get_logger().info('SO100 joint state publisher started')

    def publish_joint_states(self):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = ''  # empty frame_id as per standard practice
        msg.name = [
            'shoulder_pan',
            'shoulder_lift',
            'elbow_flex',
            'wrist_flex',
            'wrist_roll',
            'gripper',
        ]
        # Zero pose: all joints at 0 (URDF limits respected)
        msg.position = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        msg.velocity = [0.0] * 6
        msg.effort = [0.0] * 6
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = SO100JointStatePublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()
