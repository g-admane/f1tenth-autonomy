#!/usr/bin/env python3
"""Republish odometry with a controlled localization error."""

import math

from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node


def yaw_from_quaternion(q):
    """Extract yaw from a quaternion."""
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


class LocalizationErrorNode(Node):
    """Apply a constant body-frame position and yaw bias to odometry."""

    def __init__(self):
        """Set up the input/output topics and bias parameters."""
        super().__init__('localization_error_node')
        self.declare_parameter('input_topic', '/ego_racecar/odom')
        self.declare_parameter('output_topic', '/localization/odom')
        self.declare_parameter('offset_x', 0.0)
        self.declare_parameter('offset_y', 0.0)
        self.declare_parameter('offset_yaw', 0.0)

        self.input_topic = self.get_parameter('input_topic').value
        self.output_topic = self.get_parameter('output_topic').value
        self.offset_x = float(self.get_parameter('offset_x').value)
        self.offset_y = float(self.get_parameter('offset_y').value)
        self.offset_yaw = float(self.get_parameter('offset_yaw').value)

        self.pub = self.create_publisher(Odometry, self.output_topic, 10)
        self.sub = self.create_subscription(
            Odometry, self.input_topic, self._odom_callback, 10
        )
        self.get_logger().info(
            f'Localization error active: body offset '
            f'({self.offset_x:.2f}, {self.offset_y:.2f}) m, yaw {self.offset_yaw:.3f} rad'
        )

    def _odom_callback(self, msg):
        output = Odometry()
        output.header = msg.header
        output.child_frame_id = msg.child_frame_id
        output.pose = msg.pose
        output.twist = msg.twist
        yaw = yaw_from_quaternion(msg.pose.pose.orientation)
        pose = msg.pose.pose
        output.pose.pose.position.x = (
            pose.position.x
            + math.cos(yaw) * self.offset_x
            - math.sin(yaw) * self.offset_y
        )
        output.pose.pose.position.y = (
            pose.position.y
            + math.sin(yaw) * self.offset_x
            + math.cos(yaw) * self.offset_y
        )
        error_yaw = yaw + self.offset_yaw
        output.pose.pose.orientation.x = 0.0
        output.pose.pose.orientation.y = 0.0
        output.pose.pose.orientation.z = math.sin(error_yaw / 2.0)
        output.pose.pose.orientation.w = math.cos(error_yaw / 2.0)
        self.pub.publish(output)


def main(args=None):
    """Run the localization-error node."""
    rclpy.init(args=args)
    node = LocalizationErrorNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, RuntimeError):
        pass
    finally:
        try:
            node.destroy_node()
        except KeyboardInterrupt:
            pass
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
