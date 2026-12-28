#!/usr/bin/env python3
"""
LiDAR safety node.

Reads the forward sector of /scan, publishes a speed limit, and keeps the
controller from requesting more speed than the predicted safe value.
"""

import math
import time

from my_racing_controller.safety_logic import front_clearance, speed_limit
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32


class SafetyNode(Node):
    """Front-obstacle speed limiter for the F1TENTH baseline."""

    def __init__(self):
        """Set up scan input, safety topics, and parameters."""
        super().__init__('safety_node')

        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('clearance_topic', '/safety/front_clearance')
        self.declare_parameter('speed_limit_topic', '/safety/speed_limit')
        self.declare_parameter('front_half_angle_deg', 12.0)
        self.declare_parameter('stop_distance', 0.6)
        self.declare_parameter('slow_distance', 1.5)
        self.declare_parameter('min_speed', 0.4)
        self.declare_parameter('max_speed', 4.0)
        self.declare_parameter('scan_timeout', 0.25)
        self.declare_parameter('control_rate', 50.0)

        self.scan_topic = self.get_parameter('scan_topic').value
        self.clearance_topic = self.get_parameter('clearance_topic').value
        self.speed_limit_topic = self.get_parameter('speed_limit_topic').value
        self.front_half_angle = math.radians(
            float(self.get_parameter('front_half_angle_deg').value)
        )
        self.stop_distance = float(self.get_parameter('stop_distance').value)
        self.slow_distance = float(self.get_parameter('slow_distance').value)
        self.min_speed = float(self.get_parameter('min_speed').value)
        self.max_speed = float(self.get_parameter('max_speed').value)
        self.scan_timeout = float(self.get_parameter('scan_timeout').value)
        self.control_rate = float(self.get_parameter('control_rate').value)

        self.latest_scan = None
        self.scan_received_at = None
        self.last_mode = 'INIT'
        self.last_log_at = time.monotonic()

        self.clearance_pub = self.create_publisher(Float32, self.clearance_topic, 10)
        self.limit_pub = self.create_publisher(Float32, self.speed_limit_topic, 10)
        self.scan_sub = self.create_subscription(
            LaserScan, self.scan_topic, self._scan_callback, 10
        )
        self.create_timer(1.0 / self.control_rate, self._timer_callback)

        self.get_logger().info(
            f'LiDAR safety active: +/-{math.degrees(self.front_half_angle):.0f} deg, '
            f'slow below {self.slow_distance:.2f} m, stop below {self.stop_distance:.2f} m'
        )

    def _scan_callback(self, msg):
        self.latest_scan = msg
        self.scan_received_at = self.get_clock().now()

    def _publish_limit(self, value):
        self.limit_pub.publish(Float32(data=float(value)))

    def _set_mode(self, mode, message):
        now = time.monotonic()
        if mode != self.last_mode:
            if mode == 'STOP':
                self.get_logger().warn(message)
                self.last_log_at = now
            elif self.last_mode == 'STOP':
                self.get_logger().info(message)
                self.last_log_at = now
            self.last_mode = mode
        elif mode == 'SLOW' and now - self.last_log_at >= 5.0:
            self.get_logger().info(message)
            self.last_log_at = now

    def _timer_callback(self):
        now = self.get_clock().now()
        if self.latest_scan is None or self.scan_received_at is None:
            self._set_mode('STOP', 'Safety STOP: waiting for scan data')
            self._publish_limit(0.0)
            return

        age = (now - self.scan_received_at).nanoseconds / 1e9
        if age > self.scan_timeout:
            self._set_mode('STOP', f'Safety STOP: scan data is {age:.2f} s old')
            self._publish_limit(0.0)
            return

        clearance = front_clearance(
            self.latest_scan.ranges,
            self.latest_scan.angle_min,
            self.latest_scan.angle_increment,
            self.front_half_angle,
        )
        self.clearance_pub.publish(Float32(data=float(clearance)))
        limit = speed_limit(
            clearance,
            self.stop_distance,
            self.slow_distance,
            self.min_speed,
            self.max_speed,
        )
        self._publish_limit(limit)

        if limit <= 1e-9:
            self._set_mode('STOP', f'Safety STOP: obstacle at {clearance:.2f} m')
        elif limit < self.max_speed - 1e-9:
            self._set_mode(
                'SLOW',
                f'Safety SLOW: obstacle at {clearance:.2f} m, limit {limit:.2f} m/s',
            )
        else:
            self._set_mode('CLEAR', f'Safety CLEAR: front clearance {clearance:.2f} m')


def main(args=None):
    """Run the safety node."""
    rclpy.init(args=args)
    node = SafetyNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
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
