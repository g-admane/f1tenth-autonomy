#!/usr/bin/env python3
"""
LiDAR safety node.

Reads the forward sector of /scan and the current odometry speed, then
publishes a speed-dependent, TTC-aware speed limit for the controller.
"""

import math
import time

from my_racing_controller.safety_logic import front_clearance, speed_limit
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32


class SafetyNode(Node):
    """Forward-cone speed limiter with speed-dependent stopping and TTC."""

    def __init__(self):
        """Set up scan, odometry, safety topics, and parameters."""
        super().__init__('safety_node')

        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('odom_topic', '/ego_racecar/odom')
        self.declare_parameter('clearance_topic', '/safety/front_clearance')
        self.declare_parameter('speed_limit_topic', '/safety/speed_limit')
        self.declare_parameter('stop_distance_topic', '/safety/stop_distance')
        self.declare_parameter('ttc_topic', '/safety/time_to_collision')
        self.declare_parameter('front_half_angle_deg', 12.0)
        self.declare_parameter('max_deceleration', 9.51)
        self.declare_parameter('reaction_time', 0.05)
        self.declare_parameter('stop_margin', 0.0)
        self.declare_parameter('min_stop_distance', 0.6)
        self.declare_parameter('slow_gap', 0.6)
        self.declare_parameter('ttc_stop', 0.15)
        self.declare_parameter('ttc_slow', 0.4)
        self.declare_parameter('min_speed', 0.4)
        self.declare_parameter('max_speed', 4.0)
        self.declare_parameter('scan_timeout', 0.25)
        self.declare_parameter('odom_timeout', 0.25)
        self.declare_parameter('control_rate', 50.0)

        self.scan_topic = self.get_parameter('scan_topic').value
        self.odom_topic = self.get_parameter('odom_topic').value
        self.clearance_topic = self.get_parameter('clearance_topic').value
        self.speed_limit_topic = self.get_parameter('speed_limit_topic').value
        self.stop_distance_topic = self.get_parameter('stop_distance_topic').value
        self.ttc_topic = self.get_parameter('ttc_topic').value
        self.front_half_angle = math.radians(
            float(self.get_parameter('front_half_angle_deg').value)
        )
        self.max_deceleration = float(self.get_parameter('max_deceleration').value)
        self.reaction_time = float(self.get_parameter('reaction_time').value)
        self.stop_margin = float(self.get_parameter('stop_margin').value)
        self.min_stop_distance = float(self.get_parameter('min_stop_distance').value)
        self.slow_gap = float(self.get_parameter('slow_gap').value)
        self.ttc_stop = float(self.get_parameter('ttc_stop').value)
        self.ttc_slow = float(self.get_parameter('ttc_slow').value)
        self.min_speed = float(self.get_parameter('min_speed').value)
        self.max_speed = float(self.get_parameter('max_speed').value)
        self.scan_timeout = float(self.get_parameter('scan_timeout').value)
        self.odom_timeout = float(self.get_parameter('odom_timeout').value)
        self.control_rate = float(self.get_parameter('control_rate').value)

        self.latest_scan = None
        self.scan_received_at = None
        self.current_speed = 0.0
        self.odom_received_at = None
        self.last_mode = 'INIT'
        self.last_log_at = time.monotonic()

        self.clearance_pub = self.create_publisher(Float32, self.clearance_topic, 10)
        self.limit_pub = self.create_publisher(Float32, self.speed_limit_topic, 10)
        self.stop_distance_pub = self.create_publisher(Float32, self.stop_distance_topic, 10)
        self.ttc_pub = self.create_publisher(Float32, self.ttc_topic, 10)
        self.scan_sub = self.create_subscription(
            LaserScan, self.scan_topic, self._scan_callback, 10
        )
        self.odom_sub = self.create_subscription(
            Odometry, self.odom_topic, self._odom_callback, 10
        )
        self.create_timer(1.0 / self.control_rate, self._timer_callback)

        self.get_logger().info(
            f'Adaptive LiDAR safety active: +/-{math.degrees(self.front_half_angle):.0f} deg, '
            f'min stop {self.min_stop_distance:.2f} m, TTC stop {self.ttc_stop:.2f} s'
        )

    def _scan_callback(self, msg):
        self.latest_scan = msg
        self.scan_received_at = self.get_clock().now()

    def _odom_callback(self, msg):
        self.current_speed = float(msg.twist.twist.linear.x)
        self.odom_received_at = self.get_clock().now()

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

    def _wait_for_inputs(self, now):
        if self.latest_scan is None or self.scan_received_at is None:
            self._set_mode('STOP', 'Safety STOP: waiting for scan data')
            return True
        if self.odom_received_at is None:
            self._set_mode('STOP', 'Safety STOP: waiting for odometry')
            return True
        scan_age = (now - self.scan_received_at).nanoseconds / 1e9
        if scan_age > self.scan_timeout:
            self._set_mode('STOP', f'Safety STOP: scan data is {scan_age:.2f} s old')
            return True
        odom_age = (now - self.odom_received_at).nanoseconds / 1e9
        if odom_age > self.odom_timeout:
            self._set_mode('STOP', f'Safety STOP: odometry is {odom_age:.2f} s old')
            return True
        return False

    def _timer_callback(self):
        now = self.get_clock().now()
        if self._wait_for_inputs(now):
            self._publish_limit(0.0)
            return

        clearance = front_clearance(
            self.latest_scan.ranges,
            self.latest_scan.angle_min,
            self.latest_scan.angle_increment,
            self.front_half_angle,
        )
        limit, stop_distance, ttc = speed_limit(
            clearance,
            self.current_speed,
            self.max_deceleration,
            self.reaction_time,
            self.stop_margin,
            self.min_stop_distance,
            self.slow_gap,
            self.ttc_stop,
            self.ttc_slow,
            self.min_speed,
            self.max_speed,
        )
        self.clearance_pub.publish(Float32(data=float(clearance)))
        self.stop_distance_pub.publish(Float32(data=float(stop_distance)))
        self.ttc_pub.publish(Float32(data=float(ttc)))
        self._publish_limit(limit)

        detail = f'clearance {clearance:.2f} m, stop {stop_distance:.2f} m, TTC {ttc:.2f} s'
        if limit <= 1e-9:
            self._set_mode('STOP', f'Safety STOP: {detail}')
        elif limit < self.max_speed - 1e-9:
            self._set_mode('SLOW', f'Safety SLOW: limit {limit:.2f} m/s, {detail}')
        else:
            self._set_mode('CLEAR', f'Safety CLEAR: {detail}')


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
