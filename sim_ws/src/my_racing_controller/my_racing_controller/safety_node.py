#!/usr/bin/env python3
"""
LiDAR safety node.

Reads the forward sector of /scan and the current odometry speed. It can
compare the live scan against a scan predicted from a reference map, so known
track walls are ignored and only unmapped obstacles produce a speed limit.
"""

import math
import os
import time

from ament_index_python.packages import get_package_share_directory
from my_racing_controller.safety_logic import (
    front_clearance, residual_clearance, speed_limit
)
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32


def stamp_ns(stamp):
    """Convert a ROS stamp to integer nanoseconds."""
    return int(stamp.sec) * 1000000000 + int(stamp.nanosec)


def yaw_from_quaternion(q):
    """Extract yaw from a quaternion."""
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


class SafetyNode(Node):
    """Forward-cone safety with optional map-referenced obstacle filtering."""

    def __init__(self):
        """Set up scan, odometry, map prior, safety topics, and parameters."""
        super().__init__('safety_node')

        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('odom_topic', '/ego_racecar/odom')
        self.declare_parameter('clearance_topic', '/safety/front_clearance')
        self.declare_parameter('unknown_clearance_topic', '/safety/unknown_clearance')
        self.declare_parameter('speed_limit_topic', '/safety/speed_limit')
        self.declare_parameter('stop_distance_topic', '/safety/stop_distance')
        self.declare_parameter('ttc_topic', '/safety/time_to_collision')
        self.declare_parameter('front_half_angle_deg', 12.0)
        self.declare_parameter('use_map_filter', True)
        self.declare_parameter('reference_map', '')
        self.declare_parameter('expected_scan_beams', 1080)
        self.declare_parameter('expected_scan_fov', 4.7)
        self.declare_parameter('lidar_offset', 0.275)
        self.declare_parameter('residual_threshold', 0.20)
        self.declare_parameter('min_cluster_beams', 3)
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
        self.unknown_clearance_topic = self.get_parameter('unknown_clearance_topic').value
        self.speed_limit_topic = self.get_parameter('speed_limit_topic').value
        self.stop_distance_topic = self.get_parameter('stop_distance_topic').value
        self.ttc_topic = self.get_parameter('ttc_topic').value
        self.front_half_angle = math.radians(
            float(self.get_parameter('front_half_angle_deg').value)
        )
        self.use_map_filter = bool(self.get_parameter('use_map_filter').value)
        self.reference_map = self.get_parameter('reference_map').value
        self.expected_scan_beams = int(self.get_parameter('expected_scan_beams').value)
        self.expected_scan_fov = float(self.get_parameter('expected_scan_fov').value)
        self.lidar_offset = float(self.get_parameter('lidar_offset').value)
        self.residual_threshold = float(self.get_parameter('residual_threshold').value)
        self.min_cluster_beams = int(self.get_parameter('min_cluster_beams').value)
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
        self.current_x = 0.0
        self.current_y = 0.0
        self.current_yaw = 0.0
        self.odom_received_at = None
        self.expected_scan_sim = None
        self.map_length_warning = False
        self.odom_buffer = {}
        self.odom_order = []
        self.last_pair = None
        self.last_mode = 'INIT'
        self.last_log_at = time.monotonic()

        self._setup_map_filter()

        self.clearance_pub = self.create_publisher(Float32, self.clearance_topic, 10)
        self.unknown_clearance_pub = self.create_publisher(
            Float32, self.unknown_clearance_topic, 10
        )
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

        mode = 'map-referenced' if self.use_map_filter else 'front-cone'
        self.get_logger().info(
            f'Adaptive {mode} safety active: +/-{math.degrees(self.front_half_angle):.0f} deg, '
            f'min stop {self.min_stop_distance:.2f} m, TTC stop {self.ttc_stop:.2f} s'
        )

    def _setup_map_filter(self):
        """Load the reference map and create the expected-scan simulator."""
        if not self.use_map_filter:
            return
        try:
            from f110_gym.envs.laser_models import ScanSimulator2D
        except ImportError as exc:
            self.get_logger().error(f'Map filter unavailable: {exc}')
            self.use_map_filter = False
            return

        reference_map = self.reference_map
        if not reference_map:
            reference_map = os.path.join(
                get_package_share_directory('my_racing_controller'),
                'maps',
                'Nuerburgring_map.yaml',
            )
        try:
            self.expected_scan_sim = ScanSimulator2D(
                self.expected_scan_beams, self.expected_scan_fov
            )
            self.expected_scan_sim.set_map(reference_map, '.png')
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f'Map filter unavailable: {exc}')
            self.expected_scan_sim = None
            self.use_map_filter = False
            return
        self.get_logger().info(f'Map filter reference: {reference_map}')

    def _scan_callback(self, msg):
        self.latest_scan = msg
        self.scan_received_at = self.get_clock().now()

    def _odom_callback(self, msg):
        pose = msg.pose.pose
        self.current_speed = float(msg.twist.twist.linear.x)
        self.current_x = float(pose.position.x)
        self.current_y = float(pose.position.y)
        self.current_yaw = yaw_from_quaternion(pose.orientation)
        self.odom_received_at = self.get_clock().now()
        stamp = stamp_ns(msg.header.stamp)
        self.odom_buffer[stamp] = (
            self.current_x,
            self.current_y,
            self.current_yaw,
            self.current_speed,
        )
        self.odom_order.append(stamp)
        while len(self.odom_order) > 200:
            old = self.odom_order.pop(0)
            self.odom_buffer.pop(old, None)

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

    def _unknown_clearance(self, raw_clearance, scan, pose_tuple):
        """Return clearance to unmapped obstacles, or raw clearance as fallback."""
        if not self.use_map_filter or self.expected_scan_sim is None:
            return raw_clearance
        pose = np.array([pose_tuple[0], pose_tuple[1], pose_tuple[2]])
        scan_pose = pose + np.array([
            self.lidar_offset * math.cos(pose[2]),
            self.lidar_offset * math.sin(pose[2]),
            0.0,
        ])
        try:
            expected = self.expected_scan_sim.scan(scan_pose, None, std_dev=0.0)
        except Exception as exc:  # noqa: BLE001
            if not self.map_length_warning:
                self.get_logger().error(f'Map prediction failed: {exc}')
                self.map_length_warning = True
            return raw_clearance
        if expected.size != len(scan.ranges):
            if not self.map_length_warning:
                self.get_logger().error(
                    'Map prediction beam count does not match /scan; using raw scan'
                )
                self.map_length_warning = True
            return raw_clearance
        return residual_clearance(
            scan.ranges,
            expected,
            scan.angle_min,
            scan.angle_increment,
            self.front_half_angle,
            self.residual_threshold,
            self.min_cluster_beams,
        )

    def _timer_callback(self):
        now = self.get_clock().now()
        if self._wait_for_inputs(now):
            self._publish_limit(0.0)
            return

        scan = self.latest_scan
        scan_stamp = stamp_ns(scan.header.stamp)
        pose_tuple = self.odom_buffer.get(scan_stamp)
        if pose_tuple is None:
            if self.last_pair is None:
                self._set_mode('STOP', 'Safety STOP: waiting for synchronized scan and odom')
                self._publish_limit(0.0)
                return
            scan, pose_tuple = self.last_pair
        else:
            self.last_pair = (scan, pose_tuple)

        raw_clearance = front_clearance(
            scan.ranges,
            scan.angle_min,
            scan.angle_increment,
            self.front_half_angle,
        )
        unknown_clearance = self._unknown_clearance(raw_clearance, scan, pose_tuple)
        limit, stop_distance, ttc = speed_limit(
            unknown_clearance,
            pose_tuple[3],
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
        self.clearance_pub.publish(Float32(data=float(raw_clearance)))
        self.unknown_clearance_pub.publish(Float32(data=float(unknown_clearance)))
        self.stop_distance_pub.publish(Float32(data=float(stop_distance)))
        self.ttc_pub.publish(Float32(data=float(ttc)))
        self._publish_limit(limit)

        if self.use_map_filter:
            detail = (
                f'obstacle {unknown_clearance:.2f} m, raw {raw_clearance:.2f} m, '
                f'stop {stop_distance:.2f} m, TTC {ttc:.2f} s'
            )
        else:
            detail = (
                f'clearance {unknown_clearance:.2f} m, '
                f'stop {stop_distance:.2f} m, TTC {ttc:.2f} s'
            )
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
