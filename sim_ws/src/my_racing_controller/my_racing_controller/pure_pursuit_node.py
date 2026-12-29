#!/usr/bin/env python3
"""
Pure-pursuit controller for the F1TENTH Nürburgring baseline.

The node follows a closed raceline using odometry in the map frame. It is
deliberately independent of AMCL so the baseline can be validated before
localization is added.
"""

import math
import os

from ackermann_msgs.msg import AckermannDriveStamped
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32

WHEELBASE = 0.33


class PurePursuitNode(Node):
    """Pure-pursuit controller for the F1TENTH Nürburgring baseline."""

    def __init__(self):
        """Create the controller, load the raceline, and set up ROS interfaces."""
        super().__init__('pure_pursuit_node')

        self.declare_parameter('odom_topic', '/ego_racecar/odom')
        self.declare_parameter('drive_topic', '/drive')
        self.declare_parameter('path_topic', '/tracked_path')
        self.declare_parameter('path_file', '')
        self.declare_parameter('lookahead_distance', 1.1)
        self.declare_parameter('lookahead_speed_gain', 0.12)
        self.declare_parameter('speed_scale', 0.55)
        self.declare_parameter('max_speed', 4.0)
        self.declare_parameter('steering_limit', 0.4)
        self.declare_parameter('control_rate', 50.0)
        self.declare_parameter('stop_after_laps', 1)
        self.declare_parameter('brake_after_s', 0.0)
        self.declare_parameter('controller_type', 'pure_pursuit')
        self.declare_parameter('stanley_gain', 0.8)
        self.declare_parameter('mppi_horizon', 10)
        self.declare_parameter('mppi_samples', 96)
        self.declare_parameter('mppi_dt', 0.05)
        self.declare_parameter('mppi_noise', 0.18)
        self.declare_parameter('mppi_cost_cross_track', 10.0)
        self.declare_parameter('mppi_cost_heading', 1.5)
        self.declare_parameter('mppi_cost_control', 0.15)
        self.declare_parameter('mppi_cost_prior', 0.5)
        self.declare_parameter('lap_arming_fraction', 0.5)
        self.declare_parameter('lap_radius', 0.5)
        self.declare_parameter('safety_topic', '/safety/speed_limit')
        self.declare_parameter('require_safety', False)
        self.declare_parameter('safety_timeout', 0.5)

        self.odom_topic = self.get_parameter('odom_topic').value
        self.drive_topic = self.get_parameter('drive_topic').value
        self.path_topic = self.get_parameter('path_topic').value
        self.lookahead_distance = float(self.get_parameter('lookahead_distance').value)
        self.lookahead_speed_gain = float(self.get_parameter('lookahead_speed_gain').value)
        self.speed_scale = float(self.get_parameter('speed_scale').value)
        self.max_speed = float(self.get_parameter('max_speed').value)
        self.steering_limit = float(self.get_parameter('steering_limit').value)
        self.control_rate = float(self.get_parameter('control_rate').value)
        self.stop_after_laps = int(self.get_parameter('stop_after_laps').value)
        self.brake_after_s = float(self.get_parameter('brake_after_s').value)
        self.controller_type = self.get_parameter('controller_type').value
        self.stanley_gain = float(self.get_parameter('stanley_gain').value)
        self.mppi_horizon = int(self.get_parameter('mppi_horizon').value)
        self.mppi_samples = int(self.get_parameter('mppi_samples').value)
        self.mppi_dt = float(self.get_parameter('mppi_dt').value)
        self.mppi_noise = float(self.get_parameter('mppi_noise').value)
        self.mppi_cost_cross_track = float(self.get_parameter('mppi_cost_cross_track').value)
        self.mppi_cost_heading = float(self.get_parameter('mppi_cost_heading').value)
        self.mppi_cost_control = float(self.get_parameter('mppi_cost_control').value)
        self.mppi_cost_prior = float(self.get_parameter('mppi_cost_prior').value)
        self.lap_arming_fraction = float(self.get_parameter('lap_arming_fraction').value)
        self.lap_radius = float(self.get_parameter('lap_radius').value)
        self.safety_topic = self.get_parameter('safety_topic').value
        self.require_safety = bool(self.get_parameter('require_safety').value)
        self.safety_timeout = float(self.get_parameter('safety_timeout').value)

        path_file = self.get_parameter('path_file').value
        if not path_file:
            path_file = os.path.join(
                get_package_share_directory('my_racing_controller'),
                'config',
                'nuerburgring_raceline.csv',
            )
        self.path_file = path_file

        try:
            self.xy, self.speed_profile, self.path_psi, self.s_total = self._load_path(
                self.path_file
            )
        except Exception as exc:
            self.get_logger().fatal(f'Failed to load raceline {self.path_file}: {exc}')
            raise

        self.n = len(self.xy)
        self.s = self._arc_length(self.xy)
        self.s_ext = np.concatenate(([self.s[0]], self.s, [self.s_total]))
        self.xy_ext = np.vstack((self.xy[0], self.xy, self.xy[0]))
        self.speed = 0.0
        self.pose = None
        self.max_index = 0
        self.index = 0
        self.lap_count = 0
        self.lap_armed = False
        self.finished = False
        self.braking = False
        self.mppi_sequence = np.zeros(self.mppi_horizon)
        self.mppi_rng = np.random.default_rng(7)
        self.run_started_at = None
        self.safety_limit = None
        self.safety_received_at = None

        self.drive_pub = self.create_publisher(AckermannDriveStamped, self.drive_topic, 10)
        self.path_pub = self.create_publisher(Path, self.path_topic, 10)
        self.odom_sub = self.create_subscription(
            Odometry, self.odom_topic, self._odom_callback, 10
        )
        self.safety_sub = self.create_subscription(
            Float32, self.safety_topic, self._safety_callback, 10
        )

        self.create_timer(1.0 / self.control_rate, self._control_loop)
        self.create_timer(1.0, self._publish_path)

        self.get_logger().info(
            f'Loaded {self.n} waypoints from {self.path_file} '
            f'(length {self.s_total:.2f} m, speed scale {self.speed_scale:.2f}, '
            f'controller {self.controller_type})'
        )

    @staticmethod
    def _arc_length(xy):
        if len(xy) < 2:
            raise ValueError('raceline needs at least two points')
        diffs = np.diff(xy, axis=0)
        seg = np.hypot(diffs[:, 0], diffs[:, 1])
        return np.concatenate(([0.0], np.cumsum(seg)))

    def _load_path(self, path_file):
        data = np.loadtxt(path_file, delimiter=',', skiprows=1)
        if data.ndim != 2 or data.shape[1] < 5 or data.shape[0] < 2:
            raise ValueError('expected x,y,psi,kappa,vx rows')
        xy = data[:, :2].astype(float)
        psi = data[:, 2].astype(float)
        speed = data[:, 4].astype(float)
        s = self._arc_length(xy)
        closing = float(np.hypot(*(xy[0] - xy[-1])))
        return xy, speed, psi, float(s[-1] + closing)

    def _odom_callback(self, msg):
        pose = msg.pose.pose
        quat = pose.orientation
        self.pose = np.array([pose.position.x, pose.position.y], dtype=float)
        self.yaw = math.atan2(
            2.0 * (quat.w * quat.z + quat.x * quat.y),
            1.0 - 2.0 * (quat.y * quat.y + quat.z * quat.z),
        )
        self.speed = float(msg.twist.twist.linear.x)

    def _safety_callback(self, msg):
        if math.isfinite(msg.data) and msg.data >= 0.0:
            self.safety_limit = float(msg.data)
            self.safety_received_at = self.get_clock().now()

    def _apply_safety_limit(self, desired_speed):
        if self.safety_received_at is None:
            return 0.0 if self.require_safety else desired_speed
        age = (self.get_clock().now() - self.safety_received_at).nanoseconds / 1e9
        if age > self.safety_timeout:
            return 0.0 if self.require_safety else desired_speed
        return min(desired_speed, float(self.safety_limit))

    def _publish_path(self):
        path = Path()
        path.header.stamp = self.get_clock().now().to_msg()
        path.header.frame_id = 'map'
        for x, y in self.xy:
            pose = PoseStamped()
            pose.header = path.header
            pose.pose.position.x = float(x)
            pose.pose.position.y = float(y)
            pose.pose.orientation.w = 1.0
            path.poses.append(pose)
        self.path_pub.publish(path)

    def _target(self, s_value):
        s_value = s_value % self.s_total
        return np.array(
            [
                np.interp(s_value, self.s_ext, self.xy_ext[:, 0]),
                np.interp(s_value, self.s_ext, self.xy_ext[:, 1]),
            ]
        )

    def _control_loop(self):
        if self.pose is None:
            return

        if self.run_started_at is None:
            self.run_started_at = self.get_clock().now()

        if self.finished:
            self._publish_drive(0.0, 0.0)
            return

        if self.brake_after_s > 0.0:
            elapsed = (self.get_clock().now() - self.run_started_at).nanoseconds / 1e9
            if elapsed >= self.brake_after_s:
                if not self.braking:
                    self.braking = True
                    self.get_logger().info(
                        f'Brake event at {elapsed:.2f} s; commanding zero speed'
                    )
                self._publish_drive(0.0, 0.0)
                return

        x, y = self.pose
        distances = np.hypot(self.xy[:, 0] - x, self.xy[:, 1] - y)
        self.index = int(np.argmin(distances))
        self.max_index = max(self.max_index, self.index)

        if self.lap_arming_fraction > 0.0:
            if self.max_index >= int(self.lap_arming_fraction * self.n):
                self.lap_armed = True

        start_distance = float(np.hypot(*(self.xy[0] - self.pose)))
        if self.lap_armed and start_distance < self.lap_radius:
            self.lap_count += 1
            self.lap_armed = False
            elapsed = (self.get_clock().now() - self.run_started_at).nanoseconds / 1e9
            self.get_logger().info(
                f'Lap {self.lap_count} complete at index {self.index}; '
                f'odom speed {self.speed:.2f} m/s; wall time {elapsed:.2f} s'
            )
            if self.stop_after_laps > 0 and self.lap_count >= self.stop_after_laps:
                self.finished = True
                self._publish_drive(0.0, 0.0)
                self.get_logger().info('Stop condition reached; commanding zero speed')
                return

        speed = min(self.speed_profile[self.index] * self.speed_scale, self.max_speed)
        speed = self._apply_safety_limit(speed)
        if self.controller_type == 'stanley':
            steering = self._stanley_steering(x, y, self.yaw, self.index, self.speed)
        elif self.controller_type == 'mppi':
            steering = self._mppi_steering(x, y, self.yaw, self.index, speed)
        else:
            lookahead = self.lookahead_distance + self.lookahead_speed_gain * abs(self.speed)
            target = self._target(self.s[self.index] + lookahead)
            steering = self._compute_steering(
                self.pose, self.yaw, target, WHEELBASE, self.steering_limit
            )
        self._publish_drive(speed, steering)

    @staticmethod
    def _compute_steering(pose, yaw, target, wheelbase=WHEELBASE, steering_limit=0.4):
        """Return pure-pursuit steering for a target point in the map frame."""
        dx = target[0] - pose[0]
        dy = target[1] - pose[1]
        local_x = math.cos(yaw) * dx + math.sin(yaw) * dy
        local_y = -math.sin(yaw) * dx + math.cos(yaw) * dy
        chord = max(0.2, math.hypot(dx, dy))
        steering = math.atan2(
            2.0 * wheelbase * math.sin(math.atan2(local_y, local_x)), chord
        )
        return float(np.clip(steering, -steering_limit, steering_limit))

    @staticmethod
    def _wrap_angle(angle):
        """Wrap an angle or angle array to [-pi, pi]."""
        return np.arctan2(np.sin(angle), np.cos(angle))

    def _stanley_steering(self, x, y, yaw, index, speed):
        """Stanley steering at the front axle."""
        path_psi = self.path_psi[index]
        front_x = x + 0.165 * math.cos(yaw)
        front_y = y + 0.165 * math.sin(yaw)
        dx = front_x - self.xy[index, 0]
        dy = front_y - self.xy[index, 1]
        cross_track_right = dx * math.sin(path_psi) - dy * math.cos(path_psi)
        heading_error = float(self._wrap_angle(path_psi - yaw))
        steering = heading_error + math.atan2(
            self.stanley_gain * cross_track_right, max(abs(speed), 0.5)
        )
        return float(np.clip(steering, -self.steering_limit, self.steering_limit))

    def _mppi_steering(self, x, y, yaw, index, speed):
        """Sampling-based MPPI steering along the raceline."""
        horizon = self.mppi_horizon
        samples = self.mppi_samples
        dt = self.mppi_dt
        lookahead = self.lookahead_distance + self.lookahead_speed_gain * abs(self.speed)
        target = self._target(self.s[self.index] + lookahead)
        nominal_steering = self._compute_steering(
            self.pose, self.yaw, target, WHEELBASE, self.steering_limit
        )
        nominal = np.full(horizon, nominal_steering)
        noise = self.mppi_rng.normal(0.0, self.mppi_noise, size=(samples, horizon))
        sequences = np.clip(
            nominal[None, :] + noise, -self.steering_limit, self.steering_limit
        )
        sequences[0] = nominal

        px = np.full(samples, x)
        py = np.full(samples, y)
        pyaw = np.full(samples, yaw)
        cost = np.zeros(samples)
        window_start = index - 10
        indices = (window_start + np.arange(140)) % self.n
        path = self.xy[indices]
        path_psi = self.path_psi[indices]
        for step in range(horizon):
            delta = sequences[:, step]
            px = px + speed * np.cos(pyaw) * dt
            py = py + speed * np.sin(pyaw) * dt
            pyaw = pyaw + speed / WHEELBASE * np.tan(delta) * dt
            d2 = (px[:, None] - path[None, :, 0]) ** 2 + (
                py[:, None] - path[None, :, 1]
            ) ** 2
            nearest = np.argmin(d2, axis=1)
            dx = px - path[nearest, 0]
            dy = py - path[nearest, 1]
            cross = dx * np.sin(path_psi[nearest]) - dy * np.cos(path_psi[nearest])
            heading = self._wrap_angle(path_psi[nearest] - pyaw)
            cost += (
                self.mppi_cost_cross_track * cross * cross
                + self.mppi_cost_heading * heading * heading
                + self.mppi_cost_control * delta * delta
                + self.mppi_cost_prior * (delta - nominal_steering) ** 2
            )
        best = int(np.argmin(cost))
        self.mppi_sequence = np.concatenate(
            (sequences[best, 1:], sequences[best, -1:])
        )
        return float(sequences[best, 0])

    def _publish_drive(self, speed, steering):
        msg = AckermannDriveStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.drive.speed = float(speed)
        msg.drive.steering_angle = float(steering)
        self.drive_pub.publish(msg)


def main(args=None):
    """Run the controller node."""
    rclpy.init(args=args)
    node = PurePursuitNode()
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
