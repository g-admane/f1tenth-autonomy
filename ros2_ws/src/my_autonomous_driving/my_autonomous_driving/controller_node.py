#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
import math
import numpy as np
import os
from geometry_msgs.msg import Twist, PoseWithCovarianceStamped
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Point
from ament_index_python.packages import get_package_share_directory

class ProRacerController(Node):
    def __init__(self):
        super().__init__('pro_racer_controller')

        # ----- 1. Load the CSV (semicolon separator) -----
        self.raceline_x = np.array([])
        self.raceline_y = np.array([])
        self.raceline_curv = np.array([])

        try:
            pkg_dir = get_package_share_directory('my_autonomous_driving')
            csv_path = os.path.join(pkg_dir, 'config', 'Nuerburgring_raceline.csv')
            self.get_logger().info(f"Looking for raceline at: {csv_path}")

            x_vals, y_vals, curv_vals = [], [], []
            with open(csv_path, 'r') as f:
                for line in f:
                    if not line.strip() or line.startswith('#'):
                        continue
                    parts = line.strip().split(';')
                    if len(parts) >= 3:
                        try:
                            x = float(parts[1].strip())
                            y = float(parts[2].strip())
                            curv = float(parts[4].strip()) if len(parts) > 4 else 0.0
                            x_vals.append(x); y_vals.append(y); curv_vals.append(curv)
                        except:
                            continue
            if len(x_vals) == 0:
                raise ValueError("No data rows found")

            self.raceline_x = np.array(x_vals)
            self.raceline_y = np.array(y_vals)
            self.raceline_curv = np.array(curv_vals)

            # Scale to fit the simulator (map is ~150m, simulator ~10m)
            scale = 0.02
            x0 = self.raceline_x[0] * scale
            y0 = self.raceline_y[0] * scale
            self.raceline_x = (self.raceline_x * scale) - x0
            self.raceline_y = (self.raceline_y * scale) - y0
            self.get_logger().info(f"✅ Loaded {len(self.raceline_x)} points from CSV.")
        except Exception as e:
            self.get_logger().error(f"CSV load failed: {e}. Using dummy line.")
            self.raceline_x = np.linspace(0, 5, 100)
            self.raceline_y = np.zeros(100)
            self.raceline_curv = np.zeros(100)

        # ----- 2. Parameters -----
        self.max_speed = 2.0
        self.min_speed = 0.5
        self.stanley_gain = 1.2
        self.lookahead_steps = 15

        # ----- 3. State -----
        self.current_pose = None   # from /amcl_pose or /odom
        self.latest_scan = None
        self.lap_count = 0
        self.prev_dist_to_start = float('inf')
        if len(self.raceline_x) > 0:
            self.start_x, self.start_y = self.raceline_x[0], self.raceline_y[0]

        # ----- 4. ROS Interfaces -----
        self.pose_sub = self.create_subscription(
            PoseWithCovarianceStamped, '/amcl_pose', self.pose_callback, 10)
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.path_pub = self.create_publisher(Path, '/tracked_path', 10)

        self.timer = self.create_timer(0.02, self.control_loop)
        self.get_logger().info("🏁 Controller ready!")

    def pose_callback(self, msg):
        self.current_pose = msg.pose.pose

    def odom_callback(self, msg):
        if self.current_pose is None:
            self.current_pose = msg.pose.pose

    def scan_callback(self, msg):
        self.latest_scan = msg

    def get_speed_for_curvature(self, curvature):
        if abs(curvature) < 0.001:
            return self.max_speed
        speed = self.max_speed / (1.0 + abs(curvature) * 1.5)
        return max(self.min_speed, min(self.max_speed, speed))

    def control_loop(self):
        if self.current_pose is None or len(self.raceline_x) == 0:
            return

        car_x = self.current_pose.position.x
        car_y = self.current_pose.position.y
        q = self.current_pose.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        car_yaw = math.atan2(siny_cosp, cosy_cosp)

        # Find closest point on path
        dx = self.raceline_x - car_x
        dy = self.raceline_y - car_y
        dists = np.hypot(dx, dy)
        closest_idx = np.argmin(dists)

        # Heading error
        next_idx = (closest_idx + 1) % len(self.raceline_x)
        path_dx = self.raceline_x[next_idx] - self.raceline_x[closest_idx]
        path_dy = self.raceline_y[next_idx] - self.raceline_y[closest_idx]
        path_len = max(0.01, math.hypot(path_dx, path_dy))
        path_heading = math.atan2(path_dy, path_dx)
        heading_error = math.atan2(math.sin(path_heading - car_yaw), math.cos(path_heading - car_yaw))

        # Cross-track error
        cross_track = - (path_dx * (car_y - self.raceline_y[closest_idx]) -
                         path_dy * (car_x - self.raceline_x[closest_idx])) / path_len

        # Stanley steering
        speed = self.max_speed
        steering = heading_error + math.atan2(self.stanley_gain * cross_track, speed + 0.5)
        steering = max(-0.8, min(0.8, steering))

        # Speed from lookahead curvature
        lookahead_idx = min(closest_idx + self.lookahead_steps, len(self.raceline_x) - 1)
        speed = self.get_speed_for_curvature(self.raceline_curv[lookahead_idx])

        # (LiDAR safety disabled for now – you can re-enable later)
        cmd = Twist()
        cmd.linear.x = speed
        cmd.angular.z = steering
        self.cmd_pub.publish(cmd)

        # Lap counting
        dist_to_start = math.hypot(car_x - self.start_x, car_y - self.start_y)
        if dist_to_start < 0.5 and self.prev_dist_to_start > 1.0:
            self.lap_count += 1
            self.get_logger().info(f"🏁 LAP {self.lap_count} COMPLETE!")
        self.prev_dist_to_start = dist_to_start

def main(args=None):
    rclpy.init(args=args)
    node = ProRacerController()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
