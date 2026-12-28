#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from ackermann_msgs.msg import AckermannDriveStamped
import numpy as np

class SmartWallFollower(Node):
    def __init__(self):
        super().__init__('smart_wall_follower')
        # Publishers & Subscribers (using the topics you confirmed)
        self.pub = self.create_publisher(AckermannDriveStamped, '/drive', 10)
        self.sub = self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)
        
        # Tuning parameters
        self.kp = 0.9          # Steering gain (higher = sharper turns)
        self.target_dist = 0.55 # Desired distance to right wall (meters)
        self.max_speed = 0.8    # Maximum forward speed
        self.min_front_dist = 0.7 # If something is closer than this, slam brakes

    def scan_callback(self, msg):
        ranges = np.array(msg.ranges)
        # Fix infinite values (LiDAR returns 'inf' for no obstacle)
        ranges[np.isinf(ranges)] = 30.0
        
        # --- 1. FRONT OBSTACLE DETECTION (Angles between -20° and +20°) ---
        front_dist = 30.0
        for i, r in enumerate(ranges):
            angle = msg.angle_min + i * msg.angle_increment
            if -0.35 < angle < 0.35:  # Looking straight ahead
                if r < front_dist:
                    front_dist = r

        # --- 2. RIGHT WALL DETECTION (Angles between -45° and -90°) ---
        right_sum = 0.0
        right_count = 0
        for i, r in enumerate(ranges):
            angle = msg.angle_min + i * msg.angle_increment
            if -0.9 < angle < -0.3:  # Right side of the car
                if 0.1 < r < 10.0:
                    right_sum += r
                    right_count += 1

        # --- 3. STEERING CALCULATION (P-Controller) ---
        if right_count > 0:
            avg_right_dist = right_sum / right_count
            error = avg_right_dist - self.target_dist
            # Steer left (positive) if too far from wall, right (negative) if too close
            steer = -self.kp * error
            steer = np.clip(steer, -0.34, 0.34)  # Max steering angle
        else:
            # Lost the wall! Steer left slightly to find it
            steer = 0.2

        # --- 4. SPEED CONTROL (Slow down for obstacles/corners) ---
        if front_dist < self.min_front_dist:
            # Emergency braking: obstacle right in front
            speed = 0.1
        else:
            # Base speed + speed up if the path ahead is clear
            speed = self.max_speed
            # Actually, let's keep it constant but safe for the Levin map
            speed = 0.6  

        # --- 5. PUBLISH THE COMMAND ---
        msg = AckermannDriveStamped()
        msg.drive.speed = speed
        msg.drive.steering_angle = steer
        self.pub.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = SmartWallFollower()
    rclpy.spin(node)

if __name__ == '__main__':
    main()
