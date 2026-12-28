#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from ackermann_msgs.msg import AckermannDriveStamped
import numpy as np

class WallFollower(Node):
    def __init__(self):
        super().__init__('wall_follower')
        # Publisher to send drive commands to the car
        self.pub = self.create_publisher(AckermannDriveStamped, '/drive', 10)
        # Subscriber to the LiDAR scan
        self.sub = self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)
        self.speed = 0.8  # Constant forward speed (m/s)
        self.kp = 0.6     # Steering gain (higher = sharper turns)

    def scan_callback(self, msg):
        print("Received scan!")  # <-- Add this
        ranges = np.array(msg.ranges)
        # We want to look at the RIGHT side of the car.
        # F1TENTH LiDAR angles: 0 = forward, positive = left, negative = right.
        # We look at angles between -0.8 rad and -0.3 rad (roughly 45 to 90 degrees right).
        total_dist = 0.0
        count = 0
        
        for i, r in enumerate(ranges):
            angle = msg.angle_min + i * msg.angle_increment
            if -0.8 < angle < -0.3:  # Right side region
                if r < 10.0 and r > 0.1:  # Filter out inf and noise
                    total_dist += r
                    count += 1
        
        if count > 0:
            avg_dist = total_dist / count  # Average distance to the right wall
            target_dist = 0.6  # We want to stay 0.6 meters from the wall
            
            # Error = current distance - desired distance
            error = avg_dist - target_dist
            
            # P-controller: steering = -Kp * error
            # Negative sign: if too close (error negative), steer right (negative angle)
            # If too far (error positive), steer left (positive angle)
            steer = -self.kp * error
            
            # Clamp steering angle to safe range
            steer = max(-0.34, min(0.34, steer))
            
            # Send the command
            msg = AckermannDriveStamped()
            msg.drive.speed = self.speed
            msg.drive.steering_angle = steer
            self.pub.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = WallFollower()
    rclpy.spin(node)

if __name__ == '__main__':
    main()
