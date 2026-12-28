#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import numpy as np
import math  # <-- ADD THIS

class Controller(Node):
    def __init__(self):
        super().__init__('controller')
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        self.waypoints = [[5.0, 5.0], [10.0, 0.0], [5.0, -5.0], [0.0, 0.0]]
        self.x = 0.0; self.y = 0.0; self.yaw = 0.0
        self.target_idx = 0
        self.kp = 1.5

    def odom_callback(self, msg):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        self.yaw = 2 * math.atan2(q.z, q.w)
        self.control()

    def control(self):
        if self.target_idx >= len(self.waypoints):
            return
        target = self.waypoints[self.target_idx]
        dx = target[0] - self.x
        dy = target[1] - self.y
        dist = math.hypot(dx, dy)
        if dist < 0.3:
            self.target_idx += 1
            return
        angle = math.atan2(dy, dx) - self.yaw
        angle = np.clip(angle, -1.57, 1.57)
        steer = self.kp * angle
        speed = 0.5
        cmd = Twist()
        cmd.linear.x = speed
        cmd.angular.z = steer
        self.cmd_pub.publish(cmd)

def main():
    rclpy.init()
    node = Controller()
    rclpy.spin(node)

if __name__ == '__main__':
    main()
