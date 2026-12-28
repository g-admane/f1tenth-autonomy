#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Pose2D, Twist
from nav_msgs.msg import Odometry
import math

class Simulator(Node):
    def __init__(self):
        super().__init__('simulator')
        self.pose = Pose2D()
        self.pose.x = 0.0
        self.pose.y = 0.0
        self.pose.theta = 0.0
        self.v = 0.0
        self.w = 0.0
        self.cmd_sub = self.create_subscription(Twist, '/cmd_vel', self.cmd_callback, 10)
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.timer = self.create_timer(0.02, self.update)

    def cmd_callback(self, msg):
        self.v = msg.linear.x
        self.w = msg.angular.z

    def update(self):
        dt = 0.02
        self.pose.x += self.v * math.cos(self.pose.theta) * dt
        self.pose.y += self.v * math.sin(self.pose.theta) * dt
        self.pose.theta += self.w * dt
        odom = Odometry()
        odom.pose.pose.position.x = self.pose.x
        odom.pose.pose.position.y = self.pose.y
        odom.pose.pose.orientation.z = math.sin(self.pose.theta/2)
        odom.pose.pose.orientation.w = math.cos(self.pose.theta/2)
        self.odom_pub.publish(odom)

def main():
    rclpy.init()
    node = Simulator()
    rclpy.spin(node)

if __name__ == '__main__':
    main()
