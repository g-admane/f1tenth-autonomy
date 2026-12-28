#!/usr/bin/env python3

from visualization_msgs.msg import Marker, MarkerArray
import rclpy
from rclpy.node import Node
import math
import numpy as np
from geometry_msgs.msg import Twist, TransformStamped
from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from tf2_ros import TransformBroadcaster

class SimulatorNode(Node):
    def __init__(self):
        super().__init__('simulator_node')

        # ----- Car state -----
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        self.v = 0.0
        self.omega = 0.0
        self.marker_pub = self.create_publisher(MarkerArray, '/track_markers', 10)
        # ----- Build the Race Track (Walls as line segments) -----
        # We'll make an oval (like Monza) with a chicane on the bottom straight.
        self.track_width = 1.5
        self.walls = self.generate_track_walls()

        # ----- LiDAR parameters -----
        self.angle_min = -math.pi
        self.angle_max = math.pi
        self.angle_increment = math.pi / 180.0  # 1 degree
        self.range_min = 0.1
        self.range_max = 15.0
        self.num_beams = int((self.angle_max - self.angle_min) / self.angle_increment) + 1

        # ----- ROS interfaces -----
        self.cmd_sub = self.create_subscription(Twist, '/cmd_vel', self.cmd_callback, 10)
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.laser_pub = self.create_publisher(LaserScan, '/scan', 10)
        self.tf_broadcaster = TransformBroadcaster(self)

        # ----- Simulation timer (20 Hz) -----
        self.timer = self.create_timer(0.05, self.update)
        self.get_logger().info("Simulator started with a real race track!")
        self.publish_track_markers()

    
    def publish_track_markers(self):
        """Publish the centerline of the track as a LineStrip marker for RViz."""
        marker = Marker()
        marker.header.frame_id = "odom"
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = "track"
        marker.id = 0
        marker.type = Marker.LINE_STRIP
        marker.action = Marker.ADD
        marker.scale.x = 0.05  # line thickness
        marker.color.a = 1.0
        marker.color.r = 1.0
        marker.color.g = 1.0
        marker.color.b = 0.0  # yellow line

        # We need to store the center_points during generation.
        # Modify generate_track_walls to return both walls and center_points.
        # For simplicity, let's generate the centerline again here.
        # I'll just copy the centerline generation logic from generate_track_walls.
        straight_len = 6.0
        corner_radius = 3.0
        center_points = []
        for x in np.linspace(-straight_len/2, straight_len/2, 20):
            center_points.append((x, corner_radius))
        for angle in np.linspace(0, math.pi, 20):
            x = straight_len/2 + corner_radius * math.cos(angle)
            y = corner_radius * math.sin(angle)
            center_points.append((x, y))
        for x in np.linspace(straight_len/2, -straight_len/2, 30):
            progress = (x + straight_len/2) / straight_len
            wiggle = 1.5 * math.sin(progress * 3.0 * math.pi)
            y = -corner_radius + wiggle
            center_points.append((x, y))
        for angle in np.linspace(-math.pi, 0, 20):
            x = -straight_len/2 + corner_radius * math.cos(angle)
            y = corner_radius * math.sin(angle)
            center_points.append((x, y))

        for (x, y) in center_points:
            p = Point()
            p.x = x
            p.y = y
            p.z = 0.0
            marker.points.append(p)

        marker_array = MarkerArray()
        marker_array.markers.append(marker)
        self.marker_pub.publish(marker_array)
        self.get_logger().info("Track marker published to RViz")
    
    
    def generate_track_walls(self):
        """Generate inner and outer walls for an oval + chicane."""
        walls = []
        # Centerline points for half the track (we mirror for symmetry)
        # Define a custom loop: Right straight, bottom chicane, left curve, top straight.
        # We'll just generate points for a "rounded rectangle" with a wiggle.
        
        # Parameters
        straight_len = 6.0
        corner_radius = 3.0
        # Generate centerline
        center_points = []
        # Top straight (left to right)
        for x in np.linspace(-straight_len/2, straight_len/2, 20):
            center_points.append((x, corner_radius))
        # Right curve (top to bottom)
        for angle in np.linspace(0, math.pi, 20):
            x = straight_len/2 + corner_radius * math.cos(angle)
            y = corner_radius * math.sin(angle)
            center_points.append((x, y))
        # Bottom straight (right to left) WITH CHICANE
        for x in np.linspace(straight_len/2, -straight_len/2, 30):
            # Chicane: wiggle in the Y direction
            progress = (x + straight_len/2) / straight_len  # 0 to 1
            wiggle = 1.5 * math.sin(progress * 3.0 * math.pi)  # 1.5 bumps
            y = -corner_radius + wiggle
            center_points.append((x, y))
        # Left curve (bottom to top)
        for angle in np.linspace(-math.pi, 0, 20):
            x = -straight_len/2 + corner_radius * math.cos(angle)
            y = corner_radius * math.sin(angle)
            center_points.append((x, y))

        # Now convert centerline to inner/outer walls
        half_w = self.track_width / 2.0
        for i in range(len(center_points)):
            p1 = center_points[i]
            p2 = center_points[(i + 1) % len(center_points)]
            dx = p2[0] - p1[0]
            dy = p2[1] - p1[1]
            length = math.hypot(dx, dy)
            if length == 0:
                continue
            # Normal perpendicular (pointing outward)
            nx = -dy / length
            ny = dx / length
            
            # Outer wall point
            ow1 = (p1[0] + nx * half_w, p1[1] + ny * half_w)
            ow2 = (p2[0] + nx * half_w, p2[1] + ny * half_w)
            # Inner wall point
            iw1 = (p1[0] - nx * half_w, p1[1] - ny * half_w)
            iw2 = (p2[0] - nx * half_w, p2[1] - ny * half_w)
            
            walls.append((ow1[0], ow1[1], ow2[0], ow2[1]))
            walls.append((iw1[0], iw1[1], iw2[0], iw2[1]))
        
        self.get_logger().info(f"Generated {len(walls)} wall segments.")
        return walls

    def ray_intersects_wall(self, ox, oy, dx, dy, ax, ay, bx, by):
        """Check intersection of ray (ox,oy)+t*(dx,dy) with segment (ax,ay)-(bx,by)."""
        denom = dx * (ay - by) + dy * (bx - ax)
        if abs(denom) < 1e-6:
            return float('inf')  # parallel
        t = ((ax - ox) * (ay - by) + (ay - oy) * (bx - ax)) / denom
        u = ((ax - ox) * dy + (oy - ay) * dx) / denom
        if 0.0 <= u <= 1.0 and t > 0.0:
            return t
        return float('inf')

    def cmd_callback(self, msg):
        self.v = msg.linear.x
        self.omega = msg.angular.z

    def update(self):
        dt = 0.05

        # ----- Motion model -----
        self.x += self.v * math.cos(self.theta) * dt
        self.y += self.v * math.sin(self.theta) * dt
        self.theta += self.omega * dt

        # ----- Publish Odometry -----
        odom = Odometry()
        odom.header.stamp = self.get_clock().now().to_msg()
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        q = self.euler_to_quat(0, 0, self.theta)
        odom.pose.pose.orientation = q
        odom.twist.twist.linear.x = self.v
        odom.twist.twist.angular.z = self.omega
        self.odom_pub.publish(odom)

        # ----- TF -----
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_link'
        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.rotation = q
        self.tf_broadcaster.sendTransform(t)

        # ----- Simulate LiDAR (Raycasting to walls) -----
        laser = LaserScan()
        laser.header.stamp = self.get_clock().now().to_msg()
        laser.header.frame_id = 'base_link'
        laser.angle_min = self.angle_min
        laser.angle_max = self.angle_max
        laser.angle_increment = self.angle_increment
        laser.range_min = self.range_min
        laser.range_max = self.range_max

        ranges = []
        for i in range(self.num_beams):
            angle = self.angle_min + i * self.angle_increment
            global_angle = self.theta + angle
            dx = math.cos(global_angle)
            dy = math.sin(global_angle)

            min_dist = self.range_max
            for (ax, ay, bx, by) in self.walls:
                d = self.ray_intersects_wall(self.x, self.y, dx, dy, ax, ay, bx, by)
                if d < min_dist:
                    min_dist = d

            if min_dist < self.range_min:
                min_dist = self.range_min
            if min_dist > self.range_max:
                min_dist = self.range_max
            ranges.append(min_dist)

        laser.ranges = ranges
        self.laser_pub.publish(laser)

    def euler_to_quat(self, roll, pitch, yaw):
        from geometry_msgs.msg import Quaternion
        q = Quaternion()
        q.x = math.sin(roll/2) * math.cos(pitch/2) * math.cos(yaw/2) - math.cos(roll/2) * math.sin(pitch/2) * math.sin(yaw/2)
        q.y = math.cos(roll/2) * math.sin(pitch/2) * math.cos(yaw/2) + math.sin(roll/2) * math.cos(pitch/2) * math.sin(yaw/2)
        q.z = math.cos(roll/2) * math.cos(pitch/2) * math.sin(yaw/2) - math.sin(roll/2) * math.sin(pitch/2) * math.cos(yaw/2)
        q.w = math.cos(roll/2) * math.cos(pitch/2) * math.cos(yaw/2) + math.sin(roll/2) * math.sin(pitch/2) * math.sin(yaw/2)
        return q

def main(args=None):
    rclpy.init(args=args)
    node = SimulatorNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
