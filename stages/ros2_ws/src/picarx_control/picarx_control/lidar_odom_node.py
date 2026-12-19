#!/usr/bin/env python3
"""Odometry measured from the lidar: match each scan against a keyframe scan.

Publishes /scan_odom. TF odom->base_link is left to the EKF.
"""
import math

import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

from picarx_control.motion import icp, scan_points

KEY_DISTANCE = 0.10
KEY_ANGLE = math.radians(10)


def compose(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    yaw = math.atan2(math.sin(a[2] + b[2]), math.cos(a[2] + b[2]))
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], yaw)


class LidarOdomNode(Node):
    def __init__(self):
        super().__init__("lidar_odom_node")
        self.key_points, self.key_pose = None, (0.0, 0.0, 0.0)
        self.relative = (0.0, 0.0, 0.0)
        self.pose, self.stamp = (0.0, 0.0, 0.0), None
        self.pub = self.create_publisher(Odometry, "/scan_odom", 10)
        # depth 1: if matching is slow, skip old scans instead of queueing them
        qos = qos_profile_sensor_data
        qos.depth = 1
        self.create_subscription(LaserScan, "/scan", self.on_scan, qos)

    def on_scan(self, msg):
        points = scan_points(msg.ranges, msg.angle_min, msg.angle_increment)
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.key_points is None:
            self.key_points, self.stamp = points, stamp
            return
        match = icp(self.key_points, points, self.relative)
        if match is None:
            self.get_logger().warn("scan match failed", throttle_duration_sec=2.0)
            self.key_points, self.key_pose, self.relative = points, self.pose, (0.0, 0.0, 0.0)
            self.stamp = stamp
            return
        self.relative, error = match
        pose = compose(self.key_pose, self.relative)
        self.publish(msg.header.stamp, pose, max(stamp - self.stamp, 1e-3), error)
        self.pose, self.stamp = pose, stamp
        if (math.hypot(self.relative[0], self.relative[1]) > KEY_DISTANCE
                or abs(self.relative[2]) > KEY_ANGLE):
            self.key_points, self.key_pose, self.relative = points, pose, (0.0, 0.0, 0.0)

    def publish(self, stamp, pose, dt, error):
        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = "odom"
        odom.child_frame_id = "base_link"
        odom.pose.pose.position.x, odom.pose.pose.position.y = pose[0], pose[1]
        odom.pose.pose.orientation.z = math.sin(pose[2] / 2)
        odom.pose.pose.orientation.w = math.cos(pose[2] / 2)
        dx, dy = pose[0] - self.pose[0], pose[1] - self.pose[1]
        c, s = math.cos(self.pose[2]), math.sin(self.pose[2])
        turn = math.atan2(math.sin(pose[2] - self.pose[2]), math.cos(pose[2] - self.pose[2]))
        odom.twist.twist.linear.x = (c * dx + s * dy) / dt
        odom.twist.twist.linear.y = (-s * dx + c * dy) / dt
        odom.twist.twist.angular.z = turn / dt
        var = max(error, 0.01) ** 2
        for i in (0, 7, 35):
            odom.pose.covariance[i] = var
            odom.twist.covariance[i] = var / dt ** 2
        self.pub.publish(odom)


def main(args=None):
    rclpy.init(args=args)
    node = LidarOdomNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
