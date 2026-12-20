#!/usr/bin/env python3
"""Drive straight and measure how far the car drifts. Usage: straight_test.py [cm]

Needs sllidar, lidar_odom_node, EKF and base_node. base_node still vetoes obstacles.
"""
import math
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

from picarx_control.motion import clearance, scan_points

SPEED, COAST = 0.12, 0.04
target = float(sys.argv[1]) / 100 if len(sys.argv) > 1 else 0.9

rclpy.init()
node = rclpy.create_node("straight_test")
state = {"pose": None, "scan": None, "status": ""}


def on_odom(m):
    q = m.pose.pose.orientation
    state["pose"] = (m.pose.pose.position.x, m.pose.pose.position.y, 2 * math.atan2(q.z, q.w))


node.create_subscription(Odometry, "/odometry/filtered", on_odom, 20)
node.create_subscription(
    LaserScan, "/scan",
    lambda m: state.update(scan=scan_points(m.ranges, m.angle_min, m.angle_increment)),
    qos_profile_sensor_data)
node.create_subscription(String, "/base/status", lambda m: state.update(status=m.data), 10)
pub = node.create_publisher(Twist, "/cmd_vel", 10)


def spin(duration):
    end = time.time() + duration
    while time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.02)


end = time.time() + 10
while (state["pose"] is None or state["scan"] is None) and time.time() < end:
    spin(0.2)
if state["pose"] is None or state["scan"] is None:
    sys.exit("no odometry or scan")
ahead = clearance(state["scan"], 1)
print(f"clear ahead {ahead:.2f} m")
if ahead < target + 0.30:
    sys.exit("NOT DRIVEN: not enough room ahead")

start = state["pose"]
state["status"] = ""
msg = Twist()
msg.linear.x = SPEED
began = time.time()
servo = ""
try:
    while math.dist(start[:2], state["pose"][:2]) < target - COAST and time.time() - began < target / SPEED + 2:
        if state["status"].startswith("blocked"):
            break
        if state["status"].startswith("drive"):
            servo = state["status"]
        pub.publish(msg)
        spin(0.08)
finally:
    pub.publish(Twist())
spin(1.5)
x, y, yaw = state["pose"]
c, s = math.cos(start[2]), math.sin(start[2])
forward = (x - start[0]) * c + (y - start[1]) * s
left = -(x - start[0]) * s + (y - start[1]) * c
turned = math.degrees(math.atan2(math.sin(yaw - start[2]), math.cos(yaw - start[2])))
length = math.hypot(forward, left)
print(f"moved {length * 100:.1f} cm: forward {forward * 100:.1f}, left {left * 100:+.1f} cm, "
      f"turned {turned:+.1f} deg (+ = left); last {servo}")
if state["status"].startswith("blocked"):
    print(state["status"])
if length > 0.2 and abs(turned) > 1:
    # bicycle model: curvature = tan(angle) / wheelbase
    error = math.degrees(math.atan(0.17 * math.radians(turned) / length))
    print(f"steering centre is off by about {abs(error):.1f} deg to the {'left' if error > 0 else 'right'}")
node.destroy_node()
rclpy.shutdown()
