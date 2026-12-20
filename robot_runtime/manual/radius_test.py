#!/usr/bin/env python3
"""Measure the real turn radius: a 40 cm arc forward and back, left then right.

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

from picarx_control.explore import STEER_RADIUS
from picarx_control.motion import clearance, scan_points

SPEED, ARC = 0.12, 0.40

rclpy.init()
node = rclpy.create_node("radius_test")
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


def arc(direction, side):
    """Drive one arc (side 1 = left). Returns False if base_node blocked it."""
    state["status"] = ""
    start = last = state["pose"]
    length, turned, began = 0.0, 0.0, time.time()
    target = ARC - (0.04 if direction < 0 else 0.0)
    msg = Twist()
    msg.linear.x = direction * SPEED
    msg.angular.z = msg.linear.x * side / STEER_RADIUS
    while math.dist(start[:2], state["pose"][:2]) < target and time.time() - began < ARC / SPEED + 1.0:
        if state["status"].startswith("blocked"):
            break
        pub.publish(msg)
        spin(0.08)
    pub.publish(Twist())
    spin(1.5)
    end = state["pose"]
    chord = math.dist(start[:2], end[:2])
    turned = math.atan2(math.sin(end[2] - last[2]), math.cos(end[2] - last[2]))
    half = abs(turned) / 2
    radius = chord / (2 * math.sin(half)) if half > 0.02 else math.inf
    blocked = state["status"] if state["status"].startswith("blocked") else ""
    print(f"{'forward' if direction > 0 else 'reverse'} {'left' if side > 0 else 'right'}: "
          f"moved {chord * 100:.1f} cm, turned {math.degrees(turned):+.1f} deg, "
          f"radius {radius:.2f} m {blocked}", flush=True)
    return not blocked


end = time.time() + 10
while (state["pose"] is None or state["scan"] is None) and time.time() < end:
    spin(0.2)
if state["pose"] is None or state["scan"] is None:
    sys.exit("no odometry or scan")
print(f"clear ahead {clearance(state['scan'], 1):.2f} m, behind {clearance(state['scan'], -1):.2f} m")
if clearance(state["scan"], 1) < ARC + 0.35:
    sys.exit("not enough room ahead")
try:
    for side in (1, -1):
        if not (arc(1, side) and arc(-1, side)):
            print("stopped: blocked")
            break
finally:
    pub.publish(Twist())
    node.destroy_node()
    rclpy.shutdown()
