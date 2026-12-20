#!/usr/bin/env python3
"""One supervised attempt to climb the low edge straight ahead.

Usage: climb_test.py look   detect and report only
       climb_test.py go     drive at it (needs sllidar, lidar_odom_node, base_node)
       climb_test.py go 45  drive 45 cm straight at climb speed, no camera needed
                            (for a paper ramp, or while the camera distance is uncalibrated)
"""
import math
import subprocess
import sys
import time

import cv2
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

from picarx_control import explore as ex
from picarx_control import stepedge
from picarx_control.explorer_node import CLIMB_PAST, CLIMB_SPEED, SPEED
from picarx_control.motion import clearance, scan_points

FRAME = "/home/arvydas/robot_runtime/manual/climb.jpg"

rclpy.init()
node = rclpy.create_node("climb_test")
state = {"scan": None, "odom": None, "status": []}
node.create_subscription(
    LaserScan, "/scan",
    lambda m: state.update(scan=scan_points(m.ranges, m.angle_min, m.angle_increment)),
    qos_profile_sensor_data)
node.create_subscription(
    Odometry, "/scan_odom",
    lambda m: state.update(odom=(m.pose.pose.position.x, m.pose.pose.position.y)), 10)
node.create_subscription(String, "/base/status", lambda m: state["status"].append(m.data), 10)
pub = node.create_publisher(Twist, "/cmd_vel", 10)


def spin(duration):
    end = time.time() + duration
    while time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.02)


def look():
    subprocess.run(["rpicam-still", "-n", "-t", "800", "--width", "820", "--height", "616",
                    "-o", FRAME], capture_output=True, timeout=8, check=True)
    spin(0.5)
    points = stepedge.obstacle_points(stepedge.find_edges(cv2.imread(FRAME)), state["scan"])
    return ex.edge_ahead((0.0, 0.0, 0.0), points, reach=0.8)


end = time.time() + 8
while (state["scan"] is None or state["odom"] is None) and time.time() < end:
    spin(0.2)
if state["scan"] is None or state["odom"] is None:
    sys.exit("no scan or odometry")

front = clearance(state["scan"], 1)
print(f"lidar clearance ahead: {front:.2f} m")
if sys.argv[1:2] == ["go"] and len(sys.argv) > 2:
    travel = min(0.6, float(sys.argv[2]) / 100)
    print(f"driving {travel * 100:.0f} cm straight")
else:
    edge = look()
    if edge is None:
        sys.exit("no low edge found straight ahead")
    distance, angle = edge
    travel = distance + CLIMB_PAST
    print(f"low edge {distance * 100:.0f} cm ahead, {math.degrees(angle):.0f} deg off head on; "
          f"would drive {travel * 100:.0f} cm")
    if sys.argv[1:] != ["go"]:
        sys.exit()
    if abs(angle) > ex.MAX_CLIMB_ANGLE:
        sys.exit("too oblique, not trying")
if front < travel + 0.28:
    sys.exit("not enough room beyond the edge")

start = state["odom"]
state["status"].clear()
msg = Twist()
msg.linear.x = CLIMB_SPEED
began = time.time()
try:
    while time.time() - began < travel / SPEED + 0.8:
        if math.dist(start, state["odom"]) >= travel:
            break
        if any(s.startswith("blocked") for s in state["status"]):
            break
        pub.publish(msg)
        spin(0.1)
finally:
    pub.publish(Twist())
spin(1.5)
moved = math.dist(start, state["odom"])
blocked = [s for s in state["status"] if s.startswith("blocked")]
print(f"moved {moved * 100:.1f} cm of {travel * 100:.0f} cm in {time.time() - began:.1f} s")
if blocked:
    print(blocked[0])
print("RESULT:", "climbed" if ex.climbed(travel, moved, bool(blocked)) else "failed")
node.destroy_node()
rclpy.shutdown()
