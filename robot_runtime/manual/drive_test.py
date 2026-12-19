#!/usr/bin/env python3
"""Send one short /cmd_vel motion to base_node and compare odometry with the lidar.

Usage: drive_test.py V W SECONDS   (V=0 W=0 SECONDS=0 only reports the surroundings)
Needs sllidar, lidar_odom_node and base_node.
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

from picarx_control.motion import clearance, icp, scan_points

v, w, seconds = (float(a) for a in sys.argv[1:4])
v = max(-0.15, min(0.15, v))
seconds = max(0.0, min(2.0, seconds))

rclpy.init()
node = rclpy.create_node("drive_test")
data = {"scan": None, "odom": None, "status": []}
node.create_subscription(
    LaserScan, "/scan",
    lambda m: data.update(scan=scan_points(m.ranges, m.angle_min, m.angle_increment)),
    qos_profile_sensor_data)
node.create_subscription(Odometry, "/scan_odom", lambda m: data.update(odom=m.pose.pose), 10)
node.create_subscription(String, "/base/status", lambda m: data["status"].append(m.data), 10)
pub = node.create_publisher(Twist, "/cmd_vel", 10)


def spin(duration):
    end = time.time() + duration
    while time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.05)


def snapshot():
    p = data["odom"]
    yaw = 2 * math.atan2(p.orientation.z, p.orientation.w)
    return data["scan"], (p.position.x, p.position.y, yaw)


def move(speed, turn):
    msg = Twist()
    msg.linear.x, msg.angular.z = speed, turn
    pub.publish(msg)


end = time.time() + 8
while (data["scan"] is None or data["odom"] is None) and time.time() < end:
    spin(0.2)
if data["scan"] is None or data["odom"] is None:
    sys.exit("no scan or odometry")
spin(0.5)
scan0, odom0 = snapshot()
data["status"].clear()
try:
    start = time.time()
    while time.time() - start < seconds:
        move(v, w)
        spin(0.1)
finally:
    move(0.0, 0.0)
spin(1.2)
scan1, odom1 = snapshot()

seen = list(dict.fromkeys(s.split(" servo")[0] for s in data["status"] if s not in ("idle", "stop")))
c, s = math.cos(odom0[2]), math.sin(odom0[2])
dx, dy = odom1[0] - odom0[0], odom1[1] - odom0[1]
turn = math.degrees(math.atan2(math.sin(odom1[2] - odom0[2]), math.cos(odom1[2] - odom0[2])))
print("status:", seen or "-")
print(f"odometry: forward {(c * dx + s * dy) * 100:.1f} cm, left {(-s * dx + c * dy) * 100:.1f} cm, turn {turn:.1f} deg")
direct = icp(scan0, scan1)
if direct:
    (x, y, a), err = direct
    print(f"direct scan match: forward {x * 100:.1f} cm, left {y * 100:.1f} cm, "
          f"turn {math.degrees(a):.1f} deg, err {err * 100:.1f} cm")
for name, d in (("front", 1), ("back", -1)):
    print(f"{name} clearance: {clearance(scan0, d):.2f} -> {clearance(scan1, d):.2f} m")
node.destroy_node()
rclpy.shutdown()
