#!/usr/bin/env python3
"""Short turns through /cmd_vel; compares yaw from the IMU, the lidar and the EKF.

Needs start_explorer_mapping.sh running. base_node vetoes unsafe motion.
"""
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from std_msgs.msg import String

# forward left, back right, forward right, back left: ends near the starting heading
MOVES = [(0.12, 0.35), (-0.12, -0.35), (0.12, -0.35), (-0.12, 0.35)]

rclpy.init()
node = rclpy.create_node("turn_test")
state = {"gyro": 0.0, "stamp": None, "scan": None, "ekf": None, "status": []}


def on_imu(m):
    t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
    if state["stamp"] is not None:
        state["gyro"] += m.angular_velocity.z * (t - state["stamp"])
    state["stamp"] = t


def yaw_of(m):
    q = m.pose.pose.orientation
    return 2 * math.atan2(q.z, q.w)


node.create_subscription(Imu, "/imu", on_imu, 50)
node.create_subscription(Odometry, "/scan_odom", lambda m: state.update(scan=yaw_of(m)), 10)
node.create_subscription(Odometry, "/odometry/filtered", lambda m: state.update(ekf=yaw_of(m)), 20)
node.create_subscription(String, "/base/status", lambda m: state["status"].append(m.data), 10)
pub = node.create_publisher(Twist, "/cmd_vel", 10)


def spin(duration):
    end = time.time() + duration
    while time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.02)


def angles():
    return state["gyro"], state["scan"], state["ekf"]


def delta(a, b):
    return math.degrees(math.atan2(math.sin(b - a), math.cos(b - a)))


end = time.time() + 10
while None in (state["stamp"], state["scan"], state["ekf"]):
    if time.time() > end:
        raise SystemExit("imu, scan_odom or filtered odometry missing")
    spin(0.2)

for v, w in MOVES:
    before = angles()
    state["status"].clear()
    msg = Twist()
    msg.linear.x, msg.angular.z = v, w
    start = time.time()
    try:
        while time.time() - start < 1.0:
            pub.publish(msg)
            spin(0.1)
    finally:
        pub.publish(Twist())
    spin(1.5)
    gyro, scan, ekf = (delta(a, b) for a, b in zip(before, angles()))
    blocked = [s for s in state["status"] if s.startswith("blocked")]
    print(f"v={v:+.2f} w={w:+.2f}: imu {gyro:+.1f}  lidar {scan:+.1f}  ekf {ekf:+.1f} deg"
          + (f"  [{blocked[0]}]" if blocked else ""))
    if blocked:
        break

node.destroy_node()
rclpy.shutdown()
