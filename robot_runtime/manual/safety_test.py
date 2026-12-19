#!/usr/bin/env python3
"""Stop tests for base_node, measured with lidar odometry.

Usage: safety_test.py once   one /cmd_vel message, then silence (watchdog)
       safety_test.py term   drive 2.5 s, SIGTERM base_node after 0.8 s
       safety_test.py wall   drive 2.0 s (start base_node with a large stop_front)
"""
import subprocess
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import String

mode = sys.argv[1]
rclpy.init()
node = rclpy.create_node("safety_test")
state = {"x": None, "y": 0.0, "status": []}
node.create_subscription(
    Odometry, "/scan_odom",
    lambda m: state.update(x=m.pose.pose.position.x, y=m.pose.pose.position.y), 10)
node.create_subscription(String, "/base/status", lambda m: state["status"].append(m.data), 10)
pub = node.create_publisher(Twist, "/cmd_vel", 10)


def spin(duration):
    end = time.time() + duration
    while time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.02)


def travelled(since):
    return ((state["x"] - since[0]) ** 2 + (state["y"] - since[1]) ** 2) ** 0.5 * 100


while state["x"] is None:
    spin(0.2)
spin(1.0)
start = (state["x"], state["y"])
msg = Twist()
msg.linear.x = 0.12
killed_at, t0 = None, time.time()
try:
    if mode == "once":
        pub.publish(msg)
        spin(2.5)
    else:
        while time.time() - t0 < (2.5 if mode == "term" else 2.0):
            pub.publish(msg)
            spin(0.1)
            if mode == "term" and killed_at is None and time.time() - t0 > 0.8:
                subprocess.run(["pkill", "-TERM", "-f", "lib/picarx_control/[b]ase_node"])
                killed_at = (state["x"], state["y"])
finally:
    pub.publish(Twist())
spin(1.0)
end_pose = (state["x"], state["y"])
spin(1.0)
print(f"{mode}: travelled {travelled(start):.1f} cm, still moving afterwards {travelled(end_pose):.1f} cm")
if killed_at:
    print(f"after SIGTERM: {travelled(killed_at):.1f} cm")
print("status:", list(dict.fromkeys(s.split(' servo')[0] for s in state["status"])))
node.destroy_node()
rclpy.shutdown()
