#!/usr/bin/env python3
"""Turn round (clockwise) beyond a threshold and drive back over it on the same line.

Frame: the pose at start. x = the direction the robot came from crossing, so the
threshold is behind it and the way home is -x along y = 0. Never reverses past X_MIN.
"""
import math
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import String

from picarx_control.explorer_node import CLIMB_SPEED, SPEED

ADVANCE = 0.45
X_MIN, X_MAX = 0.20, 0.85
Y_LIMITS = (-0.40, 0.30)
CHECK_X, HOME_X = 0.08, -0.55
TURN = 0.38                 # yaw rate at SPEED, turn radius about 0.3 m

rclpy.init()
node = rclpy.create_node("return_test")
state = {"pose": None, "status": ""}
origin = {}


def on_odom(m):
    q = m.pose.pose.orientation
    x, y = m.pose.pose.position.x, m.pose.pose.position.y
    yaw = 2 * math.atan2(q.z, q.w)
    if not origin:
        origin.update(x=x, y=y, yaw=yaw, last=yaw, turned=0.0)
    origin["turned"] += math.atan2(math.sin(yaw - origin["last"]), math.cos(yaw - origin["last"]))
    origin["last"] = yaw
    c, s = math.cos(origin["yaw"]), math.sin(origin["yaw"])
    dx, dy = x - origin["x"], y - origin["y"]
    state["pose"] = (c * dx + s * dy, -s * dx + c * dy, origin["turned"])


node.create_subscription(Odometry, "/odometry/filtered", on_odom, 20)
node.create_subscription(String, "/base/status", lambda m: state.update(status=m.data), 10)
pub = node.create_publisher(Twist, "/cmd_vel", 10)


def spin(duration):
    end = time.time() + duration
    while time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.02)


def stop():
    pub.publish(Twist())
    spin(0.8)


def report(label):
    x, y, yaw = state["pose"]
    print(f"{label}: x {x * 100:.0f} cm, y {y * 100:.0f} cm, turned {math.degrees(yaw):.0f} deg", flush=True)


def drive(v, w_of, done, limit):
    """Drive until done(). Returns 'done', 'blocked', 'stuck', 'outside' or 'timeout'."""
    state["status"] = ""
    start, mark, mark_time = time.time(), state["pose"], time.time()
    result = "timeout"
    while time.time() - start < limit:
        x, y, _ = state["pose"]
        if done():
            result = "done"
            break
        if not Y_LIMITS[0] < y < Y_LIMITS[1]:
            result = "outside"
            break
        if state["status"].startswith("blocked"):
            result = state["status"]
            break
        if math.dist(mark[:2], state["pose"][:2]) > 0.02:
            mark, mark_time = state["pose"], time.time()
        elif time.time() - mark_time > 2.5:
            result = "stuck"
            break
        msg = Twist()
        msg.linear.x = v
        msg.angular.z = w_of()
        pub.publish(msg)
        spin(0.08)
    stop()
    return result


def fail(reason):
    stop()
    report("STOPPED")
    sys.exit(f"FAILED: {reason}")


end = time.time() + 10
while state["pose"] is None and time.time() < end:
    spin(0.2)
if state["pose"] is None:
    sys.exit("no odometry")

try:
    result = drive(SPEED, lambda: 0.0, lambda: state["pose"][0] >= ADVANCE, 8)
    report(f"advance ({result})")
    if result != "done":
        fail("could not move away from the threshold")

    failures = 0
    for i in range(16):
        yaw = state["pose"][2]
        if yaw <= -math.radians(172):
            break
        direction = 1 if i % 2 == 0 else -1
        goal = max(-math.pi, yaw - math.radians(35))

        def done(goal=goal, direction=direction):
            x, _, now = state["pose"]
            return now <= goal or (x >= X_MAX if direction > 0 else x <= X_MIN)

        result = drive(direction * SPEED, lambda: -TURN, done, 4)
        report(f"turn {'forward' if direction > 0 else 'back'} ({result})")
        if result == "outside":
            fail("drifted too far sideways while turning")
        failures = failures + 1 if result != "done" else 0
        if failures >= 3:
            fail("no room to turn")
    if state["pose"][2] > -math.radians(160):
        fail("did not finish turning")

    def steer():
        x, y, turned = state["pose"]
        heading = turned  # absolute heading in the start frame
        dx, dy = -0.35, -y
        ahead = math.cos(heading) * dx + math.sin(heading) * dy
        left = -math.sin(heading) * dx + math.cos(heading) * dy
        k = max(-3.0, min(3.0, 2 * left / (ahead ** 2 + left ** 2)))
        return k * SPEED

    result = drive(SPEED, steer, lambda: state["pose"][0] <= CHECK_X, 10)
    report(f"approach ({result})")
    x, y, turned = state["pose"]
    heading_error = math.degrees(math.atan2(math.sin(turned - math.pi), math.cos(turned - math.pi)))
    print(f"at the threshold: {y * 100:.0f} cm off the line, heading error {heading_error:.0f} deg")
    if result != "done" or abs(y) > 0.10 or abs(heading_error) > 15:
        fail("not lined up with the paper; not crossing")

    result = drive(CLIMB_SPEED, lambda: steer() * CLIMB_SPEED / SPEED * 0.5,
                   lambda: state["pose"][0] <= HOME_X, 9)
    report(f"cross ({result})")
    print("RESULT:", "back over" if result == "done" else f"FAILED: {result}")
finally:
    pub.publish(Twist())
    node.destroy_node()
    rclpy.shutdown()
