#!/usr/bin/env python3
"""Manual exploration probe: one short, guarded maneuver with measured result.

Usage:
  probe.py                      sensors only
  probe.py SPEED STEER SECONDS  drive (SPEED < 0 is backward), then report
  add --photo PAN TILT          take a picture afterwards (look.jpg)

Needs a running lidar node (/scan). No other process may own the Picarx.
"""
import math
import signal
import subprocess
import sys
import time
from pathlib import Path

HOME = Path("/home/arvydas")
for p in (HOME / "03_picarx_base_hw/.venv/lib/python3.12/site-packages",
          HOME / "vendor/picar-x", HOME / "vendor/robot-hat"):
    sys.path.append(str(p))

import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from picarx import Picarx

HALF_WIDTH = 0.11     # corridor the robot sweeps, m
STOP_FRONT = 0.28     # lidar-to-obstacle distance that stops forward motion
STOP_BACK = 0.25
STOP_SONAR_CM = 15
MAX_SECONDS = 1.5
MAX_SPEED = 30
CLIFF_RAW = 200       # dark wood reads ~600; library default 500 gives false stops
ADC_GARBAGE = [2571, 3085, 3599]  # bytes returned on a bad I2C read


def points(msg):
    """Scan as robot-frame XY (x forward). The lidar is mounted rotated 180 deg."""
    r = np.array(msg.ranges)
    a = msg.angle_min + np.arange(len(r)) * msg.angle_increment + math.pi
    ok = np.isfinite(r) & (r > 0.12) & (r < 8.0)
    return np.c_[r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])]


def corridor(pts, direction, steer_deg=0.0):
    x = pts[:, 0] * direction
    mask = (x > 0.05) & (np.abs(pts[:, 1]) < HALF_WIDTH)
    return float(x[mask].min()) if mask.any() else 9.0


def sectors(pts):
    """Nearest obstacle in 8 directions, angles counter-clockwise from front."""
    ang = np.degrees(np.arctan2(pts[:, 1], pts[:, 0]))
    dist = np.hypot(pts[:, 0], pts[:, 1])
    out = {}
    for name, c in (("F", 0), ("FL", 45), ("L", 90), ("BL", 135),
                    ("B", 180), ("BR", -135), ("R", -90), ("FR", -45)):
        m = np.abs((ang - c + 180) % 360 - 180) < 22.5
        out[name] = round(float(dist[m].min()), 2) if m.any() else None
    return out


def icp(before, after, yaw0):
    """Robot motion (dx, dy, dyaw) between two scans, plus fit error."""
    c, s = math.cos(yaw0), math.sin(yaw0)
    R, t = np.array([[c, -s], [s, c]]), np.zeros(2)
    err = 9.0
    for limit in [0.4] * 10 + [0.15] * 15 + [0.07] * 15:
        moved = after @ R.T + t
        d = ((moved[:, None, :] - before[None, :, :]) ** 2).sum(axis=2)
        j = d.argmin(axis=1)
        dist = np.sqrt(d[np.arange(len(moved)), j])
        m = dist < limit
        if m.sum() < 20:
            break
        p, q = moved[m], before[j[m]]
        pc, qc = p.mean(axis=0), q.mean(axis=0)
        u, _, vt = np.linalg.svd((p - pc).T @ (q - qc))
        dR = vt.T @ u.T
        R, t = dR @ R, dR @ (t - pc) + qc
        err = float(dist[m].mean())
    return float(t[0]), float(t[1]), math.atan2(R[1, 0], R[0, 0]), err


def main():
    args = sys.argv[1:]
    photo = None
    if "--photo" in args:
        i = args.index("--photo")
        photo = (int(args[i + 1]), int(args[i + 2]))
        args = args[:i]
    speed, steer, seconds = (float(a) for a in args) if args else (0, 0, 0)
    speed = max(-MAX_SPEED, min(MAX_SPEED, speed))
    seconds = min(MAX_SECONDS, max(0.0, seconds))

    signal.signal(signal.SIGTERM, lambda *_: sys.exit(1))
    px = Picarx()
    px.stop()
    imu = None
    try:
        import adafruit_bno055, board, busio
        imu = adafruit_bno055.BNO055_I2C(busio.I2C(board.SCL, board.SDA))
    except Exception as e:
        print("IMU unavailable:", e)

    rclpy.init()
    node = rclpy.create_node("probe")
    latest = {"n": 0, "msg": None}

    def on_scan(m):
        latest["n"] += 1
        latest["msg"] = m

    node.create_subscription(LaserScan, "/scan", on_scan, qos_profile_sensor_data)

    def fresh_scan(n=2):
        target, end = latest["n"] + n, time.time() + 4
        while latest["n"] < target and time.time() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
        if latest["n"] < target:
            sys.exit("no /scan")
        return points(latest["msg"])

    def heading():
        try:
            return imu.euler[0]  # degrees, clockwise positive
        except Exception:
            return None

    def sonar():
        v = px.get_distance()
        return v if v > 0 else None

    try:
        before = fresh_scan()
        h0 = heading()
        stop_reason = "none"
        if speed and seconds:
            direction = 1 if speed > 0 else -1
            limit = STOP_FRONT if speed > 0 else STOP_BACK
            px.set_dir_servo_angle(steer)
            time.sleep(0.3)
            clear = corridor(before, direction)
            if clear < limit:
                stop_reason = f"refused: obstacle {clear:.2f} m in travel direction"
            else:
                drive = px.forward if speed > 0 else px.backward
                drive(abs(speed))
                start = time.time()
                stop_reason = "completed"
                last_n, last_scan_t = latest["n"], time.time()
                while time.time() - start < seconds:
                    rclpy.spin_once(node, timeout_sec=0.05)
                    if latest["n"] != last_n:
                        last_n, last_scan_t = latest["n"], time.time()
                    if time.time() - last_scan_t > 0.4:
                        stop_reason = "lidar silent"
                        break
                    clear = corridor(points(latest["msg"]), direction)
                    if clear < limit:
                        stop_reason = f"lidar stop {clear:.2f} m"
                        break
                    if speed > 0:
                        us = sonar()
                        if us is not None and us < STOP_SONAR_CM:
                            stop_reason = f"sonar stop {us} cm"
                            break
                    gray = px.get_grayscale_data()
                    if gray != ADC_GARBAGE and min(gray) < CLIFF_RAW:
                        stop_reason = "cliff stop"
                        break
            px.stop()
            time.sleep(0.7)
        px.stop()
        px.set_dir_servo_angle(0)

        after = fresh_scan(3)
        h1 = heading()
        imu_turn = None
        if h0 is not None and h1 is not None:
            imu_turn = -((h1 - h0 + 180) % 360 - 180)  # counter-clockwise positive
        print("result:", stop_reason)
        if speed and seconds:
            dx, dy, dyaw, err = icp(before, after, math.radians(imu_turn or 0))
            print(f"lidar motion: forward {dx*100:.1f} cm, left {dy*100:.1f} cm, "
                  f"turn {math.degrees(dyaw):.1f} deg, fit err {err*100:.1f} cm")
        print("imu turn:", None if imu_turn is None else round(imu_turn, 1), "heading:", h1)
        print("sectors m:", sectors(after))
        print("sonar cm:", sonar(), "gray:", px.get_grayscale_data())
        if photo:
            px.set_cam_pan_angle(photo[0])
            px.set_cam_tilt_angle(photo[1])
            time.sleep(0.5)
            subprocess.run(["rpicam-still", "-n", "-t", "1200", "--width", "820", "--height", "616",
                            "-o", str(HOME / "robot_runtime/manual/look.jpg")],
                           capture_output=True, timeout=20)
    finally:
        px.stop()
        px.set_dir_servo_angle(0)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
