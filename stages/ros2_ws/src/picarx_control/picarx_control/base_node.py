#!/usr/bin/env python3
"""The only owner of the Picarx hardware.

/cmd_vel drives the robot for at most `timeout` seconds per message. The node can
veto a motion (lidar, sonar, floor sensors) but never maneuvers on its own.
Run with `-p dry_run:=true` to read sensors and log decisions without motion.
"""
import json
import math
import sys
import time
from pathlib import Path

HOME = Path("/home/arvydas")
for p in (HOME / "03_picarx_base_hw/.venv/lib/python3.12/site-packages",
          HOME / "vendor/picar-x", HOME / "vendor/robot-hat"):
    sys.path.append(str(p))

import rclpy
from geometry_msgs.msg import Twist, Vector3
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import String
from picarx import Picarx

from picarx_control.motion import drive_command, scan_points, veto


class BaseNode(Node):
    def __init__(self):
        super().__init__("base_node")
        self.dry_run = self.declare_parameter("dry_run", False).value
        self.timeout = self.declare_parameter("timeout", 0.5).value
        self.trim = self.declare_parameter("trim_deg", 4.5).value

        self.stop_front = self.declare_parameter("stop_front", 0.28).value
        self.px = Picarx()
        self.px.stop()
        self.px.set_dir_servo_angle(self.trim)
        self.px.set_cam_pan_angle(0)    # stepedge.py assumes this camera pose
        self.px.set_cam_tilt_angle(-5)
        # Before the IMU: opening an ADC scans the I2C bus, which knocks a running
        # BNO055 out of its mode (so does i2cdetect in a terminal).
        self.battery = None
        try:
            from robot_hat import ADC
            self.battery = ADC("A4")
        except Exception as e:
            self.get_logger().error(f"battery reading unavailable: {e}")
        self.imu = None
        try:
            import adafruit_bno055
            import board
            import busio
            self.imu = adafruit_bno055.BNO055_I2C(busio.I2C(board.SCL, board.SDA))
        except Exception as e:
            self.get_logger().error(f"IMU unavailable: {e}")

        self.points, self.scan_time = None, 0.0
        self.cmd, self.cmd_time = (0, 0.0), 0.0
        self.last_status = None
        self.sonar_hits = 0
        self.sonar = self.gray = None  # last readings, for /base/sensors

        self.create_subscription(Twist, "/cmd_vel", self.on_cmd, 10)
        self.create_subscription(LaserScan, "/scan", self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Vector3, "/camera/aim", self.on_aim, 1)
        self.sensors_pub = self.create_publisher(String, "/base/sensors", 10)
        self.imu_pub = self.create_publisher(Imu, "/imu", 10)
        self.status_pub = self.create_publisher(String, "/base/status", 10)
        self.create_timer(0.05, self.control)
        self.create_timer(0.05, self.publish_imu)
        self.create_timer(1.0, self.publish_sensors)
        self.get_logger().info(f"base_node started (dry_run={self.dry_run})")

    def on_cmd(self, msg):
        self.cmd = drive_command(msg.linear.x, msg.angular.z, trim_deg=self.trim)
        self.cmd_time = time.monotonic()

    def on_aim(self, msg):
        """Camera pan (x) and tilt (y), degrees. Works in dry_run too: nothing drives."""
        self.px.set_cam_pan_angle(max(-35.0, min(35.0, msg.x)))
        self.px.set_cam_tilt_angle(max(-35.0, min(35.0, msg.y)))

    def on_scan(self, msg):
        self.points = scan_points(msg.ranges, msg.angle_min, msg.angle_increment)
        self.scan_time = time.monotonic()

    def control(self):
        now = time.monotonic()
        speed, servo = self.cmd
        if now - self.cmd_time > self.timeout:
            speed, status = 0, "idle"
        elif speed == 0:
            status = "stop"
        else:
            try:
                sonar = self.px.get_distance() if speed > 0 else None
                self.sonar = sonar
                # one short echo while driving is usually motor noise: need two in a row
                if sonar is not None and 0 < sonar < 15:
                    self.sonar_hits += 1
                    if self.sonar_hits < 2:
                        sonar = None
                else:
                    self.sonar_hits = 0
                gray = self.gray = self.px.get_grayscale_data()
                reason = veto(speed, self.points, now - self.scan_time, sonar, gray,
                              stop_front=self.stop_front)
            except Exception as e:
                reason = f"sensor error: {e}"
            status = f"blocked: {reason}" if reason else f"drive speed={speed} servo={servo:.0f}"
            if reason:
                speed = 0

        if not self.dry_run:
            if speed == 0:
                self.px.stop()
            else:
                self.px.set_dir_servo_angle(servo)
                (self.px.forward if speed > 0 else self.px.backward)(abs(speed))

        self.status_pub.publish(String(data=status))
        if status != self.last_status:
            self.get_logger().info(status)
            self.last_status = status

    def publish_sensors(self):
        """Readings for people to look at. While driving, those control() just took."""
        try:
            if time.monotonic() - self.cmd_time > self.timeout:
                self.sonar = self.px.get_distance()
                self.gray = self.px.get_grayscale_data()
        except Exception as e:
            self.get_logger().warn(f"sensor read failed: {e}", throttle_duration_sec=30.0)
        battery = None
        try:
            if self.battery is not None:
                battery = round(self.battery.read_voltage() * 3, 2)  # 1:3 divider
        except Exception as e:
            self.get_logger().warn(f"battery read failed: {e}", throttle_duration_sec=60.0)
        sonar = self.sonar if self.sonar is not None and self.sonar > 0 else None  # -1, -2: no echo
        self.sensors_pub.publish(String(data=json.dumps({
            "battery": battery, "sonar": sonar,
            "gray": None if self.gray is None else [int(v) for v in self.gray]})))

    def publish_imu(self):
        if self.imu is None:
            return
        try:
            q, g, a = self.imu.quaternion, self.imu.gyro, self.imu.acceleration
        except OSError:
            return
        if None in (*q, *g, *a) or abs(math.hypot(*q) - 1.0) > 0.05:
            return
        msg = Imu()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "imu_link"
        o = msg.orientation
        o.w, o.x, o.y, o.z = (float(v) for v in q)
        w = msg.angular_velocity
        w.x, w.y, w.z = (float(v) for v in g)  # library already returns rad/s
        acc = msg.linear_acceleration
        acc.x, acc.y, acc.z = (float(v) for v in a)
        # all-zero covariance would make the EKF treat these as exact
        for i in (0, 4, 8):
            msg.orientation_covariance[i] = 0.01
            msg.angular_velocity_covariance[i] = 0.001
            msg.linear_acceleration_covariance[i] = 0.1
        self.imu_pub.publish(msg)

    def stop_hardware(self):
        self.px.stop()
        self.px.set_dir_servo_angle(0)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = BaseNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.stop_hardware()  # also reached on SIGINT and SIGTERM
            node.destroy_node()
        rclpy.try_shutdown()
