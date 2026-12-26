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
from collections import deque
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

from picarx_control import calibration
from picarx_control.motion import (CAREFUL_PWM, HOLE, drive_command, inner_wheel_cut, is_cliff,
                                   lifted, next_duty, scan_points, slowed, usual_echo, veto)


STEER_TIME = 0.15  # s for the front wheels to reach a new angle; the rear ones wait


class BaseNode(Node):
    def __init__(self):
        super().__init__("base_node")
        self.dry_run = self.declare_parameter("dry_run", False).value
        self.timeout = self.declare_parameter("timeout", 0.5).value
        self.cal = calibration.load()
        self.trim = self.declare_parameter("trim_deg", self.cal["steer"]).value
        self.cal_note = ""
        self.wheel, self.wheel_until = 0, 0.0  # wheel being tried: -1 left, 1 right
        self.gyro_samples = None  # list while measuring the gyro at rest

        self.stop_front = self.declare_parameter("stop_front", 0.28).value
        self.px = Picarx()
        self.px.stop()
        self.px.set_dir_servo_angle(self.trim)
        self.servo, self.steer_until = self.trim, 0.0
        self.duty = [0.0, 0.0]  # signed, left and right wheel, while driving
        self.aim = (0.0, -5.0)  # stepedge.py assumes this camera pose
        self.point_camera()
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
        self.retreated = 0.0  # s reversed without seeing the floor
        self.climbing = False  # explorer_node needs full power to get over a threshold
        self.last_status = None
        self.sonar_hits = 0
        self.echoes = deque(maxlen=5)
        self.sonar = self.gray = None  # last readings, for /base/sensors

        self.create_subscription(Twist, "/cmd_vel", self.on_cmd, 10)
        self.create_subscription(LaserScan, "/scan", self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Vector3, "/camera/aim", self.on_aim, 1)
        self.create_subscription(String, "/base/calibrate", self.on_calibrate, 10)
        self.sensors_pub = self.create_publisher(String, "/base/sensors", 10)
        self.imu_pub = self.create_publisher(Imu, "/imu", 10)
        self.status_pub = self.create_publisher(String, "/base/status", 10)
        self.create_timer(0.05, self.control)
        self.create_timer(0.05, self.publish_imu)
        self.create_timer(1.0, self.publish_sensors)
        self.get_logger().info(f"base_node started (dry_run={self.dry_run})")

    def on_cmd(self, msg):
        self.wheel_until = 0.0
        self.cmd = drive_command(msg.linear.x, msg.angular.z, trim_deg=self.trim,
                                 max_steer=self.cal["max_steer"])
        self.climbing = msg.linear.z > 0.5
        self.cmd_time = time.monotonic()

    def on_aim(self, msg):
        """Camera pan (x) and tilt (y), degrees. Works in dry_run too: nothing drives."""
        self.aim = (max(-35.0, min(35.0, msg.x)), max(-35.0, min(35.0, msg.y)))
        self.point_camera()

    def point_camera(self):
        self.px.set_cam_pan_angle(self.aim[0] + self.cal["pan"])
        self.px.set_cam_tilt_angle(self.aim[1] + self.cal["tilt"])

    def distance(self):
        """Sonar, cm, corrected; negative without an echo."""
        cm = self.px.get_distance()
        return cm + self.cal["sonar"] if cm is not None and cm > 0 else cm

    def on_calibrate(self, msg):
        """{"what": name, "value": number}; only while standing, nothing here drives."""
        try:
            request = json.loads(msg.data)
            what, value = request["what"], request.get("value")
            if what == "max_steer":  # harmless right after driving: used from the next command
                self.set_calibration(what, calibration.checked(what, float(value)))
                self.publish_sensors()  # the app shows the new value at once
                return
            if time.monotonic() - self.cmd_time < 1.0:
                raise calibration.CalibrationError("Kalibruoti galima tik robotui stovint")
            if what in ("pan", "tilt", "steer", "balance", "swap"):
                self.set_calibration(what, calibration.checked(what, float(value)))
            elif what == "floor":
                self.set_calibration(what, calibration.floor_limit(
                    [self.px.get_grayscale_data() for _ in range(9)]))
            elif what == "sonar":
                self.set_calibration(what, calibration.sonar_offset(
                    [self.px.get_distance() for _ in range(7)], float(value)))
            elif what == "wheel":
                if not lifted(self.px.get_grayscale_data(), self.cal["floor"]):
                    raise calibration.CalibrationError("Pirma pakelkite robotą nuo grindų")
                self.px.stop()  # the other wheel may still be turning
                self.wheel, self.wheel_until = (-1 if value < 0 else 1), time.monotonic() + 1.5
                self.cal_note = f"Sukasi {'kairysis' if value < 0 else 'dešinysis'} ratas"
            elif what == "gyro":
                if self.imu is None:
                    raise calibration.CalibrationError("IMU neatsako")
                self.gyro_samples, self.gyro_since = [], time.monotonic()
                self.cal_note = "Matuojama, nejudinkite roboto…"
            elif what == "reset":
                for name, default in calibration.DEFAULTS.items():
                    self.set_calibration(name, default)
                self.cal_note = "Grąžintos pradinės reikšmės"
        except calibration.CalibrationError as e:
            self.cal_note = str(e)
        except Exception as e:
            self.cal_note = f"Nepavyko: {e}"

    def set_calibration(self, name, value):
        calibration.save({**self.cal, name: value})
        self.cal[name] = value
        self.cal_note = "Įsiminta"
        if name == "steer":
            self.trim = value
            if not self.dry_run:
                self.px.set_dir_servo_angle(value)
        elif name in ("pan", "tilt"):
            self.point_camera()

    def run_motors(self, left, right, cut=(0.0, 0.0)):
        """Signed speeds of the rear wheels and the duty taken from each.

        The motors are mounted mirrored.
        """
        balance = self.cal["balance"]
        less = [cut[0] + max(0.0, balance), cut[1] + max(0.0, -balance)]
        speeds = [left, right]
        if self.cal["swap"]:
            less.reverse()
            speeds.reverse()
        self.px.cali_speed_value = less
        for motor, speed in ((1, speeds[0]), (2, -speeds[1])):
            if speed:
                self.px.set_motor_speed(motor, speed)

    def drive_wheels(self, speed, cut):
        """Bring both wheels towards their own power, as fast as the front wheels steer."""
        full = 50 + int(abs(speed) / 2)  # what the vendor library makes of speed
        for i in (0, 1):
            target = math.copysign(full - cut[i], speed)
            self.duty[i] = target if self.climbing else next_duty(self.duty[i], target)
        self.run_motors(speed, speed, [full - abs(d) for d in self.duty])

    def try_wheel(self, now):
        """Turn one wheel in the air. False when there is nothing to try."""
        if now > self.wheel_until or self.dry_run:
            return False
        if not lifted(self.px.get_grayscale_data(), self.cal["floor"]):
            self.wheel_until = 0.0
            self.cal_note = "Sustabdyta: robotas ant grindų"
            return False
        self.run_motors(*((25, 0) if self.wheel < 0 else (0, 25)))
        return True

    def measure_gyro(self, rate):
        if time.monotonic() - self.cmd_time < 1.0:
            self.gyro_samples, self.cal_note = None, "Matavimas nutrauktas: robotas pajudėjo"
            return
        self.gyro_samples.append(rate)
        if len(self.gyro_samples) < 60:
            return
        samples, self.gyro_samples = self.gyro_samples, None
        try:
            self.set_calibration("gyro", calibration.gyro_bias(samples))
        except (calibration.CalibrationError, OSError) as e:
            self.cal_note = str(e)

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
                sonar = self.distance() if speed > 0 else None
                self.sonar = sonar
                self.echoes.append(sonar)
                # one short echo while driving is usually motor noise: need two in a row
                if sonar is not None and 0 < sonar < 15:
                    self.sonar_hits += 1
                    if self.sonar_hits < 2:
                        sonar = None
                else:
                    self.sonar_hits = 0
                gray = self.gray = self.px.get_grayscale_data()
                reason = veto(speed, self.points, now - self.scan_time, sonar, gray,
                              stop_front=self.stop_front, floor=self.cal["floor"],
                              retreated=self.retreated)
                if not is_cliff(gray, self.cal["floor"] * HOLE):
                    self.retreated = 0.0
                elif not reason:  # backing away from an edge
                    self.retreated += 0.05
                    speed = max(speed, -CAREFUL_PWM)
                if not reason and not self.climbing:
                    speed = slowed(speed, self.points, now - self.scan_time,
                                   usual_echo(self.echoes))
            except Exception as e:
                reason = f"sensor error: {e}"
            status = f"blocked: {reason}" if reason else f"drive speed={speed} servo={servo:.0f}"
            if reason:
                speed = 0

        if not self.dry_run:
            trying = False
            if speed == 0:
                try:
                    trying = self.try_wheel(now)
                except Exception as e:
                    self.wheel_until = 0.0
                    self.cal_note = f"Nepavyko: {e}"
            if speed == 0:
                self.duty = [0.0, 0.0]
            if speed == 0 and not trying:
                self.px.stop()
            elif speed:
                rolling = self.duty[0] * speed > 0
                if abs(servo - self.servo) > 8 and not rolling:
                    self.steer_until = now + STEER_TIME
                self.servo = servo
                self.px.set_dir_servo_angle(servo)
                if now < self.steer_until:
                    self.px.stop()
                    self.duty = [0.0, 0.0]
                else:
                    self.drive_wheels(speed, inner_wheel_cut(speed, servo, self.trim))

        self.status_pub.publish(String(data=status))
        if status != self.last_status:
            self.get_logger().info(status)
            self.last_status = status

    def publish_sensors(self):
        """Readings for people to look at. While driving, those control() just took."""
        try:
            if time.monotonic() - self.cmd_time > self.timeout:
                self.sonar = self.distance()
                self.gray = self.px.get_grayscale_data()
        except Exception as e:
            self.get_logger().warn(f"sensor read failed: {e}", throttle_duration_sec=30.0)
        if self.gyro_samples is not None and time.monotonic() - self.gyro_since > 8:
            self.gyro_samples, self.cal_note = None, "IMU neatsako"
        battery = None
        try:
            if self.battery is not None:
                battery = round(self.battery.read_voltage() * 3, 2)  # 1:3 divider
        except Exception as e:
            self.get_logger().warn(f"battery read failed: {e}", throttle_duration_sec=60.0)
        sonar = self.sonar if self.sonar is not None and self.sonar > 0 else None  # -1, -2: no echo
        self.sensors_pub.publish(String(data=json.dumps({
            "battery": battery, "sonar": sonar,
            "cal": {**self.cal, "gyro": math.degrees(self.cal["gyro"]), "note": self.cal_note},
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
        if self.gyro_samples is not None:
            self.measure_gyro(float(g[2]))
        standing = time.monotonic() - self.cmd_time > 1.0
        g = (g[0], g[1], calibration.turn_rate(float(g[2]), self.cal["gyro"], standing))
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
