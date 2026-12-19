#!/usr/bin/env python3
import math
import sys
from pathlib import Path

HOME = Path("/home/arvydas")
VENV_SITE = HOME / "03_picarx_base_hw" / ".venv" / "lib" / "python3.12" / "site-packages"
VENDOR_PICARX = HOME / "vendor" / "picar-x"
VENDOR_ROBOT_HAT = HOME / "vendor" / "robot-hat"

for p in [str(VENV_SITE), str(VENDOR_PICARX), str(VENDOR_ROBOT_HAT)]:
    if p not in sys.path:
        sys.path.insert(0, p)

import board
import busio
import adafruit_bno055
import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import Imu
from std_msgs.msg import Float32, Int32MultiArray, String
from picarx import Picarx


class HardwareBridgeNode(Node):
    def __init__(self):
        super().__init__("hardware_bridge_node")

        self.px = Picarx()

        try:
            i2c = busio.I2C(board.SCL, board.SDA)
            self.imu_sensor = adafruit_bno055.BNO055_I2C(i2c)
            self.imu_ready = True
        except Exception as e:
            self.imu_sensor = None
            self.imu_ready = False
            self.get_logger().warn(f"IMU init failed: {e}")

        self.ultrasonic_pub = self.create_publisher(Float32, "/ultrasonic", 10)
        self.grayscale_pub = self.create_publisher(Int32MultiArray, "/grayscale", 10)
        self.imu_pub = self.create_publisher(Imu, "/imu", 10)

        self.drive_sub = self.create_subscription(String, "/cmd_drive", self.cmd_drive_callback, 10)
        self.cmd_vel_sub = self.create_subscription(Twist, "/cmd_vel_nav", self.cmd_vel_cb, 10)

        self.sensor_timer = self.create_timer(0.1, self.publish_sensors)

        self.max_speed_cmd = 25
        self.min_speed_cmd = 12
        self.max_steering_deg = 25.0
        self.wheelbase_m = 0.14
        self.last_imu_warn_ns = 0

        self.get_logger().info("HardwareBridgeNode started.")

    def publish_sensors(self):
        try:
            distance = self.px.get_distance()
            u_msg = Float32()
            u_msg.data = float(distance)
            self.ultrasonic_pub.publish(u_msg)
        except Exception as e:
            self.get_logger().error(f"Ultrasonic publish error: {e}")
            try:
                self.px.stop()
            except Exception:
                pass

        try:
            grayscale = self.px.get_grayscale_data()
            g_msg = Int32MultiArray()
            g_msg.data = [int(x) for x in grayscale]
            self.grayscale_pub.publish(g_msg)
        except Exception as e:
            self.get_logger().error(f"Grayscale publish error: {e}")
            try:
                self.px.stop()
            except Exception:
                pass

        self.publish_imu()

    def publish_imu(self):
        if not self.imu_ready or self.imu_sensor is None:
            return

        msg = Imu()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "imu_link"

        try:
            quat = self.imu_sensor.quaternion
            gyro = self.imu_sensor.gyro
            accel = self.imu_sensor.linear_acceleration
        except OSError as e:
            now_ns = self.get_clock().now().nanoseconds
            if now_ns - self.last_imu_warn_ns > 2_000_000_000:
                self.get_logger().warn(f"BNO055 I2C read failed: {e}")
                self.last_imu_warn_ns = now_ns
            return
        except Exception as e:
            self.get_logger().warn(f"IMU read failed: {e}")
            return

        if quat and all(v is not None for v in quat):
            msg.orientation.w = float(quat[0])
            msg.orientation.x = float(quat[1])
            msg.orientation.y = float(quat[2])
            msg.orientation.z = float(quat[3])

        if gyro and all(v is not None for v in gyro):
            msg.angular_velocity.x = float(gyro[0])
            msg.angular_velocity.y = float(gyro[1])
            msg.angular_velocity.z = float(gyro[2])

        if accel and all(v is not None for v in accel):
            msg.linear_acceleration.x = float(accel[0])
            msg.linear_acceleration.y = float(accel[1])
            msg.linear_acceleration.z = float(accel[2])

        self.imu_pub.publish(msg)

    def cmd_drive_callback(self, msg: String):
        cmd = msg.data.strip().lower()

        try:
            if cmd == "forward":
                self.px.set_dir_servo_angle(0)
                self.px.forward(20)
            elif cmd == "backward":
                self.px.set_dir_servo_angle(0)
                self.px.backward(20)
            elif cmd == "left":
                self.px.set_dir_servo_angle(-15)
            elif cmd == "right":
                self.px.set_dir_servo_angle(15)
            elif cmd == "center":
                self.px.set_dir_servo_angle(0)
            elif cmd == "stop":
                self.px.stop()
            else:
                self.get_logger().warn(f"Unknown cmd_drive command: {cmd}")
        except Exception as e:
            self.get_logger().error(f"Drive command error: {e}")
            try:
                self.px.stop()
            except Exception:
                pass

    def cmd_vel_cb(self, msg: Twist):
        linear = float(msg.linear.x)
        angular = float(msg.angular.z)

        try:
            if abs(linear) < 1e-3 and abs(angular) < 1e-3:
                self.px.stop()
                self.px.set_dir_servo_angle(0)
                return

            if abs(linear) > 1e-3:
                curvature = angular / max(abs(linear), 1e-3)
                steering = math.degrees(math.atan(self.wheelbase_m * curvature))
            else:
                steering = self.max_steering_deg if angular > 0.0 else -self.max_steering_deg

            steering = max(-self.max_steering_deg, min(self.max_steering_deg, steering))
            speed_cmd = int(min(self.max_speed_cmd, max(self.min_speed_cmd, abs(linear) * 100.0)))

            self.px.set_dir_servo_angle(steering)

            if linear >= 0.0:
                self.px.forward(speed_cmd)
            else:
                self.px.backward(speed_cmd)
        except Exception as e:
            self.get_logger().error(f"cmd_vel drive error: {e}")
            try:
                self.px.stop()
            except Exception:
                pass

    def destroy_node(self):
        try:
            self.px.stop()
            self.px.set_dir_servo_angle(0)
        except Exception:
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = HardwareBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
