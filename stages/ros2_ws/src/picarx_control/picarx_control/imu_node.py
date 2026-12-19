#!/usr/bin/env python3
import sys
from pathlib import Path

HOME = Path("/home/arvydas")
VENV_SITE = HOME / "03_picarx_base_hw" / ".venv" / "lib" / "python3.12" / "site-packages"

if str(VENV_SITE) not in sys.path:
    sys.path.insert(0, str(VENV_SITE))

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu

import board
import busio
import adafruit_bno055


class ImuNode(Node):
    def __init__(self):
        super().__init__("imu_node")

        i2c = busio.I2C(board.SCL, board.SDA)
        self.sensor = adafruit_bno055.BNO055_I2C(i2c)

        self.pub = self.create_publisher(Imu, "/imu", 10)
        self.timer = self.create_timer(0.1, self.publish_imu)

        self.last_warn_ns = 0
        self.get_logger().info("imu_node started")

    def publish_imu(self):
        msg = Imu()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "imu_link"

        try:
            quat = self.sensor.quaternion
            gyro = self.sensor.gyro
            accel = self.sensor.linear_acceleration
        except OSError as e:
            now_ns = self.get_clock().now().nanoseconds
            if now_ns - self.last_warn_ns > 2_000_000_000:
                self.get_logger().warn(f"BNO055 I2C read failed: {e}")
                self.last_warn_ns = now_ns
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

        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = ImuNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
