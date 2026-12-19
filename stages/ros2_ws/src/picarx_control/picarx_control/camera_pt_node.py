#!/usr/bin/env python3
import sys
from pathlib import Path

HOME = Path("/home/arvydas")
VENV_SITE = HOME / "03_picarx_base_hw" / ".venv" / "lib" / "python3.12" / "site-packages"
VENDOR_PICARX = HOME / "vendor" / "picar-x"
VENDOR_ROBOT_HAT = HOME / "vendor" / "robot-hat"

for p in [str(VENV_SITE), str(VENDOR_PICARX), str(VENDOR_ROBOT_HAT)]:
    if p not in sys.path:
        sys.path.insert(0, p)

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32
from picarx import Picarx


class CameraPanTiltNode(Node):
    def __init__(self):
        super().__init__("camera_pt_node")
        self.px = Picarx()
        self.pan = 0.0
        self.tilt = 0.0

        self.create_subscription(Float32, "/cmd_camera_pan", self.pan_cb, 10)
        self.create_subscription(Float32, "/cmd_camera_tilt", self.tilt_cb, 10)

        self.get_logger().info("camera_pt_node started")

    def clamp(self, val, low, high):
        return max(low, min(high, val))

    def pan_cb(self, msg: Float32):
        self.pan = self.clamp(float(msg.data), -35.0, 35.0)
        self.px.set_cam_pan_angle(self.pan)
        self.get_logger().info(f"pan={self.pan}")

    def tilt_cb(self, msg: Float32):
        self.tilt = self.clamp(float(msg.data), -35.0, 35.0)
        self.px.set_cam_tilt_angle(self.tilt)
        self.get_logger().info(f"tilt={self.tilt}")

    def destroy_node(self):
        try:
            self.px.set_cam_pan_angle(0)
            self.px.set_cam_tilt_angle(0)
        except Exception:
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = CameraPanTiltNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
