#!/usr/bin/env python3
import sys
from pathlib import Path

HOME = Path("/home/arvydas")
sys.path.insert(0, str(HOME / "03_picarx_base_hw/.venv/lib/python3.12/site-packages"))
sys.path.insert(0, str(HOME / "vendor/picar-x"))
sys.path.insert(0, str(HOME / "vendor/robot-hat"))

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from picarx import Picarx


class DriveNode(Node):
    def __init__(self):
        super().__init__('drive_node')
        self.px = Picarx()

        self.sub = self.create_subscription(
            String,
            '/cmd_drive',
            self.callback,
            10
        )

    def callback(self, msg):
        cmd = msg.data

        if cmd == "forward":
            self.px.forward(20)
        elif cmd == "left":
            self.px.set_dir_servo_angle(-15)
        elif cmd == "right":
            self.px.set_dir_servo_angle(15)
        elif cmd == "stop":
            self.px.stop()


def main(args=None):
    rclpy.init(args=args)
    node = DriveNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()