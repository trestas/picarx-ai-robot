#!/usr/bin/env python3
import sys
from pathlib import Path

HOME = Path("/home/arvydas")
sys.path.insert(0, str(HOME / "03_picarx_base_hw/.venv/lib/python3.12/site-packages"))
sys.path.insert(0, str(HOME / "vendor/picar-x"))
sys.path.insert(0, str(HOME / "vendor/robot-hat"))

import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32MultiArray
from picarx import Picarx


class GrayscaleNode(Node):
    def __init__(self):
        super().__init__('grayscale_node')
        self.px = Picarx()

        self.pub = self.create_publisher(Int32MultiArray, '/grayscale', 10)
        self.timer = self.create_timer(0.2, self.loop)

    def loop(self):
        data = self.px.get_grayscale_data()

        msg = Int32MultiArray()
        msg.data = data

        self.pub.publish(msg)
        self.get_logger().info(f"grayscale={data}")


def main(args=None):
    rclpy.init(args=args)
    node = GrayscaleNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
