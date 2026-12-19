#!/usr/bin/env python3
import sys
from pathlib import Path

HOME = Path("/home/arvydas")
sys.path.insert(0, str(HOME / "03_picarx_base_hw/.venv/lib/python3.12/site-packages"))
sys.path.insert(0, str(HOME / "vendor/picar-x"))
sys.path.insert(0, str(HOME / "vendor/robot-hat"))

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32
from picarx import Picarx


class UltrasonicNode(Node):
    def __init__(self):
        super().__init__('ultrasonic_node')
        self.px = Picarx()

        self.pub = self.create_publisher(Float32, '/ultrasonic', 10)
        self.timer = self.create_timer(0.1, self.loop)

    def loop(self):
        d = self.px.get_distance()
        msg = Float32()
        msg.data = float(d)

        self.pub.publish(msg)
        self.get_logger().info(f"distance={d}")


def main(args=None):
    rclpy.init(args=args)
    node = UltrasonicNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()