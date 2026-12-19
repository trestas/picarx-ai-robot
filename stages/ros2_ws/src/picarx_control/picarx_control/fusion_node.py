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
from picarx import Picarx

SAFE_DISTANCE = 25
LINE_THRESHOLD = 400
STEER_LEFT = -15
STEER_RIGHT = 15
FORWARD_SPEED = 20
TURN_SPEED = 18


class FusionNode(Node):
    def __init__(self):
        super().__init__("fusion_node")
        self.px = Picarx()
        self.timer = self.create_timer(0.1, self.loop)
        self.get_logger().info("FusionNode started.")

    def follow_line(self, data):
        left, mid, right = data

        if mid < LINE_THRESHOLD:
            self.px.set_dir_servo_angle(0)
            self.px.forward(FORWARD_SPEED)
        elif left < mid:
            self.px.set_dir_servo_angle(STEER_LEFT)
            self.px.forward(TURN_SPEED)
        elif right < mid:
            self.px.set_dir_servo_angle(STEER_RIGHT)
            self.px.forward(TURN_SPEED)
        else:
            self.px.stop()

    def loop(self):
        try:
            distance = self.px.get_distance()

            if distance > 0 and distance < SAFE_DISTANCE:
                self.get_logger().info(f"STOP obstacle: {distance} cm")
                self.px.stop()
                return

            data = self.px.get_grayscale_data()
            self.get_logger().info(f"line={data}, distance={distance}")
            self.follow_line(data)

        except Exception as e:
            self.get_logger().error(f"Loop error: {e}")
            self.px.stop()

    def destroy_node(self):
        try:
            self.px.stop()
        except Exception:
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = FusionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
