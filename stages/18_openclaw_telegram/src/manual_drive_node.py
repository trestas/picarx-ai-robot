#!/usr/bin/env python3

import math
import time
import threading

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32


class ManualDriveNode(Node):
    def __init__(self):
        super().__init__("openclaw_manual_drive_node")

        self.speed_pub = self.create_publisher(Float32, "/cmd_drive_speed", 10)
        self.steer_pub = self.create_publisher(Float32, "/cmd_drive_steering", 10)

        self.max_speed = 0.20
        self.max_distance = 2.00
        self.max_steering_deg = 25.0

        self.current_thread = None
        self.stop_requested = False

        self.get_logger().info("OpenClaw manual drive node started")

    def clamp(self, value, low, high):
        return max(low, min(high, value))

    def publish_speed(self, speed):
        msg = Float32()
        msg.data = float(speed)
        self.speed_pub.publish(msg)

    def publish_steering(self, angle_deg):
        angle_deg = self.clamp(angle_deg, -self.max_steering_deg, self.max_steering_deg)
        msg = Float32()
        msg.data = float(angle_deg)
        self.steer_pub.publish(msg)

    def stop(self):
        self.stop_requested = True
        self.publish_speed(0.0)
        self.publish_steering(0.0)
        self.get_logger().info("Manual stop")

    def steer(self, angle_deg):
        angle_deg = self.clamp(angle_deg, -self.max_steering_deg, self.max_steering_deg)
        self.publish_steering(angle_deg)
        self.get_logger().info(f"Steering angle set to {angle_deg:.1f} deg")

    def drive_distance(self, distance_m, speed_mps, steering_deg=0.0):
        if self.current_thread and self.current_thread.is_alive():
            self.stop()
            time.sleep(0.2)

        distance_m = self.clamp(abs(distance_m), 0.0, self.max_distance)
        speed_mps = self.clamp(abs(speed_mps), 0.05, self.max_speed)
        steering_deg = self.clamp(steering_deg, -self.max_steering_deg, self.max_steering_deg)

        direction = 1.0
        if distance_m < 0:
            direction = -1.0

        self.stop_requested = False

        def worker():
            duration = distance_m / speed_mps if speed_mps > 0 else 0.0

            self.get_logger().info(
                f"Driving distance={distance_m:.2f} m speed={speed_mps:.2f} m/s steering={steering_deg:.1f} deg"
            )

            self.publish_steering(steering_deg)
            time.sleep(0.2)

            start = time.time()
            while time.time() - start < duration:
                if self.stop_requested:
                    break
                self.publish_speed(direction * speed_mps)
                self.publish_steering(steering_deg)
                time.sleep(0.05)

            self.publish_speed(0.0)
            time.sleep(0.1)
            self.publish_steering(0.0)

            self.get_logger().info("Drive command finished")

        self.current_thread = threading.Thread(target=worker, daemon=True)
        self.current_thread.start()


def main():
    rclpy.init()
    node = ManualDriveNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.stop()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
