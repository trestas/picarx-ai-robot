#!/usr/bin/env python3
import math
import sys
import time
from pathlib import Path

HOME = Path("/home/arvydas")

VENV_SITE = HOME / "03_picarx_base_hw" / ".venv" / "lib" / "python3.12" / "site-packages"
VENDOR_PICARX = HOME / "vendor" / "picar-x"
VENDOR_ROBOTHAT = HOME / "vendor" / "robot-hat"

for p in (VENV_SITE, VENDOR_PICARX, VENDOR_ROBOTHAT):
    p_str = str(p)
    if p.exists() and p_str not in sys.path:
        sys.path.insert(0, p_str)

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from picarx import Picarx


class CmdVelBridgeNode(Node):
    def __init__(self):
        super().__init__("cmd_vel_bridge_node")

        self.px = Picarx()

        self.sub = self.create_subscription(
            Twist, "/cmd_vel_nav", self.cmd_vel_cb, 10
        )

        # Lidar emergency stop / recovery
        self.scan_msg = None
        self.scan_sub = self.create_subscription(
            LaserScan, "/scan", self.scan_cb, 10
        )
        self.stop_dist_m    = 0.30   # stop if obstacle closer than 30 cm in front
        self.recovery_dist_m = 0.15  # back up if obstacle closer than 15 cm in front
        self.front_sector_deg = 30.0  # ±30° around ±180° = robot front in laser frame
        self.back_sector_deg  = 30.0  # ±30° around 0°  = robot back  in laser frame

        # Recovery state machine
        self.in_recovery = False
        self.recovery_end_time = 0.0
        self.recovery_duration = 5.0  # max seconds to drive backward (stops early if 50cm clear)

        self.max_speed_cmd    = 25
        self.min_speed_cmd    = 12
        self.max_steering_deg = 25.0
        self.wheelbase_m      = 0.14

        self.last_cmd_time = self.get_clock().now()
        self.timeout_sec   = 0.8
        self.timer = self.create_timer(0.1, self.safety_check)

        self.get_logger().info("cmd_vel_bridge_node started")

    def scan_cb(self, msg: LaserScan):
        self.scan_msg = msg

    def _min_dist_in_sector(self, center_deg: float, half_deg: float) -> float:
        """Return minimum scan distance within ±half_deg of center_deg (both signed conventions)."""
        if self.scan_msg is None:
            return float('inf')
        msg = self.scan_msg
        n = len(msg.ranges)
        if n == 0:
            return float('inf')
        thr = math.radians(half_deg)
        crad = math.radians(center_deg)
        min_r = float('inf')
        for i, r in enumerate(msg.ranges):
            if math.isnan(r) or math.isinf(r) or r <= 0.05:
                continue
            angle = msg.angle_min + i * msg.angle_increment
            # Normalize difference to [-π, π]
            diff = (angle - crad + math.pi) % (2 * math.pi) - math.pi
            if abs(diff) <= thr:
                if r < min_r:
                    min_r = r
        return min_r

    def front_min(self) -> float:
        # Front = ±180° in laser frame → check near +180°
        return min(
            self._min_dist_in_sector(180.0,  self.front_sector_deg),
            self._min_dist_in_sector(-180.0, self.front_sector_deg),
        )

    def back_min(self) -> float:
        # Back = 0° in laser frame
        return self._min_dist_in_sector(0.0, self.back_sector_deg)

    def cmd_vel_cb(self, msg: Twist):
        now = time.time()
        linear = float(msg.linear.x)
        angular = float(msg.angular.z)

        # ── Recovery mode: drive straight back regardless of Nav2 commands ──
        if self.in_recovery:
            if now < self.recovery_end_time:
                # Check we won't hit something behind us
                if self.back_min() < 0.25:
                    self.px.stop()
                    self.get_logger().warn(f"STOP ATGAL: kliūtis gale {self.back_min()*100:.0f} cm < 25 cm")
                else:
                    self.px.set_dir_servo_angle(0)
                    self.px.backward(self.min_speed_cmd)
                self.last_cmd_time = self.get_clock().now()
                return
            else:
                self.in_recovery = False
                self.px.stop()
                self.px.set_dir_servo_angle(0)
                self.get_logger().info("Recovery baigtas, laukiu Nav2 perplanavimo")

        # ── Normal mode ──
        if abs(linear) < 1e-3 and abs(angular) < 1e-3:
            self.px.stop()
            self.px.set_dir_servo_angle(0)
            self.last_cmd_time = self.get_clock().now()
            return

        if abs(linear) > 1e-3:
            curvature = angular / max(abs(linear), 1e-3)
            steering = math.degrees(math.atan(self.wheelbase_m * curvature))
        else:
            steering = self.max_steering_deg if angular > 0.0 else -self.max_steering_deg

        steering = max(-self.max_steering_deg, min(self.max_steering_deg, steering))
        # Dead zone: ignore tiny steering corrections — prevents oscillation
        if abs(steering) < 5.0:
            steering = 0.0
        self.px.set_dir_servo_angle(-steering)

        if abs(linear) < 0.02:
            if abs(angular) > 0.05 and self.front_min() > self.stop_dist_m:
                # Arc-turn forward — PiCar-X cannot rotate in place (Ackermann)
                self.px.forward(self.min_speed_cmd)
            else:
                self.px.stop()
        elif linear > 0.0:
            f = self.front_min()
            if f < self.recovery_dist_m:
                # Too close — start recovery: back up
                self.in_recovery = True
                self.recovery_end_time = now + self.recovery_duration
                self.px.set_dir_servo_angle(0)
                self.px.backward(self.min_speed_cmd)
                self.get_logger().warn(
                    f"RECOVERY: kliūtis priekyje {f*100:.0f} cm < "
                    f"{self.recovery_dist_m*100:.0f} cm — atbulinė eiga {self.recovery_duration:.1f}s"
                )
            elif f < self.stop_dist_m:
                # Getting close — stop, track consecutive stops
                self.px.stop()
                self.stop_count = getattr(self, 'stop_count', 0) + 1
                if self.stop_count == 1 or self.stop_count % 30 == 0:
                    self.get_logger().warn(
                        f"STOP: kliūtis priekyje {f*100:.0f} cm < {self.stop_dist_m*100:.0f} cm (#{self.stop_count})"
                    )
                # After 20 consecutive stops — trigger recovery to create turning room
                if self.stop_count >= 20:
                    self.stop_count = 0
                    self.in_recovery = True
                    self.recovery_end_time = time.time() + self.recovery_duration
                    self.px.set_dir_servo_angle(0)
                    self.px.backward(self.min_speed_cmd)
                    self.get_logger().warn(
                        f"STUCK RECOVERY: per daug stops ({f*100:.0f} cm) — atsitraukiu iki 50 cm"
                    )
            else:
                speed_cmd = int(min(self.max_speed_cmd, max(self.min_speed_cmd, abs(linear) * 100.0)))
                self.px.forward(speed_cmd)
        else:
            # Backward motion — check rear
            b = self.back_min()
            if b < 0.25:
                self.px.stop()
                self.get_logger().warn(f"STOP: kliūtis gale {b*100:.0f} cm < 25 cm")
            else:
                speed_cmd = int(min(self.max_speed_cmd, max(self.min_speed_cmd, abs(linear) * 100.0)))
                self.px.backward(speed_cmd)

        self.last_cmd_time = self.get_clock().now()

    def safety_check(self):
        now = time.time()

        # Proactive recovery: if obstacle < 15cm in front, back up regardless
        if not self.in_recovery:
            f = self.front_min()
            if f < self.recovery_dist_m:
                self.in_recovery = True
                self.recovery_end_time = now + self.recovery_duration
                self.px.set_dir_servo_angle(0)
                self.px.backward(self.min_speed_cmd)
                self.get_logger().warn(
                    f"PROACTIVE RECOVERY: kliūtis priekyje {f*100:.0f} cm — atsitraukiu iki 50 cm"
                )
                self.last_cmd_time = self.get_clock().now()
                return

        # During recovery: keep driving backward until 50cm clearance OR timeout
        if self.in_recovery:
            f = self.front_min()
            if f >= 0.50:
                # Enough clearance to turn safely — stop recovery
                self.in_recovery = False
                self.px.stop()
                self.px.set_dir_servo_angle(0)
                self.get_logger().info(f"Recovery baigtas: priekyje {f*100:.0f} cm — galima sukti")
                self.last_cmd_time = self.get_clock().now()
                return
            elif now >= self.recovery_end_time:
                # Timeout — stop anyway
                self.in_recovery = False
                self.px.stop()
                self.px.set_dir_servo_angle(0)
                self.get_logger().warn(f"Recovery timeout: priekyje {f*100:.0f} cm")
                self.last_cmd_time = self.get_clock().now()
                return
            elif self.back_min() < 0.25:
                self.px.stop()
                self.get_logger().warn(f"STOP ATGAL: kliūtis gale {self.back_min()*100:.0f} cm < 25 cm")
            else:
                self.px.set_dir_servo_angle(0)
                self.px.backward(self.min_speed_cmd)
            self.last_cmd_time = self.get_clock().now()
            return

        dt = (self.get_clock().now() - self.last_cmd_time).nanoseconds / 1e9
        if dt > self.timeout_sec:
            self.px.stop()
            self.px.set_dir_servo_angle(0)

    def destroy_node(self):
        try:
            self.px.stop()
            self.px.set_dir_servo_angle(0)
        finally:
            super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = CmdVelBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
