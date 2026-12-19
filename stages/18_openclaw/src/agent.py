#!/usr/bin/env python3

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient


class OpenClawAgent(Node):

    def __init__(self):
        super().__init__('openclaw_agent')

        self.nav_client = ActionClient(
            self,
            NavigateToPose,
            '/navigate_to_pose'
        )

        self.get_logger().info('OpenClaw agent started')

    def go_to(self, x, y):

        goal = NavigateToPose.Goal()

        goal.pose.header.frame_id = 'map'
        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        goal.pose.pose.orientation.w = 1.0

        self.nav_client.wait_for_server()

        future = self.nav_client.send_goal_async(goal)

        self.get_logger().info(
            f'Navigation request: {x:.2f}, {y:.2f}'
        )


def main():

    rclpy.init()

    node = OpenClawAgent()

    node.go_to(1.0, 0.0)

    rclpy.spin(node)


if __name__ == '__main__':
    main()
