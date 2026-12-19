import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist


class CmdVelBridge(Node):
    def __init__(self):
        super().__init__('cmd_vel_bridge')

        self.sub = self.create_subscription(
            Twist,
            '/cmd_vel_nav',
            self.callback,
            10
        )

        self.pub = self.create_publisher(
            Twist,
            '/cmd_vel_smoothed',
            10
        )

        self.get_logger().info('cmd_vel_bridge started')

    def callback(self, msg):
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = CmdVelBridge()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
