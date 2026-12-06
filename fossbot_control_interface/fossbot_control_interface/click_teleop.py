import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node 

class ClickTeleop(Node):
    def __init__(self):
        super().__init__('click_teleop')
        self.publisher = self.create_publisher(Twist, '/cmd_vel', 10)
        self.timer = self.create_timer(0.1, self.on_timer)
        self.start_time = self.get_clock().now()
        self.get_logger().info('click_teleop started')

    def on_timer(self):
        elapsed = (self.get_clock().now() - self.start_time).nanoseconds / 1e9
        msg = Twist()
        if elapsed < 2.0:
            msg.linear.x = 0.1
        self.publisher.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = ClickTeleop()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()