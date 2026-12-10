import time

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

WINDOW = 'FOSSBot click teleop'
WIDTH = 640
HEIGHT = 480


class ClickTeleop(Node):

    def __init__(self):
        super().__init__('click_teleop')
        self.max_speed = self.declare_parameter('max_speed', 0.1).value
        self.move_duration = self.declare_parameter('move_duration', 1.0).value
        publish_rate = self.declare_parameter('publish_rate', 20.0).value
        image_topic = self.declare_parameter('image_topic', '/camera/image_raw').value
        self.publisher = self.create_publisher(Twist, '/cmd_vel', 10)
        self.speed = 0.0
        self.move_until = 0.0

        self.frame = None
        self.create_subscription(Image, image_topic, self.on_image,
                                qos_profile_sensor_data)

        cv2.namedWindow(WINDOW)
        cv2.setMouseCallback(WINDOW, self.on_mouse)

        self.create_timer(1.0 / publish_rate, self.on_timer)
        self.create_timer(0.03, self.update_window)
        self.get_logger().info('Click above the line: forward, below: backward')

    def on_mouse(self, event, x, y, flags, param):
        if event != cv2.EVENT_LBUTTONDOWN:
            return
        if y < HEIGHT / 2:
            self.speed = self.max_speed
        else:
            self.speed = -self.max_speed
        self.move_until = time.monotonic() + self.move_duration
        self.get_logger().info(f'click at y={y}: speed {self.speed:+.1f} m/s')

    def on_timer(self):
        now = time.monotonic()
        msg = Twist()
        if now < self.move_until:
            msg.linear.x = self.speed 
        elif now >= self.move_until + 0.5:
            return
        self.publisher.publish(msg)

    def on_image(self, msg):
        if msg.encoding not in ('rgb8', 'bgr8'):
            self.get_logger().warn(f'unsupported encoding {msg.encoding}', once=True)
            return
        image = np.frombuffer(msg.data, dtype=np.uint8)
        image = image.reshape(msg.height, msg.width, 3)
        if msg.encoding == 'rgb8':
            image = cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
        self.frame = cv2.resize(image, (WIDTH, HEIGHT))

    def update_window(self):
        if self.frame is not None:
            frame = self.frame.copy()
        else:
            frame = np.zeros((HEIGHT, WIDTH, 3), dtype=np.uint8)
        cv2.line(frame, (0, HEIGHT // 2),(WIDTH, HEIGHT //2), (0, 255, 255), 2)
        cv2.putText(frame, 'FORWARD', (10, 30),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
        cv2.putText(frame, 'BACKWARD', (10, HEIGHT - 15),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)
        cv2.imshow(WINDOW, frame)
        cv2.waitKey(1)


def main(args=None):
    rclpy.init(args=args)
    node = ClickTeleop()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.try_shutdown()