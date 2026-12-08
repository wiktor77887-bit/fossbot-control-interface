import math

import cv2
import mediapipe as mp
import rclpy
from mediapipe.tasks import python as mp_python
from mediapipe.tasks.python import vision
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

from fossbot_control_interface.image_utils import ros_image_to_bgr

WINDOW = 'FOSSBot gestures'
WRIST = 0
TIPS = (8, 12, 16, 20) #czubki palców: wskazujący, środkowy, serdeczny, mały
PIPS = (6, 10, 14, 18) #środkowe stawy palców: wskazujący, środkowy, serdeczny, mały
GESTURES = {
    (True, True, True, False): 'THREE', # trzy palce
    (True, False, False, True): 'HORNS', # ROCK
}


def fingers_extended(points, ratio):
    wrist = points[WRIST]
    result = []
    for tip, pip in zip(TIPS, PIPS):
        result.append(math.dist(points[tip], wrist) > ratio * math.dist(points[pip], wrist))
    return tuple(result)


class GestureControl(Node):

    def __init__(self):
        super().__init__('gesture_control')
        image_topic = self.declare_parameter('image_topic', '/user_cam/image_raw').value
        model_path = self.declare_parameter(
            'model_path', '/fossbot_ros2/ws_fossbot/models/hand_landmarker.task').value
        self.finger_ratio = self.declare_parameter('finger_ratio', 1.2).value

        options = vision.HandLandmarkerOptions(
            base_options=mp_python.BaseOptions(model_asset_path=model_path),
            num_hands=1)
        self.landmarker = vision.HandLandmarker.create_from_options(options)

        self.frame = None
        self.gesture = 'NONE'
        self.create_subscription(Image, image_topic, self.on_image, qos_profile_sensor_data)
        self.create_timer(0.03, self.update_window)
        self.get_logger().info(f'Waiting for images on {image_topic}')

    def on_image(self, msg):
        frame = ros_image_to_bgr(msg)
        if frame is None:
            self.get_logger().warn(f'unsupported encoding {msg.encoding}', once=True)
            return
        frame = cv2.flip(frame, 1)
        rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        result = self.landmarker.detect(mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb))

        gesture = 'NONE'
        if result.hand_landmarks:
            h, w = frame.shape[:2]
            points = [(p.x * w, p.y * h) for p in result.hand_landmarks[0]]
            gesture = GESTURES.get(fingers_extended(points, self.finger_ratio), 'NONE')
            for x, y in points:
                cv2.circle(frame, (int(x), int(y)), 4, (0, 255, 0), -1)
        if gesture != self.gesture:
            self.get_logger().info(f'gesture: {gesture}')
        self.gesture = gesture
        self.frame = frame
    
    def update_window(self):
        if self.frame is None:
            return
        frame = self.frame.copy()
        cv2.putText(frame, f'gesture: {self.gesture}', (10, 30),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 255, 255), 2)
        cv2.imshow(WINDOW, frame)
        cv2.waitKey(1)


def main(args=None):
    rclpy.init(args=args)
    node = GestureControl()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.try_shutdown()
