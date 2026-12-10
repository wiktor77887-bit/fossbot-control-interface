import math
import time
import cv2
import mediapipe as mp
import rclpy
from mediapipe.tasks import python as mp_python
from mediapipe.tasks.python import vision
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.signals import SignalHandlerOptions

from fossbot_control_interface.image_utils import ros_image_to_bgr

WINDOW = 'FOSSBot gestures'
WRIST = 0
TIPS = (8, 12, 16, 20) #czubki palców: wskazujący, środkowy, serdeczny, mały
PIPS = (6, 10, 14, 18) #środkowe stawy palców: wskazujący, środkowy, serdeczny, mały
GESTURES = {
    (True, True, True, False): 'THREE', # trzy palce
    (True, False, False, True): 'HORNS', # ROCK
    (True, True, True, True): 'PALM', #otwarta dłoń
}


def fingers_extended(points, ratio):
    wrist = points[WRIST]
    result = []
    for tip, pip in zip(TIPS, PIPS):
        result.append(math.dist(points[tip], wrist) > ratio * math.dist(points[pip], wrist))
    return tuple(result)

def quaternion_to_yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))

def wrap_angle(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi

class GestureDebouncer:

    def __init__(self, hold_frames):
        self.hold_frames = hold_frames
        self.candidate = 'NONE'
        self.count = 0
        self.fired = False
        

    def update(self, gesture):
        if gesture != self.candidate:
            self.candidate = gesture
            self.count = 0
            self.fired = False
        self.count += 1
        if self.candidate != 'NONE' and self.count >= self.hold_frames and not self.fired:
            self.fired = True
            return self.candidate
        return None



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

        hold_frames = self.declare_parameter('hold_frames', 5).value
        self.debouncer = GestureDebouncer(hold_frames)
        self.angular_speed = self.declare_parameter('angular_speed', 0.8).value
        publish_rate = self.declare_parameter('publish_rate', 20.0).value
        self.publisher = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.yaw = None
        self.last_yaw = None
        self.direction = 0
        self.turned = 0.0
        self.silent_after = 0.0
        self.create_timer(1.0 / publish_rate, self.on_control)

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
        confirmed = self.debouncer.update(gesture)
        if confirmed == 'THREE':
            self.start_rotation(+1)
        elif confirmed == 'HORNS':
            self.start_rotation(-1)
        if gesture == 'PALM' and self.direction != 0:
            self.stop_rotation('open palm')
        self.frame = frame
    
    def on_odom(self, msg):
        self.yaw = quaternion_to_yaw(msg.pose.pose.orientation)

    def start_rotation(self, direction):
        if self.direction != 0:
            return
        self.direction = direction
        self.turned = 0.0
        self.last_yaw = self.yaw
        self.get_logger().info('rotation ' + ('left' if direction > 0 else 'right'))

    def stop_rotation(self, reason):
        self.direction = 0
        self.silent_after = time.monotonic() + 0.5
        self.get_logger().info(
            f'rotation stopped: {reason}, turned {math.degrees(self.turned):.1f} deg')
    def on_control(self):
        msg = Twist()
        if self.direction != 0:
            self.turned += self.direction * wrap_angle(self.yaw - self.last_yaw)
            self.last_yaw = self.yaw
            if self.turned >= 2.0 * math.pi:
                self.stop_rotation('done')
            else:
                msg.angular.z = self.direction * self.angular_speed
        elif time.monotonic() >= self.silent_after:
            return
        self.publisher.publish(msg)


    def update_window(self):
        if self.frame is None:
            return
        frame = self.frame.copy()
        cv2.putText(frame, f'gesture: {self.gesture}', (10, 30),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 255, 255), 2)
        if self.direction != 0:
            cv2.putText(frame, f'turning: {math.degrees(self.turned):.0f} / 360 deg', (10, 65),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 255, 255), 2)
        cv2.imshow(WINDOW, frame)
        cv2.waitKey(1)


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = GestureControl()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.publisher.publish(Twist())
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.try_shutdown()
