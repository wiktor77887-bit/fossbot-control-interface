import cv2
import numpy as np


def ros_image_to_bgr(msg):
    if msg.encoding not in ('rgb8', 'bgr8'):
        return None
    image = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, 3)
    if msg.encoding == 'rgb8':
        return cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
    return image.copy()