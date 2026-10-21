"""
Find the waste objects on the belt in the overhead camera image.

Each object is found by its colour (HSV threshold) and outlined
(contour). For each object it reports the class, the centre in pixels
and the area in pixels.
"""

import cv2
from cv_bridge import CvBridge
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Image

# HSV range for each class, measured from the camera image.
# OpenCV hue runs 0-179. Format: (low H, S, V), (high H, S, V).
CLASSES = {
    'plastic': ((100, 80, 50), (120, 255, 255)),   # blue
    'paper': ((10, 60, 50), (25, 255, 255)),       # brown
    'glass': ((55, 60, 50), (80, 255, 255)),       # green
    'metal': ((0, 0, 150), (179, 30, 255)),        # light grey, no colour
}

# Blobs smaller than this (in pixels) are noise, not objects.
MIN_AREA = 200


class Perception(Node):

    def __init__(self):
        super().__init__('perception')

        # The image rows that show the belt. The rest (bins, floor, torso)
        # is ignored, because the bins have the same colours as the objects.
        self.declare_parameter('belt_row_min', 150)
        self.declare_parameter('belt_row_max', 330)

        self.bridge = CvBridge()
        self.create_subscription(Image, '/camera/image', self.on_image, 10)
        # The camera image with the found objects drawn on it.
        self.debug_pub = self.create_publisher(Image, '/perception/debug', 10)

    def on_image(self, msg):
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')

        # The VM's renderer sometimes sends an empty frame (one flat
        # colour). Skip it and wait for the next one.
        if frame.std() < 5.0:
            return

        # A mask that is white on the belt rows and black everywhere else.
        row_min = self.get_parameter('belt_row_min').value
        row_max = self.get_parameter('belt_row_max').value
        belt = np.zeros(frame.shape[:2], np.uint8)
        belt[row_min:row_max, :] = 255

        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        objects = []
        for name, (low, high) in CLASSES.items():
            # White where the pixel has this class's colour, on the belt.
            mask = cv2.inRange(hsv, low, high)
            mask = cv2.bitwise_and(mask, belt)

            # Each separate white blob is one object.
            contours, _ = cv2.findContours(
                mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

            for contour in contours:
                area = cv2.contourArea(contour)
                if area < MIN_AREA:
                    continue
                # The centre of the blob, from its image moments.
                m = cv2.moments(contour)
                u = m['m10'] / m['m00']
                v = m['m01'] / m['m00']
                objects.append((name, u, v, area))

                cv2.drawContours(frame, [contour], -1, (0, 0, 255), 2)
                cv2.putText(frame, name, (int(u) - 20, int(v)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)

        # One log line for all objects, at most every 2 seconds.
        text = ', '.join(f'{n} ({u:.0f}, {v:.0f}) {a:.0f}px'
                         for n, u, v, a in objects)
        self.get_logger().info(f'{len(objects)} objects: {text}',
                               throttle_duration_sec=2.0)

        debug = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
        debug.header = msg.header
        self.debug_pub.publish(debug)


def main():
    rclpy.init()
    node = Perception()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
