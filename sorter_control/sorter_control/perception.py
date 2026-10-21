"""
Find the waste objects on the belt in the overhead camera image.

Each object is found by its colour (HSV threshold) and outlined
(contour). Its centre pixel is then turned into a world position on the
belt (camera calibration). For each object it reports the class, the
world position and the area in pixels.

Subscribes:
    /camera/image (sensor_msgs/Image): the overhead camera image.
    /camera/camera_info (sensor_msgs/CameraInfo): the camera's lens data.

Publishes:
    /perception/debug (sensor_msgs/Image): the image with the found
        objects outlined and labelled.

ROS parameters:
    belt_row_min, belt_row_max (int): the image rows that show the belt.
    belt_z (float): height of the belt surface in the world frame (m).
"""

import cv2
from cv_bridge import CvBridge
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformException, TransformListener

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
    """Detect, classify and locate the objects on the belt."""

    def __init__(self):
        """Declare the parameters and set up the topics and TF."""
        super().__init__('perception')

        # The image rows that show the belt. The rest (bins, floor, torso)
        # is ignored, because the bins have the same colours as the objects.
        self.declare_parameter('belt_row_min', 150)
        self.declare_parameter('belt_row_max', 330)
        # Height of the belt surface in the world frame (m).
        self.declare_parameter('belt_z', 0.4)

        self.bridge = CvBridge()
        self.create_subscription(Image, '/camera/image', self.on_image, 10)

        # Lens data: focal length and image centre, in pixels.
        self.camera_matrix = None
        self.create_subscription(
            CameraInfo, '/camera/camera_info', self.on_camera_info, 10)

        # Where the camera is in the world, from TF (the URDF).
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # The camera image with the found objects drawn on it.
        self.debug_pub = self.create_publisher(Image, '/perception/debug', 10)

    def on_camera_info(self, msg):
        """Store the camera matrix K from the lens data."""
        # K is a 3x3 matrix, sent as a flat list of 9 numbers.
        self.camera_matrix = np.array(msg.k).reshape(3, 3)

    def pixel_to_world(self, u, v, camera):
        """
        Return the world (x, y) on the belt under a pixel.

        Assumes the camera looks straight down and the point lies on the
        belt plane. Tall objects therefore come out shifted outward.

        Parameters
        ----------
        u : float
            Pixel column, counted from the left of the image.
        v : float
            Pixel row, counted from the top of the image.
        camera : geometry_msgs/TransformStamped
            The camera's pose in the world frame, from TF.

        Returns
        -------
        tuple of float
            The (x, y) position on the belt, in metres.

        """
        fx = self.camera_matrix[0, 0]
        cx, cy = self.camera_matrix[0, 2], self.camera_matrix[1, 2]
        t = camera.transform.translation

        # The camera looks straight down, so every pixel covers the same
        # distance on the belt: its height above the belt / focal length.
        height = t.z - self.get_parameter('belt_z').value
        metres_per_pixel = height / fx

        # Pixels from the image centre, turned into metres. From TF:
        # image right is world -y, and image down is world -x.
        x = t.x - (v - cy) * metres_per_pixel
        y = t.y - (u - cx) * metres_per_pixel
        return x, y

    def on_image(self, msg):
        """Find the objects in one image, log them and publish the debug image."""
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')

        # The VM's renderer sometimes sends an empty frame (one flat
        # colour). Skip it and wait for the next one.
        if frame.std() < 5.0:
            return

        # Calibration needs the lens data and the camera's pose first.
        # The image says which frame it was taken in: camera_optical_frame.
        if self.camera_matrix is None:
            return
        try:
            camera = self.tf_buffer.lookup_transform(
                'world', msg.header.frame_id, Time())
        except TransformException:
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
                x, y = self.pixel_to_world(u, v, camera)
                objects.append((name, x, y, area))

                # Outline and label the object in the debug image.
                cv2.drawContours(frame, [contour], -1, (0, 0, 255), 2)
                cv2.putText(frame, name, (int(u) - 20, int(v)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)

        # One log line for all objects, at most every 2 seconds.
        text = ', '.join(f'{n} ({x:.3f}, {y:.3f}) m {a:.0f}px'
                         for n, x, y, a in objects)
        self.get_logger().info(f'{len(objects)} objects: {text}',
                               throttle_duration_sec=2.0)

        # Same header as the camera image, so the time and frame match.
        debug = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
        debug.header = msg.header
        self.debug_pub.publish(debug)


def main():
    """Start the node and run it until Ctrl+C."""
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
