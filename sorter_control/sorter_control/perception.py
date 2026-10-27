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
    /perception/detections (vision_msgs/Detection3DArray): one detection
        per object, with its class and position in the world frame.

ROS parameters:
    belt_row_min, belt_row_max (int): the image rows that show the belt.
    belt_z (float): height of the belt surface in the world frame (m).
"""

import cv2
from cv_bridge import CvBridge
from geometry_msgs.msg import PointStamped
from image_geometry import PinholeCameraModel
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from tf2_geometry_msgs import do_transform_point
from tf2_ros import Buffer, TransformException, TransformListener
from vision_msgs.msg import Detection3D, Detection3DArray, ObjectHypothesisWithPose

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

        # The camera's lens model, filled in from the first camera_info.
        self.camera_model = PinholeCameraModel()
        self.has_camera_info = False
        self.create_subscription(
            CameraInfo, '/camera/camera_info', self.on_camera_info, 10)

        # Where the camera is in the world, from TF (the URDF).
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # The camera image with the found objects drawn on it.
        self.debug_pub = self.create_publisher(Image, '/perception/debug', 10)

        # The found objects, for pick_place.py.
        self.detections_pub = self.create_publisher(
            Detection3DArray, '/perception/detections', 10)

    def on_camera_info(self, msg):
        """Load the camera's lens data into the camera model."""
        self.camera_model.from_camera_info(msg)
        self.has_camera_info = True

    def make_detection(self, name, x, y, header):
        """
        Return one found object as a Detection3D.

        The position is on the belt surface for now. The depth camera will
        give the object's real height later, and minAreaRect its angle and
        size, so the bounding box size is left at zero until then.

        Parameters
        ----------
        name : str
            The object's class, a key in CLASSES.
        x, y : float
            The object's position on the belt in the world frame (m).
        header : std_msgs/Header
            The time and frame (world) of the detection.

        Returns
        -------
        vision_msgs/Detection3D
            The object, with its class and position.

        """
        # Class and position. HSV thresholding gives no confidence, so the
        # score is always 1.0.
        hypothesis = ObjectHypothesisWithPose()
        hypothesis.hypothesis.class_id = name
        hypothesis.hypothesis.score = 1.0
        hypothesis.pose.pose.position.x = x
        hypothesis.pose.pose.position.y = y
        hypothesis.pose.pose.position.z = self.get_parameter('belt_z').value

        detection = Detection3D()
        detection.header = header
        detection.results.append(hypothesis)
        detection.bbox.center = hypothesis.pose.pose
        return detection

    def pixel_to_world(self, u, v, camera):
        """
        Return the world (x, y) on the belt under a pixel.

        Assumes the camera looks straight down and the point lies on the
        belt plane. Tall objects therefore come out shifted outward.
        Uses ROS's camera model for the ray and TF for the rotation.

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
        # Direction of the pixel's ray, in the camera's optical frame.
        ray = self.camera_model.project_pixel_to_3d_ray((u, v))

        # The camera looks straight down, so the belt is `height` metres
        # away along the ray's z. Stretch the ray to that distance.
        belt_z = self.get_parameter('belt_z').value
        height = camera.transform.translation.z - belt_z
        scale = height / ray[2]
        point = PointStamped()
        point.point.x = ray[0] * scale
        point.point.y = ray[1] * scale
        point.point.z = ray[2] * scale

        # From the camera frame into the world frame. TF does the rotation.
        world = do_transform_point(point, camera).point
        return world.x, world.y

    def on_image(self, msg):
        """Find the objects in one image, log and publish them."""
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')

        # The VM's renderer sometimes sends an empty frame (one flat
        # colour). Skip it and wait for the next one.
        if frame.std() < 5.0:
            return

        # Calibration needs the lens data and the camera's pose first.
        # The image says which frame it was taken in: camera_optical_frame.
        if not self.has_camera_info:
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

        # All objects in this image, in the world frame, with the image's
        # time.
        detections = Detection3DArray()
        detections.header.stamp = msg.header.stamp
        detections.header.frame_id = 'world'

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
                detections.detections.append(
                    self.make_detection(name, x, y, detections.header))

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

        # Published even when empty, so pick_place.py knows the belt is
        # clear.
        self.detections_pub.publish(detections)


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
