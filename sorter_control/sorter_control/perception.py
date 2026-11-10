"""
Find the waste objects on the belt in the overhead RGB-D camera image.

Each object is found by its colour (HSV threshold) and outlined
(contour). The depth image then gives its top surface: how far away it
is, and which part of the outline is the top (not the side). The top's
centre pixel and distance are turned into a world position (camera
calibration). The smallest rotated rectangle around the top
(minAreaRect) gives its size and angle. The colour gives the class, but
only if the size fits that class too; otherwise the object is unknown.
For each object it reports the class, the world position, the size, the
height and the angle.

Subscribes:
    /camera/image (sensor_msgs/Image): the colour image.
    /camera/depth_image (sensor_msgs/Image): the distance along the
        camera's optical axis for each pixel (m, 32FC1).
    /camera/camera_info (sensor_msgs/CameraInfo): the camera's lens data.

Publishes:
    /perception/debug (sensor_msgs/Image): the image with the found
        objects outlined (red) and their tops outlined (green).
    /perception/detections (vision_msgs/Detection3DArray): one detection
        per object, with its class, position, size and angle in the world
        frame.
"""

import math

import cv2
from cv_bridge import CvBridge
from geometry_msgs.msg import PointStamped
from image_geometry import PinholeCameraModel
from message_filters import ApproximateTimeSynchronizer, Subscriber
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from tf2_geometry_msgs import do_transform_point
from tf2_ros import Buffer, TransformException, TransformListener
from vision_msgs.msg import Detection3D, Detection3DArray, ObjectHypothesisWithPose

# HSV range for each class, measured from the camera image.
# OpenCV hue runs 0-179. Format: (low H, S, V), (high H, S, V).
CLASSES = {
    'plastic': ((100, 80, 50), (120, 255, 255)),   # blue
    'cardboard': ((10, 60, 50), (25, 255, 255)),   # brown
    'glass': ((55, 60, 50), (80, 255, 255)),       # green
    'metal': ((0, 0, 35), (179, 30, 255)),         # grey, brighter than belt
}

# Expected size per class (m): length, width and height, from the real
# objects. A blob of a class's colour is only that class if its measured
# size is within SIZE_TOLERANCE of these on every side.
SIZES = {
    'plastic': (0.06, 0.06, 0.06),
    'cardboard': (0.10, 0.07, 0.04),
    'glass': (0.07, 0.07, 0.15),
    'metal': (0.066, 0.066, 0.12),
}
SIZE_TOLERANCE = 0.02

# Blobs smaller than this (pixels, in an image MIN_AREA_ROWS high) are noise, not objects.
MIN_AREA = 200
MIN_AREA_ROWS = 480

# Pixels within this distance (m) of the object's nearest point count as
# its top surface. The rest of the outline is its side.
TOP_TOLERANCE = 0.01


class Perception(Node):
    """Detect, classify and locate the objects on the belt."""

    def __init__(self):
        """Declare the parameters and set up the topics and TF."""
        super().__init__('perception')

        # Width of the belt (m).
        self.declare_parameter('belt_width', Parameter.Type.DOUBLE)  # config/cell.yaml
        # Height of the belt surface in the world frame (m).
        self.declare_parameter('belt_z', Parameter.Type.DOUBLE)  # config/cell.yaml

        self.bridge = CvBridge()

        # Colour and depth images from the same camera. The synchronizer
        # pairs the two that were taken at the same time.
        # Queue of 1: only the newest image is kept. When perception falls behind, it skips
        # old images instead of queueing them; a queue of 10 let the lag grow to 1 s.
        newest = QoSProfile(depth=1)
        colour = Subscriber(self, Image, '/camera/image', qos_profile=newest)
        depth = Subscriber(self, Image, '/camera/depth_image', qos_profile=newest)
        self.sync = ApproximateTimeSynchronizer([colour, depth], 2, 0.05)
        self.sync.registerCallback(self.on_images)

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

    def make_detection(self, name, x, y, top_z, length, width, yaw, header):
        """
        Return one found object as a Detection3D.

        The bounding box sits on the belt and reaches up to the object's
        top, so its centre is halfway up. Its x axis runs along the
        object's long side, so the gripper closes along its y axis.
        """
        belt_z = self.get_parameter('belt_z').value

        # Class and position. HSV thresholding gives no confidence, so the
        # score is always 1.0. The centre is halfway between belt and top.
        hypothesis = ObjectHypothesisWithPose()
        hypothesis.hypothesis.class_id = name
        hypothesis.hypothesis.score = 1.0
        hypothesis.pose.pose.position.x = x
        hypothesis.pose.pose.position.y = y
        hypothesis.pose.pose.position.z = (top_z + belt_z) / 2

        # Turned yaw radians around the world z axis, as a quaternion.
        hypothesis.pose.pose.orientation.z = math.sin(yaw / 2)
        hypothesis.pose.pose.orientation.w = math.cos(yaw / 2)

        # Long side, short side, and the height from the belt to the top.
        detection = Detection3D()
        detection.header = header
        detection.results.append(hypothesis)
        detection.bbox.center = hypothesis.pose.pose
        detection.bbox.size.x = length
        detection.bbox.size.y = width
        detection.bbox.size.z = top_z - belt_z
        return detection

    def pixel_to_world(self, u, v, depth, camera):
        """
        Return the world (x, y, z) that a pixel sees at a given depth.

        The depth is the distance along the camera's optical axis, as in
        the depth image. Uses ROS's camera model for the pixel's ray and TF
        for the camera's pose.
        """
        # Direction of the pixel's ray, in the camera's optical frame.
        ray = self.camera_model.project_pixel_to_3d_ray((u, v))

        # Stretch the ray until its z (along the optical axis) equals the
        # depth.
        scale = depth / ray[2]
        point = PointStamped()
        point.point.x = ray[0] * scale
        point.point.y = ray[1] * scale
        point.point.z = ray[2] * scale

        # From the camera frame into the world frame. TF does the rotation.
        world = do_transform_point(point, camera).point
        return world.x, world.y, world.z

    def top_surface(self, contour, depth):
        """
        Return the outline and the depth of an object's top surface.

        From above, a tall object shows its top and part of its side
        (perspective). Only the top is wanted: it is the part nearest the
        camera. Returns None if the outline has no valid depth.
        """
        # Which pixels are inside the object's outline, with a valid depth.
        mask = np.zeros(depth.shape, np.uint8)
        cv2.drawContours(mask, [contour], -1, 255, cv2.FILLED)
        inside = (mask > 0) & np.isfinite(depth)
        if not inside.any():
            return None

        # The top: pixels within TOP_TOLERANCE of the nearest one. Simulated
        # depth has no noise, so the single nearest pixel is safe here.
        nearest = depth[inside].min()
        top = (inside & (depth < nearest + TOP_TOLERANCE)).astype(np.uint8)

        # The top's outline (its largest blob) and its median depth.
        outlines, _ = cv2.findContours(
            top, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        outline = max(outlines, key=cv2.contourArea)
        return outline, float(np.median(depth[top > 0]))

    def measure(self, contour, depth, camera):
        """
        Return the object's length, width (m) and yaw (rad) on the belt.

        Fits the smallest rotated rectangle around the top's outline
        (minAreaRect). Its corners become world positions at the top's depth.
        So the size is in metres, and the yaw is the long side's angle
        around the world z axis.
        """
        # The rectangle's four corners, from pixels to the world (x, y).
        rect = cv2.minAreaRect(contour)
        corners = [self.pixel_to_world(float(u), float(v), depth, camera)[:2]
                   for u, v in cv2.boxPoints(rect)]

        # Two sides of the rectangle that meet at a corner. Make side_a
        # the long one.
        side_a = np.subtract(corners[1], corners[0])
        side_b = np.subtract(corners[2], corners[1])
        if np.linalg.norm(side_a) < np.linalg.norm(side_b):
            side_a, side_b = side_b, side_a

        length = float(np.linalg.norm(side_a))
        width = float(np.linalg.norm(side_b))

        # Angle of the long side. The gripper is symmetric, so turning it
        # half a turn changes nothing: keep the angle in -90..90 degrees,
        # so the wrist never turns more than it has to.
        yaw = math.atan2(side_a[1], side_a[0])
        if yaw > math.pi / 2:
            yaw -= math.pi
        elif yaw <= -math.pi / 2:
            yaw += math.pi
        return length, width, yaw

    def on_images(self, msg, depth_msg):
        """Find the objects in one colour and depth pair, log and publish them."""
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        # Distance along the optical axis for each pixel (m).
        depth = self.bridge.imgmsg_to_cv2(depth_msg, desired_encoding='32FC1')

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

        # A mask that is white on the belt rows and black everywhere else:
        # the rest (floor, torso) has colours like the objects.
        # The camera is right above the belt, so the belt is centred in the rows.
        rows, columns = frame.shape[:2]
        belt_z = self.get_parameter('belt_z').value
        distance = camera.transform.translation.z - belt_z
        half = self.get_parameter('belt_width').value / 2 * self.camera_model.fy() / distance
        row_min = int(self.camera_model.cy() - half)
        row_max = int(self.camera_model.cy() + half)
        # An object's area in pixels grows with the square of the image size.
        min_area = MIN_AREA * (rows / MIN_AREA_ROWS) ** 2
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
                if area < min_area:
                    continue

                # Touching the image's edge: partly seen, so its centre is off.
                left, _, wide, _ = cv2.boundingRect(contour)
                if left == 0 or left + wide == columns:
                    continue

                # The object's top: its outline and distance from the camera.
                top = self.top_surface(contour, depth)
                if top is None:
                    continue
                top_outline, top_depth = top

                # The centre of the top, from its image moments.
                m = cv2.moments(top_outline)
                if m['m00'] == 0:
                    continue
                u = m['m10'] / m['m00']
                v = m['m01'] / m['m00']

                # Centre, size and angle in the world, at the top's depth.
                x, y, top_z = self.pixel_to_world(u, v, top_depth, camera)
                length, width, yaw = self.measure(top_outline, top_depth, camera)
                height = top_z - belt_z
                # Below the belt: not on it.
                if height < 0:
                    continue

                # Colour and size must both fit the class, or it is unknown.
                size = (length, width, height)
                fits = all(abs(a - b) <= SIZE_TOLERANCE
                           for a, b in zip(size, SIZES[name]))
                label = name if fits else 'unknown'

                objects.append((label, x, y, height, width, yaw))
                detections.detections.append(self.make_detection(
                    label, x, y, top_z, length, width, yaw, detections.header))

                # Outline the object (red) and its top (green), and label it.
                cv2.drawContours(frame, [contour], -1, (0, 0, 255), 2)
                cv2.drawContours(frame, [top_outline], -1, (0, 255, 0), 1)
                cv2.putText(frame, label, (int(u) - 20, int(v)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)

        # One log line for all objects, at most every 2 seconds.
        text = ', '.join(
            f'{n} ({x:.3f}, {y:.3f}) m, {h * 100:.1f} cm high, '
            f'{w * 100:.1f} cm wide, {math.degrees(a):.0f} deg'
            for n, x, y, h, w, a in objects)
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
