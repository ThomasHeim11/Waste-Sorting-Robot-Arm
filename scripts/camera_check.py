#!/usr/bin/env python3
"""
Measure the camera's position error and lag during a run.

For each detection, writes one CSV row: perception's position against Gazebo's true
position at the image time, and how long the detection took to arrive (the lag).
Gazebo is read about once a second; each object is moved along the belt to the image time.
pick_place drives the belt; this node only reads its speed.

Subscribes:
    /perception/detections (vision_msgs/Detection3DArray): the objects, with the image time.
    belt_topic (std_msgs/Float64): the belt's velocity, as pick_place sets it.
"""
import csv
import math
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.time import Time
from sorter_control.helpers.metrics import gazebo_positions
from std_msgs.msg import Float64
from vision_msgs.msg import Detection3DArray

# A detection belongs to the closest object within this distance (m).
MATCH_RADIUS = 0.05
# How often Gazebo is read (s): one read takes about 0.2 s.
READ_EVERY = 1.0


def seconds(stamp):
    """Return a message time stamp in seconds."""
    return Time.from_msg(stamp).nanoseconds / 1e9


class CameraCheck(Node):
    """Log the camera's position error and lag for each detection."""

    def __init__(self):
        """Declare the parameters, open the CSV file and subscribe."""
        super().__init__('camera_check', parameter_overrides=[
            Parameter('use_sim_time', value=True)])
        # Height of the belt surface (m, config/cell.yaml): objects just above it ride the belt.
        self.belt_z = self.declare_parameter('belt_z', Parameter.Type.DOUBLE).value
        belt_topic = self.declare_parameter('belt_topic', Parameter.Type.STRING).value
        # The CSV file: one row per detection.
        out = self.declare_parameter('out', 'camera.csv').value
        self.belt_velocity = 0.0  # along y (m/s), with its sign
        self.pending = []  # (image time, arrival time, class, x, y), not yet matched
        self.create_subscription(Float64, belt_topic, self.on_belt, 10)
        self.create_subscription(
            Detection3DArray, '/perception/detections', self.on_detections, 200)
        self.file = open(out, 'w', newline='')
        self.csv = csv.writer(self.file)
        self.csv.writerow(['image_t', 'lag_ms', 'class', 'x_est', 'y_est',
                           'x_true', 'y_true', 'error_mm'])

    def on_belt(self, msg):
        """Remember the belt's velocity along y (m/s)."""
        self.belt_velocity = msg.data

    def on_detections(self, msg):
        """Keep each detection with its image time and arrival time (sim time, s)."""
        arrival = self.get_clock().now().nanoseconds / 1e9
        image_t = seconds(msg.header.stamp)
        for det in msg.detections:
            p = det.bbox.center.position
            self.pending.append(
                (image_t, arrival, det.results[0].hypothesis.class_id, p.x, p.y))

    def evaluate(self):
        """Match the kept detections to Gazebo's true positions from one read, and write them."""
        positions, read_t = gazebo_positions()
        # Only objects on the belt move with it.
        on_belt = [p for name, p in positions.items()
                   if name.startswith('obj_') and self.belt_z < p[2] < self.belt_z + 0.2]
        for image_t, arrival, cls, x, y in self.pending:
            best = None
            for gx, gy, _ in on_belt:
                # The true position at the image time: moved along the belt from the read.
                ty = gy + self.belt_velocity * (image_t - read_t)
                dist = math.hypot(x - gx, y - ty)
                if dist < MATCH_RADIUS and (best is None or dist < best[0]):
                    best = (dist, gx, ty)
            true = ([f'{best[1]:.4f}', f'{best[2]:.4f}', f'{best[0] * 1000:.1f}']
                    if best else ['', '', ''])
            self.csv.writerow([f'{image_t:.3f}', f'{(arrival - image_t) * 1000:.1f}', cls,
                               f'{x:.4f}', f'{y:.4f}'] + true)
        self.file.flush()
        self.pending = []

    def run(self):
        """Read Gazebo about once a second until the run stops this node."""
        last = time.time()
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.05)
            if time.time() - last > READ_EVERY and self.pending:
                self.evaluate()
                last = time.time()


def main():
    """Log until stopped."""
    rclpy.init()
    node = CameraCheck()
    try:
        node.run()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    node.file.close()
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
