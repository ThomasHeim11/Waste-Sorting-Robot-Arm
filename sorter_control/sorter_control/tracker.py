"""
Remember the objects on the belt: the memory, as its own node.

The camera sees objects only in the see zone; the arm picks them later.
This node keeps one track per object: its last detection and an id.
Where it is now follows from the belt's speed: y = y0 + v·t.

Subscribes:
    /perception/detections (vision_msgs/Detection3DArray): the objects in each image.
    /model/conveyor/link/base_link/track_cmd_vel (std_msgs/Float64): the belt's speed.
    /tracks/done (std_msgs/String): the id of an object pick_place caught or missed.
        Its track is hidden, and forgotten once it is past the belt's end.

Publishes:
    /tracks (vision_msgs/Detection3DArray): one detection per tracked object.
        id: the track's number. header.stamp: when it was last seen.
        bbox: where it was last seen, and its size.
"""

import math

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.time import Time
from sorter_control.perception import CLASSES, SIZES
from std_msgs.msg import Float64, String
from vision_msgs.msg import Detection3DArray

# Objects further downstream than this are out of the camera's view (m).
# Glass's top leaves the view at y +0.57; plus half its size: +0.62.
EDGE_Y = 0.62

# A track predicted in the view but not seen for this long is hidden (s).
# Objects in view are seen many times a second, so this hides false detections.
LOST_AFTER = 1.0

# ... and forgotten after this long (s). Seen again before then: same track, same id.
FORGET_AFTER = 5.0


def seconds(stamp):
    """Return a message time stamp in seconds."""
    return Time.from_msg(stamp).nanoseconds / 1e9


class Tracker(Node):
    """Keep one track per object on the belt and publish them."""

    def __init__(self):
        """Subscribe to the detections and the belt's speed."""
        super().__init__('tracker', parameter_overrides=[
            Parameter('use_sim_time', value=True)])

        # The belt's downstream end (m, config/cell.yaml): tracks past it are forgotten.
        self.belt_end_y = self.declare_parameter('belt_end_y', Parameter.Type.DOUBLE).value

        # The belt's velocity along y (m/s), with its sign.
        self.belt_velocity = 0.0

        # The memory: track id -> the last detection of that object.
        self.tracks = {}
        self.next_id = 0

        # Ids pick_place has caught or missed: still matched, not published.
        self.done = set()

        # The belt's speed, as pick_place sets it (through ros_gz_bridge).
        belt_topic = self.declare_parameter('belt_topic', Parameter.Type.STRING).value
        self.subscribe_belt(belt_topic)
        self.create_subscription(
            Detection3DArray, '/perception/detections', self.on_detections, 10)
        self.create_subscription(String, '/tracks/done', self.on_done, 10)
        self.publisher = self.create_publisher(Detection3DArray, '/tracks', 10)

    def subscribe_belt(self, topic):
        """Listen to the belt's speed (m/s), as pick_place sets it."""
        self.create_subscription(Float64, topic, self.on_belt, 10)

    def on_belt(self, msg):
        """Remember the belt's velocity along y (m/s)."""
        self.belt_velocity = msg.data

    def on_done(self, msg):
        """
        Mark an object pick_place has caught or missed.

        Its track is kept, so new images of it still match it.
        Otherwise an object still in view would get a new id.
        It is no longer published, and forgotten past the belt's end.
        """
        self.done.add(int(msg.data))

    def predict(self, track, t):
        """Return where a tracked object is at sim time t (s): (x, y)."""
        centre = track.bbox.center.position
        return (centre.x,
                centre.y + self.belt_velocity * (t - seconds(track.header.stamp)))

    def unseen(self, track, now):
        """Return how long a track has been in view but not seen (s); 0 if out of view."""
        if self.predict(track, now)[1] <= EDGE_Y:
            return 0.0
        return now - seconds(track.header.stamp)

    def gone(self, track, now):
        """
        Return True if a track's object is gone, at sim time now (s).

        Gone: past the belt's downstream end, or in view but unseen for FORGET_AFTER.
        A false detection or a removed object then does not stay as a ghost.
        """
        y = self.predict(track, now)[1]
        return y < self.belt_end_y or self.unseen(track, now) > FORGET_AFTER

    def match(self, det):
        """
        Return the id of the track this detection belongs to.

        The closest track of the same class, closer than the object's own longest side.
        A new id if there is none: a new object.
        """
        name = det.results[0].hypothesis.class_id
        here = (det.bbox.center.position.x, det.bbox.center.position.y)
        seen = seconds(det.header.stamp)
        near = [(math.dist(here, self.predict(track, seen)), track_id)
                for track_id, track in self.tracks.items()
                if track.results[0].hypothesis.class_id == name]
        # Closer than its own longest side: two such objects would overlap, so it is this one.
        gate = max(SIZES[name][:2])
        near = [n for n in near if n[0] < gate]
        if near:
            return min(near)[1]
        self.next_id += 1
        return self.next_id - 1

    def update(self, track_id, det):
        """Store a detection as the track's newest position."""
        self.tracks[track_id] = det

    def on_detections(self, msg):
        """Update the memory with one image's detections, then publish it."""
        for det in msg.detections:
            # Unknown objects (colour and size fit no class) are left out.
            if det.results[0].hypothesis.class_id not in CLASSES:
                continue
            track_id = self.match(det)
            det.id = str(track_id)
            self.update(track_id, det)

        # Forget objects that have left the belt, or are gone from the view.
        now = seconds(msg.header.stamp)
        self.tracks = {i: t for i, t in self.tracks.items()
                       if not self.gone(t, now)}
        self.done &= self.tracks.keys()

        out = Detection3DArray()
        out.header = msg.header
        # Done and lost (unseen in view) tracks are kept for matching, not published.
        out.detections = [t for i, t in self.tracks.items()
                          if i not in self.done and self.unseen(t, now) <= LOST_AFTER]
        self.publisher.publish(out)


def main():
    """Run the tracker until stopped."""
    rclpy.init()
    node = Tracker()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
