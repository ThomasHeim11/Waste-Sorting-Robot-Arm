"""
Remember the objects on a belt that stops and starts.

The same as tracker.py, but its prediction adds up how far the belt really moved,
so it stays right when the belt stands still.

Subscribes:
    /perception/detections (vision_msgs/Detection3DArray): the objects in each image.
    /model/conveyor/link/base_link/track_cmd_vel (std_msgs/Float64): the belt's speed.
    /tracks/done (std_msgs/String): the id of an object pick_place caught or missed.

Publishes:
    /tracks (vision_msgs/Detection3DArray): one detection per tracked object, moved to
        the time of the newest image.
"""

import copy

import rclpy
from sorter_control.tracker import EDGE_Y, Tracker, seconds
from vision_msgs.msg import Detection3DArray


class StopGoTracker(Tracker):
    """Keep one track per object, on a belt that stops and starts."""

    def __init__(self):
        """Set up the tracker and a list of the belt's speed changes."""
        super().__init__()
        # Each change: sim time, how far the belt has moved then (m), velocity after it.
        self.changes = [(0.0, 0.0, 0.0)]
        # Tracker.on_detections() publishes with self.publisher.publish(). Pointing it at
        # this node routes that call through publish() below, which moves the tracks first.
        self.track_publisher = self.publisher
        self.publisher = self

    def on_belt(self, msg):
        """Note a belt speed change (m/s): from now on the belt moves at the new speed."""
        t = self.get_clock().now().nanoseconds / 1e9
        self.changes.append((t, self.travel(t), msg.data))
        self.belt_velocity = msg.data

    def travel(self, t):
        """Return how far the belt has moved along y by the sim time t (m), with its sign."""
        for when, moved, velocity in reversed(self.changes):
            if when <= t:
                return moved + velocity * (t - when)
        return 0.0

    def predict(self, track, t):
        """Return where a tracked object is at sim time t (s): (x, y)."""
        centre = track.bbox.center.position
        return centre.x, centre.y + self.travel(t) - self.travel(seconds(track.header.stamp))

    def unseen(self, track, now):
        """
        Return how long the belt has moved while a track was in view but not seen (s).

        On a still belt an object cannot leave the view, so standing time does not count.
        An object stopped at the view's edge, which the camera cannot see whole, is kept.
        """
        if self.predict(track, now)[1] <= EDGE_Y:
            return 0.0
        seen = seconds(track.header.stamp)
        # Add up the moving stretches since it was seen, newest first: each speed change
        # starts a stretch that lasts until the next change, or now. A change can come
        # after now (the image's time), as the image arrives about 30 ms late: skip it.
        moving, end = 0.0, now
        for when, _, velocity in reversed(self.changes):
            if end <= seen:
                break
            if velocity and when < end:
                moving += end - max(when, seen)
            end = min(end, when)
        return moving

    def publish(self, out):
        """
        Publish the tracks moved to the time of the newest image.

        pick_place then predicts only a few milliseconds ahead, with the belt's speed now.
        """
        t = seconds(out.header.stamp)
        moved = Detection3DArray()
        moved.header = out.header
        for det in out.detections:
            d = copy.deepcopy(det)
            d.bbox.center.position.y = self.predict(det, t)[1]
            d.header.stamp = out.header.stamp
            moved.detections.append(d)
        self.track_publisher.publish(moved)


def main():
    """Run the stop-and-go tracker until stopped."""
    rclpy.init()
    node = StopGoTracker()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
