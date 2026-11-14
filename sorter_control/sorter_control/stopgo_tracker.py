"""
Remember the objects on a belt that stops and starts.

The same as tracker.py, but its prediction adds up how far the belt really moved,
so it stays right when the belt stands still. It takes an object's position from an
image of a still belt when it has one, as images of a moving belt are a few mm off.

Subscribes:
    /perception/detections (vision_msgs/Detection3DArray): the objects in each image.
    /belt/velocity_stamped (geometry_msgs/TwistStamped): the belt's speed and when it was sent.
    /tracks/done (std_msgs/String): the id of an object pick_place caught or missed.

Publishes:
    /tracks (vision_msgs/Detection3DArray): one detection per tracked object, moved to
        the time of the newest image.
"""

import copy

from geometry_msgs.msg import TwistStamped
import rclpy
from sorter_control.tracker import EDGE_Y, Tracker, seconds
from vision_msgs.msg import Detection3DArray

# Belt speed changes with the sim time they were sent (stopgo_pick), so a late tracker
# still adds up the belt's travel right.
BELT_STAMPED = '/belt/velocity_stamped'


class StopGoTracker(Tracker):
    """Keep one track per object, on a belt that stops and starts."""

    def __init__(self):
        """Set up the tracker and a list of the belt's speed changes."""
        super().__init__()
        # Each change: sim time, how far the belt has moved then (m), velocity after it.
        self.changes = [(0.0, 0.0, 0.0)]
        # Track id -> the sim time it was last seen (s), for unseen().
        self.seen = {}
        # Track id -> True if its stored position comes from an image of a still belt.
        self.still = {}
        # Tracker.on_detections() publishes with self.publisher.publish(). Pointing it at
        # this node routes that call through publish() below, which moves the tracks first.
        self.track_publisher = self.publisher
        self.publisher = self

    def subscribe_belt(self, topic):
        """Listen to the stamped belt speeds from stopgo_pick, not the plain ones on topic."""
        self.create_subscription(TwistStamped, BELT_STAMPED, self.on_belt, 10)

    def on_belt(self, msg):
        """Note a belt speed change at the sim time it was sent (m/s, along y with its sign)."""
        t = seconds(msg.header.stamp)
        self.changes.append((t, self.travel(t), msg.twist.linear.y))
        self.belt_velocity = msg.twist.linear.y

    def velocity_at(self, t):
        """Return the belt's velocity along y at sim time t (m/s), with its sign."""
        return next((v for when, _, v in reversed(self.changes) if when <= t), 0.0)

    def update(self, track_id, det):
        """
        Store a detection, but keep the position from a still belt if the track has one.

        stopgo_pick stamps each belt speed when it sends it, and Gazebo applies it a few ms
        later. So an image of a moving belt is off by the belt speed times that delay.
        On a still belt the timing cannot be off.
        """
        t = seconds(det.header.stamp)
        self.seen[track_id] = t
        moving = self.velocity_at(t) != 0.0
        if moving and self.still.get(track_id):
            return
        self.still[track_id] = not moving
        self.tracks[track_id] = det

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
        # When it was last seen, not when its stored position was taken (update()).
        seen = self.seen[int(track.id)]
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
